#include "controller.h"

#include <cstdarg>
#include <cstdio>

namespace marsan {

namespace {
constexpr Ms GAP_MS = 600;  // after releasing a key, before deciding the next
constexpr Ms GOAL_TIMEOUT_MS = 90000;
constexpr uint16_t GOAL_MAX_PRESSES = 100;
constexpr Ms BOOT_SCAN_MS = 2000;        // after the ESP starts, before saying there is no scan
constexpr Ms RESTORE_DELAY_MS = 3000;    // after mains returns, before restoring
constexpr Ms FRESH_MS = 300;             // older than this, a reading does not say what the panel shows
constexpr uint8_t GOAL_MAX_TRIES = 3;    // times a goal is started, if the ESP keeps restarting
constexpr Ms SAVE_DELAY_MS = 5000;       // changes made on the panel: several presses are one write
// Turned off by hand: sooner, so a power cut does not turn it on. Not at once: a mains flicker
// that resets the board and then the ESP is not a hand.
constexpr Ms SAVE_OFF_DELAY_MS = 1000;
constexpr Ms SAVE_RETRY_MS = 10000;      // after the flash could not be written
constexpr uint32_t PROG_LONG_MS = 2100;  // PROG held this long opens the menu
constexpr Ms HAND_OFF_MS = 1000;         // off for this long during a goal: someone turned it off
constexpr Ms SETTLE_MS = 2000;           // after the ESP's own press, before trusting the panel
constexpr Ms HAND_IDLE_MS = 15000;       // after someone uses the panel, before fixing the light
constexpr Ms PEEK_MAX_MS = 6000;         // longest the light stays on for a peek
constexpr Ms PEEK_RETRY_MS = 60000;      // peek interval while there is no reading
constexpr Ms PEEK_FIRST_MS = 10000;      // first peek after the ESP starts
// The heat-demand dot blinks (~0.2 s off every 0.4 s): the demand ends once it has been off
// this long.
constexpr Ms DEMAND_HOLD_MS = 1000;
constexpr uint8_t LIGHT_MAX_TRIES = 3;  // presses of the left key before giving up

bool lit(Panel p) { return p == Panel::MANUAL || p == Panel::PROGRAM; }
bool running(Panel p) { return lit(p) || p == Panel::DISPLAY_OFF || p == Panel::MENU; }
}  // namespace

const char *mode_name(Mode m) { return m == Mode::HEAT ? "HEAT" : m == Mode::AUTO ? "AUTO" : "OFF"; }

const char *key_name(Key key) {
  static const char *const NAMES[KEY_COUNT] = {"ok", "up", "prog", "down", "manual", "left", "power"};
  return NAMES[key];
}

void Controller::log_(LogLevel level, const char *fmt, ...) {
  char buf[200];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof buf, fmt, args);
  va_end(args);
  this->host_->log(level, buf);
}

// ---------------------------------------------------------------------------------------------
// Reading the panel
// ---------------------------------------------------------------------------------------------
void Controller::feed(const Frame &f, Ms at) {
  this->fresh_frames_ = true;
  this->reading_ms_ = at;
  // The heat-demand dot blinks, and the tracker takes a couple of cycles to notice when it
  // starts and seconds to notice when it stops: read it here.
  if (!(f.dig[3] & D4_HEAT))
    this->dot_frames_ = 0;
  else if (this->dot_frames_ < Tracker::STABLE_FRAMES)
    this->dot_frames_++;
  if (this->dot_frames_ == Tracker::STABLE_FRAMES) {
    this->demand_ms_ = at;
    if (!this->demand_) {
      this->demand_ = true;
      this->host_->changed();
    }
  }
  if (this->tracker_.feed(f))
    this->on_stable_frame_(at);
}

void Controller::tick(Ms now, bool scanning) {
  if (this->key_down_ && now >= this->release_ms_) {
    this->host_->key_up(this->key_);
    this->key_down_ = false;
    this->next_action_ms_ = now + GAP_MS;
    if (this->auto_press_)
      this->auto_release_ms_ = now;
  }

  // The panel should have reacted to I/O by now: that press did nothing.
  if (this->power_pending_ && !this->key_down_ && now >= this->next_action_ms_ && this->reading_is_current_(now))
    this->power_pending_ = false;
  if (running(this->panel_) && !this->power_pending_)
    this->goal_seen_on_ = true;

  // The stable frame only changes when the display does: while it keeps showing the same
  // temperature, the reading is still fresh.
  if (this->fresh_frames_ && this->shows_temperature_) {
    this->temperature_ms_ = now;
    this->peek_last_ms_ = now;
  }
  this->fresh_frames_ = false;
  if (this->demand_ && now - this->demand_ms_ >= DEMAND_HOLD_MS) {
    this->demand_ = false;
    this->host_->changed();
  }

  // No scan = no mains. When it returns, the board starts in standby.
  if (this->started_ms_ < 0)
    this->started_ms_ = now;
  const bool never_scanned = this->panel_ == Panel::UNKNOWN && now - this->started_ms_ >= BOOT_SCAN_MS;
  if (!scanning && (!this->no_power_ || never_scanned)) {
    this->log_(LogLevel::WARN, "No display scan: the board has no mains");
    // A goal in progress is over; as it is still saved, it is dealt with when mains returns.
    if (!this->no_power_)
      this->goal_active_ = false;
    this->no_power_ = true;
    this->power_lost_ = true;
    this->starting_ = false;
    this->power_pending_ = false;
    this->panel_ = Panel::NO_POWER;
    this->tracker_.reset();
    this->relay_ = this->demand_ = false;
    this->dot_frames_ = 0;
    this->setpoint_ = NAN;  // the board goes back to the factory setpoint
    this->setpoint_tries_ = 0;
    this->setpoint_shown_ = false;
    this->shows_temperature_ = false;
    this->display_text_.clear();
    this->peek_active_ = false;
    this->host_->changed();
  } else if (scanning && this->no_power_) {
    this->log_(LogLevel::INFO, "Display scan detected: the board has mains");
    this->no_power_ = false;
    this->power_back_ms_ = now;
    this->starting_ = true;
    this->hand_starting_ = false;
  }

  // The panel reading goes stale while the radiator is off: drop it after the timeout.
  if (!std::isnan(this->temperature_) && this->temperature_timeout_ms_ != 0 &&
      now - this->temperature_ms_ > this->temperature_timeout_ms_) {
    this->log_(LogLevel::DEBUG, "No temperature on the panel for %u s: unknown",
               (unsigned) (this->temperature_timeout_ms_ / 1000));
    this->temperature_ = NAN;
    this->host_->changed();
  }

  this->step_(now);
  this->remember_panel_(now);
  if (this->sync_ms_ != 0 && now >= this->sync_ms_)
    this->sync_(now);
}

Panel Controller::classify_(const Frame &f) const {
  if (text(f).rfind("Pr", 0) == 0)
    return Panel::FIRST_START;
  if (f.status & ST_PROG)
    return Panel::MENU;
  if (blank(f)) {
    if (f.status == 0)
      return (f.d5 & D5_DOT) ? Panel::STANDBY : Panel::UNKNOWN;  // dark phase of Pr:Hd
    return Panel::DISPLAY_OFF;
  }
  if (f.status & ST_MANUAL)
    return Panel::MANUAL;
  if (f.status & (ST_COMFORT | ST_ECO))
    return Panel::PROGRAM;
  return Panel::UNKNOWN;
}

void Controller::on_stable_frame_(Ms now) {
  this->frame_ = this->tracker_.stable();
  const Frame &f = this->frame_;

  if (this->trace_)
    this->log_(LogLevel::INFO, "frame: %s", describe(f, this->tracker_.blinkMask()).c_str());

  const Panel prev = this->panel_;
  const bool prev_setpoint_shown = this->setpoint_shown_;
  const float prev_setpoint = this->setpoint_;
  const Panel p = this->classify_(f);
  if (p != Panel::UNKNOWN)
    this->panel_ = p;

  float v;
  this->shows_temperature_ = marsan::temperature(f, v);
  if (this->shows_temperature_) {
    this->temperature_ = v;
    this->temperature_ms_ = now;
  }
  this->setpoint_shown_ = false;
  if ((f.status & ST_MANUAL) && !(f.status & ST_PROG) && setpoint(f, v)) {
    this->setpoint_ = v;
    this->setpoint_shown_ = true;
  }
  this->relay_ = f.relay;
  this->display_text_ = text(f);

  if (this->panel_ != prev) {
    this->panel_ms_ = now;
    this->power_pending_ = false;
  }
  if (running(this->panel_) && !this->power_pending_)
    this->goal_seen_on_ = true;

  // Someone using the panel: a new state, or the setpoint shown or changed with up/down. The
  // first state seen after a restart or a power cut is not a hand; nor, after a power cut, is
  // what the board shows until it reaches standby.
  const bool known_before = prev != Panel::UNKNOWN && prev != Panel::NO_POWER &&
                            (!this->power_lost_ || prev == Panel::STANDBY || prev == Panel::FIRST_START);
  const bool setpoint_touched =
      this->setpoint_shown_ && (!prev_setpoint_shown || this->setpoint_ != prev_setpoint);
  if (known_before && (this->panel_ != prev || setpoint_touched) && !this->caused_by_esp_(now))
    this->on_hand_(prev, setpoint_touched, now);

  const Mode m = this->observed_mode_();
  if (m != Mode::OFF)
    this->last_on_mode_ = m;

  this->host_->changed();
}

// Someone has used the panel, with no goal in progress. The ESP leaves the light alone for a
// while, and turning it on or off there becomes the wanted state.
void Controller::on_hand_(Panel prev, bool setpoint_touched, Ms now) {
  this->hand_ms_ = now;
  this->light_tries_ = 0;
  this->peek_active_ = false;  // leave the light to them
  const bool light_on = prev == Panel::DISPLAY_OFF && lit(this->panel_);
  const bool light_off = lit(prev) && this->panel_ == Panel::DISPLAY_OFF;
  if ((light_on || light_off) && this->saved_.light != light_on) {
    this->log_(LogLevel::INFO, "Display light turned %s on the panel", light_on ? "on" : "off");
    this->saved_.light = light_on;
    this->store_(now, SAVE_DELAY_MS);
  }
  if ((light_on || light_off) && !setpoint_touched)
    return;
  // More than the light: from now on, what the panel shows is what they want.
  this->hand_starting_ = true;
  if (this->given_up_()) {
    this->saved_.goal_tries = 0;
    this->store_(now, SAVE_DELAY_MS);
  }
}

Mode Controller::observed_mode_() const {
  switch (this->panel_) {
    case Panel::MANUAL:
      return Mode::HEAT;
    case Panel::PROGRAM:
      return Mode::AUTO;
    case Panel::DISPLAY_OFF:
      return (this->frame_.status & ST_MANUAL) ? Mode::HEAT : Mode::AUTO;
    case Panel::MENU:
      return this->last_on_mode_;
    default:
      return Mode::OFF;
  }
}

const char *Controller::panel_name() const {
  switch (this->panel_) {
    case Panel::NO_POWER:
      return "no mains";
    case Panel::STANDBY:
      return "off";
    case Panel::FIRST_START:
      return "first start (Pr:Hd)";
    case Panel::DISPLAY_OFF:
      return "display off";
    case Panel::MANUAL:
      return "manual";
    case Panel::PROGRAM:
      if (this->frame_.status & ST_COMFORT)
        return "program (comfort)";
      if (this->frame_.status & ST_ECO)
        return "program (eco)";
      return "program";
    case Panel::MENU:
      return "programming menu";
    default:
      return "unknown";
  }
}

float Controller::target() const {
  if (this->goal_active_ && !std::isnan(this->goal_setpoint_))
    return this->goal_setpoint_;
  if (this->mode() != Mode::HEAT)
    return NAN;
  // Until the panel shows the setpoint (after the ESP restarts), the saved one: without a
  // target, Home Assistant hides the setpoint control.
  return std::isnan(this->setpoint_) ? this->saved_.setpoint : this->setpoint_;
}

// ---------------------------------------------------------------------------------------------
// Writing: goal and key presses
// ---------------------------------------------------------------------------------------------
void Controller::set(const Mode *mode, const float *setpoint, Ms now) {
  Mode m = mode != nullptr ? *mode : this->mode();
  float sp;
  if (setpoint != nullptr) {
    sp = std::fmax(MIN_SETPOINT, std::fmin(MAX_SETPOINT, std::round(*setpoint * 2.0f) / 2.0f));
    // The setpoint can only be set in manual: changing it from another mode switches to manual.
    // If the call also asks for another mode, it is kept for the next time in manual.
    if (mode == nullptr)
      m = Mode::HEAT;
  } else {
    // The one in use, unless another one has been asked for: it is still on its way, or waiting
    // for the next time in manual.
    const bool asked = this->goal_active_ || this->given_up_() || this->observed_mode_() != Mode::HEAT;
    sp = asked ? this->saved_.setpoint : this->setpoint_;
    if (std::isnan(sp))
      sp = asked ? this->setpoint_ : this->saved_.setpoint;
  }

  // Nothing to press: neither a goal nor a write to the flash, unless there is something new.
  const bool there = (m == Mode::OFF && this->panel_ == Panel::STANDBY) ||
                     (m == Mode::AUTO && this->panel_ == Panel::PROGRAM);
  const bool idle = !this->goal_active_ && !this->starting_ && !this->key_down_ && now >= this->next_action_ms_;
  this->saved_.mode = m;
  this->saved_.setpoint = sp;
  if (there && idle && this->reading_is_current_(now)) {
    this->log_(LogLevel::INFO, "Already in mode %s: nothing to do", mode_name(m));
    this->saved_.goal_tries = 0;
    this->store_(now, 0);
    this->host_->changed();
    return;
  }

  if (!this->no_power_)
    this->starting_ = this->power_lost_ = false;  // nothing to restore: this is what they want
  this->start_goal_(m, sp, now);
  this->log_(LogLevel::INFO, "Goal: mode %s, setpoint %.1f", mode_name(m), this->goal_setpoint_);
  this->host_->changed();
}

void Controller::start_goal_(Mode mode, float setpoint, Ms now, uint8_t tries) {
  this->goal_mode_ = mode;
  this->goal_setpoint_ = mode == Mode::HEAT ? setpoint : NAN;
  this->goal_active_ = true;
  this->goal_started_ms_ = now;
  this->goal_presses_ = 0;
  this->goal_seen_on_ = running(this->panel_) && !this->power_pending_;
  this->expect_ = Expect::NOTHING;
  // In the flash before the first key press: turning on closes the relay, and the interference
  // can restart the ESP.
  this->saved_.goal_tries = tries;
  this->store_(now, 0);
}

void Controller::finish_goal_(const char *why, Ms now, uint8_t tries) {
  this->log_(LogLevel::INFO, "Goal finished (%s): panel %s, setpoint %.1f", why, this->panel_name(), this->setpoint_);
  this->goal_active_ = false;
  this->saved_.goal_tries = tries;
  this->store_(now, 0);
  this->host_->changed();
}

// What the panel shows is what a power cut has to bring back, whoever changed it. Returns whether
// it is something new.
bool Controller::adopt_panel_() {
  if (this->panel_ != Panel::STANDBY && this->panel_ != Panel::DISPLAY_OFF && !lit(this->panel_))
    return false;
  const Saved before = this->saved_;
  this->saved_.mode = this->observed_mode_();
  // After the ESP restarts the setpoint stays unknown until the panel shows it: keep the saved one.
  if (this->saved_.mode == Mode::HEAT && !std::isnan(this->setpoint_))
    this->saved_.setpoint = this->setpoint_;
  return !(this->saved_ == before);
}

// Unless it is not known yet, or it is not what was asked for.
void Controller::remember_panel_(Ms now) {
  if (this->goal_active_ || this->starting_ || this->no_power_ || this->given_up_())
    return;
  const Mode before = this->saved_.mode;
  if (this->adopt_panel_()) {
    const bool turned_off = this->saved_.mode == Mode::OFF && before != Mode::OFF;
    this->store_(now, turned_off ? SAVE_OFF_DELAY_MS : SAVE_DELAY_MS);
  }
}

// saved_ has changed: in the flash after `delay` at most.
void Controller::store_(Ms now, Ms delay) {
  this->host_->save(this->saved_);
  if (this->sync_ms_ == 0 || now + delay < this->sync_ms_)
    this->sync_ms_ = now + delay;
  if (delay == 0)
    this->sync_(now);
}

void Controller::sync_(Ms now) {
  this->sync_ms_ = 0;
  if (this->saved_ == this->written_)
    return;
  this->host_->save(this->saved_);  // again: a failed write forgets what was waiting
  if (this->host_->sync()) {
    this->written_ = this->saved_;
    return;
  }
  this->log_(LogLevel::WARN, "Could not write to the flash: trying again in %u s", (unsigned) (SAVE_RETRY_MS / 1000));
  this->sync_ms_ = now + SAVE_RETRY_MS;
}

void Controller::press_(Key key, Expect expect, uint32_t ms) {
  this->log_(LogLevel::DEBUG, "Pressing %s (%u ms) on '%s'", key_name(key), (unsigned) ms, this->display_text_.c_str());
  // From when the key is really down: a long press cut short is another key.
  this->release_ms_ = this->host_->key_down(key, ms) + ms;
  this->auto_press_ = true;
  this->expect_ = expect;
  this->key_ = key;
  this->key_down_ = true;
  this->power_pending_ = key == KEY_POWER;
  this->goal_presses_++;
}

void Controller::press_key(Key key, uint32_t ms) {
  if (this->key_down_ || this->goal_active_) {
    this->log_(LogLevel::WARN, "Manual key press refused: another one is in progress");
    return;
  }
  ms = ms < 50 ? 50 : (ms > 10000 ? 10000 : ms);
  this->log_(LogLevel::INFO, "Manual key press: %s, %u ms, display '%s'", key_name(key), (unsigned) ms,
             this->display_text_.c_str());
  this->peek_active_ = false;
  this->press_(key, Expect::NOTHING, ms);
  this->auto_press_ = false;  // counts as a press by hand
}

// Whether the panel shows right now what the last stable frame said. Without this, no key is
// pressed: it could be the wrong one.
bool Controller::reading_is_current_(Ms now) const {
  return !this->no_power_ && this->tracker_.settled() && now - this->reading_ms_ <= FRESH_MS;
}

// The scan is back, because the ESP has started or because the board was without mains. Once the
// panel is known:
//
// - If someone has already changed something on the panel, that is what they want.
// - After a power cut the board comes back in standby: put back the last known state.
// - If only the ESP restarted, the board kept running and what it shows is right. The exception
//   is a goal the restart cut short, which is taken up again; but not to turn it on. The ESP
//   restarts when the relay closes, so the radiator was already on: if it is off now, someone has
//   turned it off meanwhile.
void Controller::decide_after_start_(Ms now) {
  if (now - this->power_back_ms_ <= RESTORE_DELAY_MS || this->panel_ == Panel::UNKNOWN ||
      this->panel_ == Panel::NO_POWER)
    return;
  const bool board_reset =
      this->power_lost_ && (this->panel_ == Panel::STANDBY || this->panel_ == Panel::FIRST_START);
  this->starting_ = this->power_lost_ = false;

  const Mode mode = this->saved_.mode;
  const uint8_t tries = this->saved_.goal_tries;
  if (this->hand_starting_) {
    this->log_(LogLevel::INFO, "The panel has been changed by hand: nothing to restore");
  } else if (this->goal_active_) {  // asked for while there was no mains
    this->goal_started_ms_ = now;
    return;
  } else if (board_reset) {
    if (this->restore_after_power_loss_ && mode != Mode::OFF) {
      this->log_(LogLevel::INFO, "Mains is back: restoring mode %s", mode_name(mode));
      this->start_goal_(mode, this->saved_.setpoint, now);
      return;
    }
    this->log_(LogLevel::INFO, "Mains is back: the radiator stays off");
  } else if (tries != 0 && mode != Mode::OFF && this->panel_ == Panel::STANDBY) {
    this->log_(LogLevel::INFO, "The ESP restarted halfway through a goal, but the radiator is off: it stays off");
  } else if (tries == GOAL_GIVEN_UP) {
    return;
  } else if (tries >= GOAL_MAX_TRIES) {
    this->log_(LogLevel::WARN, "Goal given up: the ESP restarted %u times on the way", tries);
    this->saved_.goal_tries = GOAL_GIVEN_UP;
    this->store_(now, 0);
    return;
  } else if (tries != 0) {
    this->log_(LogLevel::INFO, "The ESP restarted halfway: taking up the goal again (mode %s)", mode_name(mode));
    this->start_goal_(mode, this->saved_.setpoint, now, tries + 1);
    return;
  } else {
    this->log_(LogLevel::INFO, "Board already running (panel %s): nothing to restore", this->panel_name());
  }
  this->goal_active_ = false;
  this->saved_.goal_tries = 0;
  this->adopt_panel_();
  this->store_(now, 0);
}

void Controller::step_(Ms now) {
  if (this->key_down_ || now < this->next_action_ms_ || this->no_power_)
    return;

  if (this->goal_active_ && !this->starting_ &&
      (now - this->goal_started_ms_ > GOAL_TIMEOUT_MS || this->goal_presses_ >= GOAL_MAX_PRESSES)) {
    this->log_(LogLevel::WARN, "Could not reach the goal (%u presses, panel %s, display '%s')", this->goal_presses_,
               this->panel_name(), this->display_text_.c_str());
    this->finish_goal_("given up", now, GOAL_GIVEN_UP);
    return;
  }
  if (!this->reading_is_current_(now))
    return;
  if (this->starting_) {
    this->decide_after_start_(now);
    return;
  }
  if (!this->goal_active_) {
    this->step_light_(now);
    return;
  }

  const bool want_off = this->goal_mode_ == Mode::OFF;
  const bool want_heat = this->goal_mode_ == Mode::HEAT;

  switch (this->panel_) {
    case Panel::NO_POWER:
    case Panel::UNKNOWN:
      return;  // wait
    case Panel::FIRST_START:
      if (want_off)
        return this->finish_goal_("off", now);
      return this->press_(KEY_OK);
    case Panel::STANDBY:
      if (want_off)
        return this->finish_goal_("off", now);
      // It was on. The only key that turns it off is I/O, and the ESP does not press it on the
      // way to manual or program: someone has, and off it stays.
      if (this->goal_seen_on_) {
        if (now - this->panel_ms_ >= HAND_OFF_MS) {
          this->saved_.mode = Mode::OFF;
          this->finish_goal_("turned off on the panel", now);
        }
        return;
      }
      return this->press_(KEY_POWER);
    case Panel::MENU:
      return this->press_(KEY_PROG);  // leave the menu (leaves the board in program mode)
    case Panel::DISPLAY_OFF:
      if (want_off)
        return this->press_(KEY_POWER);
      return this->press_(KEY_DOWN);  // turns the light on; in manual it only shows the setpoint
    case Panel::PROGRAM:
      if (want_off)
        return this->press_(KEY_POWER);
      if (want_heat)
        return this->press_(KEY_MANUAL);
      return this->finish_goal_("program mode", now);
    case Panel::MANUAL:
      if (want_off)
        return this->press_(KEY_POWER);
      if (!want_heat)
        return this->press_(KEY_PROG, Expect::NOTHING, PROG_LONG_MS);  // opens the menu; leaving it ends in program
      if (std::isnan(this->goal_setpoint_))
        return this->finish_goal_("manual mode", now);
      if (!this->setpoint_shown_)
        return this->press_(KEY_UP);  // the first press only shows the setpoint
      if (std::fabs(this->setpoint_ - this->goal_setpoint_) < 0.25f)
        return this->finish_goal_("setpoint", now);
      return this->press_(this->setpoint_ < this->goal_setpoint_ ? KEY_UP : KEY_DOWN);
  }
}

// ---------------------------------------------------------------------------------------------
// Display light and temperature peek
// ---------------------------------------------------------------------------------------------
// Whether the panel change just seen is the one the ESP was after with its last key press. Only
// the first one: if the light the ESP has just turned off is on again, someone wants it on.
bool Controller::caused_by_esp_(Ms now) {
  if (this->goal_active_)
    return true;
  if (!this->key_down_ && now - this->auto_release_ms_ >= SETTLE_MS)
    this->expect_ = Expect::NOTHING;  // too late
  switch (this->expect_) {
    case Expect::LIGHT_ON:
      if (!lit(this->panel_))
        return false;
      break;
    case Expect::LIGHT_OFF:
      if (this->panel_ != Panel::DISPLAY_OFF)
        return false;
      break;
    case Expect::SETPOINT:
      if (!this->setpoint_shown_)
        return false;
      break;
    case Expect::NOTHING:
      return false;
  }
  this->expect_ = Expect::NOTHING;
  return true;
}

// One step towards the wanted light, when there is no goal. Returns true while busy.
bool Controller::step_light_(Ms now) {
  const bool is_lit = lit(this->panel_);
  const bool dark = this->panel_ == Panel::DISPLAY_OFF;
  if (!is_lit && !dark) {  // off, menu, first start: nothing to do with the light
    this->peek_active_ = false;
    return false;
  }
  // A peek ends as soon as the temperature is read: the panel has already reacted, so the
  // light goes off again without waiting (it stays on for under a second).
  bool peek_read = false;
  if (this->peek_active_) {
    peek_read = is_lit && this->shows_temperature_ && this->temperature_ms_ > this->peek_started_ms_;
    const bool late = now - this->peek_started_ms_ > PEEK_MAX_MS;
    if (!peek_read && !late)
      return true;
    if (peek_read)
      this->log_(LogLevel::DEBUG, "Peek: %.1f °C after %u ms", this->temperature_,
                 (unsigned) (now - this->peek_started_ms_));
    else
      this->log_(LogLevel::WARN, "Peek: no temperature after %u ms (display '%s')", (unsigned) PEEK_MAX_MS,
                 this->display_text_.c_str());
    this->peek_active_ = false;
    this->light_tries_ = 0;
  }

  // Otherwise wait until the panel has reacted to the last press of the ESP, and leave the
  // person at the panel alone for a while.
  if (!peek_read) {
    if (this->auto_release_ms_ != 0 && now - this->auto_release_ms_ < SETTLE_MS)
      return true;
    if (this->hand_ms_ != 0 && now - this->hand_ms_ < HAND_IDLE_MS)
      return false;
  }

  // Without a reading the peek does not wait for the whole interval: the first one comes
  // 10 s after the ESP starts, and then one every minute until it reads something.
  Ms peek_wait = this->peek_interval_ms_;
  if (std::isnan(this->temperature_))
    peek_wait = this->peek_last_ms_ == 0 ? PEEK_FIRST_MS : PEEK_RETRY_MS;
  if (dark && !this->saved_.light && this->saved_.peek && this->peek_interval_ms_ != 0 &&
      now - this->peek_last_ms_ >= peek_wait) {
    this->log_(LogLevel::DEBUG, "Peek: turning the light on to read the temperature");
    this->peek_active_ = true;
    this->peek_started_ms_ = now;
    this->peek_last_ms_ = now;
    this->press_(KEY_LEFT, Expect::LIGHT_ON);
    return true;
  }

  // Setpoint unknown (the ESP restarted): in manual, the first press of up only shows it.
  if (!std::isnan(this->setpoint_)) {
    this->setpoint_tries_ = 0;
  } else if (this->panel_ == Panel::MANUAL && this->setpoint_tries_ < LIGHT_MAX_TRIES) {
    this->setpoint_tries_++;
    this->log_(LogLevel::DEBUG, "Setpoint unknown: pressing up to show it");
    this->press_(KEY_UP, Expect::SETPOINT);
    return true;
  }

  if (is_lit == this->saved_.light) {
    this->light_tries_ = 0;
    return false;
  }
  if (this->light_tries_ >= LIGHT_MAX_TRIES)
    return false;  // the left key does nothing here (e.g. frost-protection plan); retried after a change
  if (++this->light_tries_ == LIGHT_MAX_TRIES)
    this->log_(LogLevel::WARN, "Display light: last try to turn it %s", this->saved_.light ? "on" : "off");
  this->log_(LogLevel::DEBUG, "Turning the display light %s", this->saved_.light ? "on" : "off");
  this->press_(KEY_LEFT, this->saved_.light ? Expect::LIGHT_ON : Expect::LIGHT_OFF);
  return true;
}

void Controller::set_light(bool on, Ms now) {
  this->log_(LogLevel::INFO, "Display light: %s", on ? "on" : "off");
  this->saved_.light = on;
  this->light_tries_ = 0;
  this->hand_ms_ = 0;  // an explicit request: do not wait for the panel to be idle
  this->store_(now, SAVE_DELAY_MS);
  this->host_->changed();
}

void Controller::set_peek(bool on, Ms now) {
  this->log_(LogLevel::INFO, "Temperature peek: %s", on ? "on" : "off");
  this->saved_.peek = on;
  this->store_(now, SAVE_DELAY_MS);
  this->host_->changed();
}

}  // namespace marsan
