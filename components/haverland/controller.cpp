#include "controller.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>

namespace marsan {

namespace {
constexpr Ms GAP_MS = 600;  // after releasing a key, before deciding the next
constexpr uint32_t MAX_PRESS_MS = 10000;  // of haverland.press_key
constexpr Ms GOAL_TIMEOUT_MS = 90000;
constexpr Ms MAX_TICK_MS = 1000;   // the most that one tick adds to the time of a goal
constexpr Ms CLOCK_JUMP_MS = 4000;  // between two ticks: loop() held up for so long is not normal
constexpr uint16_t GOAL_MAX_PRESSES = 100;
constexpr Ms BOOT_SCAN_MS = 2000;        // after the ESP starts, before saying there is no scan
constexpr Ms RESTORE_DELAY_MS = 3000;    // after mains returns, before restoring
constexpr uint8_t GOAL_MAX_TRIES = 3;    // times a goal is started, if the ESP keeps restarting
constexpr Ms SAVE_DELAY_MS = 3000;       // changes made on the panel: several presses are one write
// Turned on by hand, or another mode: sooner, so a power cut brings back what was there. And turned
// off, sooner still, so it does not turn it on. Not at once: a mains flicker that resets the board
// and then the ESP is not a hand.
constexpr Ms SAVE_MODE_DELAY_MS = 1000;
constexpr Ms SAVE_OFF_DELAY_MS = 200;
constexpr Ms SAVE_GOAL_DELAY_MS = 1000;  // or before the first key press, if it comes sooner
constexpr Ms SAVE_RETRY_MS = 10000;      // after the flash could not be written
constexpr uint8_t GOAL_MAX_SAVES = 3;    // then the goal goes on without it
constexpr Ms GOAL_SAVE_RETRY_MS = 1000;
constexpr uint8_t ON_FRAMES = 3;         // LEDs or relay on for this many: the radiator is on
constexpr uint32_t PROG_LONG_MS = 2100;  // PROG held this long opens the menu
constexpr Ms HAND_OFF_MS = 300;          // off for this long during a goal: someone turned it off
constexpr Ms TURN_ON_MS = 1000;          // after turning on, the board may show other states first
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
  if (this->no_power_)
    this->scan_back_(at);
  this->fresh_frames_ = true;
  this->reading_ms_ = at;
  this->missed_ = false;
  if (at > this->goal_ms_ && this->goal_frames_ < Tracker::STABLE_FRAMES)
    this->goal_frames_++;
  // The radiator is on, without waiting for the whole display to settle: someone may turn it off
  // before that. After I/O pressed by the ESP to turn it off, it is still the state from before.
  // And a moment of LEDs as mains comes back does not mean that it is on.
  if (!f.relay && f.status == 0)
    this->on_frames_ = 0;
  else if (this->on_frames_ < ON_FRAMES && ++this->on_frames_ == ON_FRAMES)
    this->on_since_ms_ = at;
  if (this->on_frames_ == ON_FRAMES) {
    this->on_ms_ = at;
    if (at > this->goal_ms_ && (!this->starting_ || at - this->on_since_ms_ >= TURN_ON_MS) &&
        (!this->power_pending_ || !running(this->panel_)))
      this->goal_seen_on_ = true;
  }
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
  if (this->tracker_.settled())
    this->settled_ms_ = at;
}

// Time since the last tick, within reason. An order was once given up after 0.9 s, as the relay
// closed: the clock is the likely culprit, so a jump is logged and does not use up the time of the
// goal.
Ms Controller::since_last_tick_(Ms now) {
  if (this->last_tick_ms_ < 0)
    return 0;
  const Ms elapsed = now - this->last_tick_ms_;
  if (elapsed < 0 || elapsed >= CLOCK_JUMP_MS)
    this->log_(LogLevel::WARN, "The clock went from %.3f to %.3f s: it has jumped, or the main loop was held up",
               this->last_tick_ms_ / 1000.0, now / 1000.0);
  return elapsed < 0 ? 0 : elapsed > MAX_TICK_MS ? MAX_TICK_MS : elapsed;
}

void Controller::tick(Ms now, bool scanning, bool dead) {
  this->goal_elapsed_ms_ += this->since_last_tick_(now);
  this->last_tick_ms_ = now;
  // None of these can be later than this. If the clock was wrong when they were set, do not wait for it.
  this->goal_ms_ = std::min(this->goal_ms_, now);
  this->release_ms_ = std::min(this->release_ms_, now + MAX_PRESS_MS);
  this->next_action_ms_ = std::min(this->next_action_ms_, now + GOAL_SAVE_RETRY_MS);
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

  // No scan: no mains or, if the board is not dead, a problem with the reading (the D1 wire).
  if (this->started_ms_ < 0)
    this->started_ms_ = now;
  const bool never_scanned = this->panel_ == Panel::UNKNOWN && now - this->started_ms_ >= BOOT_SCAN_MS;
  if (!scanning && (!this->no_power_ || never_scanned)) {
    this->log_(LogLevel::WARN, "No display scan: the board has no mains, or the D1 wire is loose");
    this->no_power_ = true;
    this->goal_cut_ = this->goal_active_;
    if (this->on_frames_ == ON_FRAMES && !this->power_pending_ && this->goal_ms_ - this->on_ms_ <= FRESH_MS)
      this->goal_seen_on_ = true;  // it was on when the goal was set
    this->starting_ = false;
    this->power_pending_ = false;
    this->panel_ = Panel::NO_POWER;
    this->panel_known_ = false;
    this->tracker_.reset();
    this->relay_ = this->demand_ = false;
    this->dot_frames_ = this->on_frames_ = 0;
    this->setpoint_ = NAN;  // the board goes back to the factory setpoint
    this->setpoint_tries_ = 0;
    this->setpoint_shown_ = false;
    this->shows_temperature_ = false;
    this->display_text_.clear();
    this->peek_active_ = false;
    this->host_->changed();
  }
  if (!scanning)
    this->dead_ = dead;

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

// With the first valid frame: an edge on D1 may be noise.
void Controller::scan_back_(Ms now) {
  this->log_(LogLevel::INFO, "Display scan detected: the board has mains");
  // Without mains, the board comes back in standby: a goal that was in progress is over and, as it
  // is still saved, it is dealt with now. If this is the first scan since the ESP started, why it
  // started is what counts (begin()).
  if (this->had_scan_ && this->dead_) {
    this->power_lost_ = true;
    if (this->goal_cut_)
      this->goal_active_ = false;
  } else if (this->had_scan_) {
    this->log_(LogLevel::WARN, "The board was running without display scan: check the D1 wire");
  }
  this->had_scan_ = true;
  this->no_power_ = false;
  this->power_back_ms_ = now;
  this->starting_ = true;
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
  const float prev_setpoint = this->setpoint_shown_ ? this->setpoint_ : NAN;
  // It has changed since the last frame that showed the state from before. The dark phase of Pr:Hd
  // does not say what the panel shows, but it is not what it was: no key is pressed until it is known.
  const Ms since = this->panel_known_ ? this->settled_ms_ : this->unknown_ms_;
  const Panel p = this->classify_(f);
  if (p != Panel::UNKNOWN)
    this->panel_ = p;
  else if (this->panel_known_)
    this->unknown_ms_ = since;
  this->panel_known_ = p != Panel::UNKNOWN;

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
    this->power_pending_ = false;
    if (running(this->panel_) && !running(prev))
      this->turned_on_ms_ = now;
  }

  // Someone using the panel: a new state, or the setpoint shown or changed with up/down. The
  // first state seen after a restart or a power cut is not a hand; nor, after a power cut, is
  // what the board shows until it reaches standby.
  const bool known_before = prev != Panel::UNKNOWN && prev != Panel::NO_POWER &&
                            (!this->power_lost_ || prev == Panel::STANDBY || prev == Panel::FIRST_START);
  const bool setpoint_touched = this->setpoint_shown_ && this->setpoint_ != prev_setpoint;  // or it was not shown
  if (known_before && (this->panel_ != prev || setpoint_touched) && !this->caused_by_esp_(prev, prev_setpoint, now)) {
    if (this->goal_active_ && !this->starting_)
      this->on_goal_change_(prev, prev_setpoint, since, now);
    else
      this->on_hand_(prev, setpoint_touched, since, now);
  }

  const Mode m = this->observed_mode_();
  if (m != Mode::OFF)
    this->last_on_mode_ = m;

  this->host_->changed();
}

// Whether the panel change just seen is what the last key press of the ESP does. Only the first
// one: if the light the ESP has just turned off is on again, someone wants it on; and if the
// setpoint goes on after the ESP's step, someone is changing it. prev_setpoint: NAN if it was not
// on the display.
bool Controller::caused_by_esp_(Panel prev, float prev_setpoint, Ms now) {
  if (!this->key_down_ && now - this->auto_release_ms_ >= SETTLE_MS)
    this->effect_pending_ = false;  // too late
  if (!this->effect_pending_)
    return false;
  const Panel p = this->panel_;
  bool own = false;
  switch (this->key_) {
    case KEY_POWER:
      own = p != prev && !(running(p) && running(prev));
      break;
    case KEY_OK:
      own = prev == Panel::FIRST_START;
      break;
    case KEY_PROG:
      own = p != prev && (p == Panel::MENU || prev == Panel::MENU);
      break;
    case KEY_MANUAL:
      own = p != prev && lit(p) && lit(prev);
      break;
    case KEY_LEFT:
      own = p != prev && (p == Panel::DISPLAY_OFF ? lit(prev) : prev == Panel::DISPLAY_OFF && lit(p));
      break;
    case KEY_UP:
    case KEY_DOWN:  // the first press turns the light on, or only shows the setpoint
      if (p != prev)
        own = prev == Panel::DISPLAY_OFF && lit(p);
      else
        own = std::isnan(prev_setpoint) || (this->setpoint_ > prev_setpoint) == (this->key_ == KEY_UP);
      break;
    default:
      break;
  }
  if (own)
    this->effect_pending_ = false;
  return own;
}

// Someone has used the panel, with no goal in progress. The ESP leaves the light alone for a
// while, and turning it on or off there becomes the wanted state. since: the panel changed after it.
void Controller::on_hand_(Panel prev, bool setpoint_touched, Ms since, Ms now) {
  this->hand_ms_ = now;
  this->light_tries_ = 0;
  this->peek_active_ = false;  // leave the light to them
  if (this->starting_ && this->power_lost_)
    this->lose_setpoint_(now);
  if (setpoint_touched)
    this->keep_setpoint_(now);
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
  if (this->starting_) {
    if (this->goal_active_ && since <= this->goal_ms_)
      return;  // the order came later
    this->log_(LogLevel::INFO, "The panel has been changed by hand: nothing to restore");
    this->starting_ = this->power_lost_ = this->goal_active_ = false;
    this->saved_.goal_tries = 0;
    this->adopt_panel_();
    this->store_(now, 0);
  } else if (this->given_up_()) {
    this->saved_.goal_tries = 0;
    this->store_(now, SAVE_DELAY_MS);
  }
}

// The panel has changed with a goal in progress, and not because of the last key press of the ESP:
// someone is using it, and that wins. (Turning the radiator off is in step_().)
void Controller::on_goal_change_(Panel prev, float prev_setpoint, Ms since, Ms now) {
  if (this->goal_mode_ == Mode::OFF)
    return;
  const Panel p = this->panel_;
  if (lit(prev) && p == Panel::DISPLAY_OFF) {
    this->saved_.light = false;  // once the goal is reached
    this->goal_light_off_ = true;
    return;
  }
  const bool on_its_way = now - this->turned_on_ms_ < TURN_ON_MS;  // the board, after turning on
  if (prev == Panel::DISPLAY_OFF && lit(p) && (!on_its_way || this->goal_light_off_)) {
    this->saved_.light = true;
    return;
  }
  if (on_its_way)
    return;
  if (since <= this->goal_ms_)
    return;  // the order came later
  const bool heat = this->goal_mode_ == Mode::HEAT;
  const bool away = heat && this->setpoint_shown_ && !std::isnan(prev_setpoint) && !std::isnan(this->goal_setpoint_) &&
                    std::fabs(this->setpoint_ - this->goal_setpoint_) > std::fabs(prev_setpoint - this->goal_setpoint_);
  const bool other_mode = lit(prev) && p == (heat ? Panel::PROGRAM : Panel::MANUAL) && p != prev;
  const bool menu = running(prev) && prev != Panel::MENU && p == Panel::MENU;
  if (!away && !other_mode && !menu)
    return;
  this->hand_ms_ = now;
  if (away)
    this->keep_setpoint_(now);
  this->adopt_panel_();
  this->finish_goal_("changed on the panel", now);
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
  if (this->mode() == Mode::OFF)
    return this->saved_.setpoint;  // the one for when it is turned on
  if (this->mode() != Mode::HEAT)
    return NAN;
  // Until the panel shows the setpoint (after the ESP restarts), the saved one: without a
  // target, Home Assistant hides the setpoint control.
  return std::isnan(this->setpoint_) ? this->saved_.setpoint : this->setpoint_;
}

// ---------------------------------------------------------------------------------------------
// Writing: goal and key presses
// ---------------------------------------------------------------------------------------------
// Whether, without a new order for the mode, the radiator is off and stays off. While the panel is
// not known, or the board is about to get its last mode back, it is the saved mode that counts.
bool Controller::stays_off_() const {
  if (this->goal_active_)
    return this->goal_mode_ == Mode::OFF;
  if (this->no_power_ || this->power_lost_)
    return this->saved_.mode == Mode::OFF || !this->restore_after_power_loss_;
  return (this->panel_ == Panel::UNKNOWN ? this->saved_.mode : this->observed_mode_()) == Mode::OFF;
}

void Controller::set(const Mode *mode, const float *setpoint, Ms now) {
  this->since_last_tick_(now);  // logs a jump of the clock
  Mode m = mode != nullptr ? *mode : this->mode();
  float sp;
  if (setpoint != nullptr) {
    sp = std::fmax(MIN_SETPOINT, std::fmin(MAX_SETPOINT, std::round(*setpoint * 2.0f) / 2.0f));
    if (mode == nullptr && this->stays_off_()) {
      this->log_(LogLevel::INFO, "Setpoint %.1f kept for when the radiator is turned on", sp);
      this->saved_.setpoint = sp;
      this->saved_.setpoint_lost = true;
      this->store_(now, SAVE_GOAL_DELAY_MS);
      this->host_->changed();
      return;
    }
    // The setpoint can only be set in manual: changing it from program mode switches to manual.
    // If the call also asks for another mode, it is kept for the next time in manual.
    if (mode == nullptr)
      m = Mode::HEAT;
    else if (m != Mode::HEAT)
      this->saved_.setpoint_lost = true;
  } else {
    // The one in use, unless another one has been asked for: it is still on its way, or waiting
    // for the next time in manual.
    const bool asked = this->goal_active_ || this->given_up_() || this->saved_.setpoint_lost ||
                       this->observed_mode_() != Mode::HEAT;
    sp = asked ? this->saved_.setpoint : this->setpoint_;
    if (std::isnan(sp))
      sp = asked ? this->setpoint_ : this->saved_.setpoint;
  }

  this->saved_.mode = m;
  this->saved_.setpoint = sp;
  if (!this->no_power_) {
    if (this->power_lost_ && !running(this->panel_))
      this->lose_setpoint_(now);
    this->starting_ = this->power_lost_ = false;  // nothing to restore: this is what they want
  }
  this->start_goal_(m, sp, now);
  this->log_(LogLevel::INFO, "Goal: mode %s, setpoint %.1f", mode_name(m), this->goal_setpoint_);
  this->host_->changed();
}

void Controller::start_goal_(Mode mode, float setpoint, Ms now, uint8_t tries) {
  this->goal_mode_ = mode;
  this->goal_setpoint_ = mode == Mode::HEAT ? setpoint : NAN;
  this->goal_active_ = true;
  this->goal_cut_ = false;
  this->goal_ms_ = now;
  this->goal_elapsed_ms_ = 0;
  this->goal_presses_ = 0;
  this->goal_seen_on_ = this->goal_light_off_ = false;
  this->goal_frames_ = 0;
  this->goal_saves_ = 0;
  this->saved_.goal_tries = tries;
  // If the ESP has just pressed a key for another goal, it may be closing the relay: a restart now
  // must not bring that goal back.
  this->store_(now, this->key_down_ || now < this->next_action_ms_ ? 0 : SAVE_GOAL_DELAY_MS);
}

void Controller::finish_goal_(const char *why, Ms now, uint8_t tries) {
  this->log_(LogLevel::INFO, "Goal finished (%s): panel %s, setpoint %.1f", why, this->panel_name(), this->setpoint_);
  this->goal_active_ = false;
  this->saved_.goal_tries = tries;
  this->store_(now, 0);
  this->host_->changed();
}

// The board comes back from a power cut with the factory setpoint. The restore puts back the last
// one, but if the radiator was off there is nothing to restore: it is put back once someone turns
// it on in manual (step_light_()), like one asked for while it was off (set()). Saved, because
// turning it on is when the ESP may restart.
void Controller::lose_setpoint_(Ms now) {
  if (!this->restore_after_power_loss_ || this->saved_.setpoint_lost || std::isnan(this->saved_.setpoint))
    return;
  this->saved_.setpoint_lost = true;
  this->store_(now, SAVE_MODE_DELAY_MS);
}

// The setpoint of the board is the one asked for, or someone has used up or down: even if they only
// looked at it, that is the one they have left.
void Controller::keep_setpoint_(Ms now) {
  if (!this->saved_.setpoint_lost)
    return;
  this->saved_.setpoint_lost = false;
  this->store_(now, 0);  // the next press may close the relay
}

// What the panel shows is what a power cut has to bring back, whoever changed it. Returns whether
// it is something new.
bool Controller::adopt_panel_() {
  if (this->panel_ == Panel::UNKNOWN || this->panel_ == Panel::NO_POWER || this->panel_ == Panel::MENU)
    return false;
  const Saved before = this->saved_;
  this->saved_.mode = this->observed_mode_();
  // After the ESP restarts the setpoint stays unknown until the panel shows it: keep the saved one.
  if (this->saved_.mode == Mode::HEAT && !std::isnan(this->setpoint_) && !this->saved_.setpoint_lost)
    this->saved_.setpoint = this->setpoint_;
  return !(this->saved_ == before);
}

// Unless it is not known yet, or it is not what was asked for.
void Controller::remember_panel_(Ms now) {
  if (this->goal_active_ || this->starting_ || this->no_power_ || this->given_up_())
    return;
  const Mode before = this->saved_.mode;
  if (this->adopt_panel_()) {
    if (this->saved_.mode == before)
      this->store_(now, SAVE_DELAY_MS);
    else
      this->store_(now, this->saved_.mode == Mode::OFF ? SAVE_OFF_DELAY_MS : SAVE_MODE_DELAY_MS);
  }
}

// saved_ has changed: in the flash after `delay` at most.
void Controller::store_(Ms now, Ms delay) {
  this->host_->save(this->saved_);
  // Going back to what was written does not undo this: ESPHome may write what is waiting at any
  // moment.
  if (!(this->saved_ == this->written_))
    this->dirty_ = true;
  if (this->sync_ms_ == 0 || now + delay < this->sync_ms_)
    this->sync_ms_ = now + delay;
  if (delay == 0)
    this->sync_(now);
}

// Returns whether the flash has it.
bool Controller::sync_(Ms now) {
  this->sync_ms_ = 0;
  if (!this->dirty_)
    return true;
  this->host_->save(this->saved_);  // again: a failed write forgets what was waiting
  if (this->host_->sync()) {
    this->written_ = this->saved_;
    this->dirty_ = false;
    return true;
  }
  this->log_(LogLevel::WARN, "Could not write to the flash: trying again in %u s", (unsigned) (SAVE_RETRY_MS / 1000));
  this->sync_ms_ = now + SAVE_RETRY_MS;
  return false;
}

// A key press on the way to a goal. The goal is in the flash before the first one: turning on
// closes the relay, and the interference can restart the ESP. If it cannot be written, turning
// off does not wait for it, and anything else only for a moment.
void Controller::press_for_goal_(Key key, Ms now, uint32_t ms) {
  if (this->dirty_ && this->goal_saves_ < GOAL_MAX_SAVES) {
    this->goal_saves_++;
    if (!this->sync_(now) && this->goal_mode_ != Mode::OFF)
      this->next_action_ms_ = now + GOAL_SAVE_RETRY_MS;
    return;  // writing takes a while: look at the panel again
  }
  this->press_(key, ms);
}

void Controller::press_(Key key, uint32_t ms) {
  this->log_(LogLevel::DEBUG, "Pressing %s (%u ms) on '%s'", key_name(key), (unsigned) ms, this->display_text_.c_str());
  // From when the key is really down: a long press cut short is another key.
  this->release_ms_ = this->host_->key_down(key, ms) + ms;
  this->auto_press_ = this->effect_pending_ = true;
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
  ms = ms < 50 ? 50 : (ms > MAX_PRESS_MS ? MAX_PRESS_MS : ms);
  this->log_(LogLevel::INFO, "Manual key press: %s, %u ms, display '%s'", key_name(key), (unsigned) ms,
             this->display_text_.c_str());
  this->peek_active_ = false;
  this->press_(key, ms);
  this->auto_press_ = this->effect_pending_ = false;  // counts as a press by hand
}

// Whether the panel shows right now what the last stable frame said. Without this, no key is
// pressed: it could be the wrong one.
bool Controller::reading_is_current_(Ms now) const {
  return !this->no_power_ && this->panel_known_ && !this->missed_ && this->tracker_.settled() &&
         now - this->reading_ms_ <= FRESH_MS;
}

// The scan is back, because the ESP has started or because the board was without mains. Once the
// panel is known, and unless someone has already changed it by hand (on_hand_):
//
// - After a power cut the board comes back in standby: put back the last known state.
// - If only the ESP restarted, the board kept running and what it shows is right. The exception
//   is a goal the restart cut short, which is taken up again; but not to turn it on. The ESP
//   restarts when the relay closes, so the radiator was already on: if it is off now, someone has
//   turned it off meanwhile.
void Controller::decide_after_start_(Ms now) {
  if (this->panel_ == Panel::UNKNOWN || this->panel_ == Panel::NO_POWER)
    return;
  if (this->power_lost_ && now - this->power_back_ms_ <= RESTORE_DELAY_MS)
    return;
  const bool board_reset =
      this->power_lost_ && (this->panel_ == Panel::STANDBY || this->panel_ == Panel::FIRST_START);
  if (board_reset)
    this->lose_setpoint_(now);
  this->starting_ = this->power_lost_ = false;

  const Mode mode = this->saved_.mode;
  const uint8_t tries = this->saved_.goal_tries;
  if (this->goal_active_) {  // asked for while there was no mains
    this->goal_elapsed_ms_ = 0;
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
    this->goal_ms_ = this->power_back_ms_;  // asked for before the restart
    this->goal_seen_on_ = this->on_ms_ >= this->goal_ms_;
    return;
  } else {
    this->log_(LogLevel::INFO, "Board already running (panel %s): nothing to restore", this->panel_name());
    if (!std::isnan(this->setpoint_))
      this->keep_setpoint_(now);  // seen since the ESP started, and not because of it: someone is using it
  }
  this->saved_.goal_tries = 0;
  this->adopt_panel_();
  this->store_(now, 0);
}

void Controller::step_(Ms now) {
  // It was on, and now it is off. The only key that does it is I/O, and the ESP does not press it
  // on the way to manual or program: someone has, and off it stays. This comes first: it does not
  // wait for a key to be released, and it is not a goal given up.
  if (this->goal_active_ && !this->starting_ && this->goal_mode_ != Mode::OFF && this->goal_seen_on_ &&
      this->panel_ == Panel::STANDBY && this->on_frames_ == 0) {
    if (now - this->on_ms_ >= HAND_OFF_MS) {
      this->saved_.mode = Mode::OFF;
      this->finish_goal_("turned off on the panel", now);
    }
    return;
  }
  if (this->key_down_ || now < this->next_action_ms_ || this->no_power_)
    return;
  if (this->goal_active_ && !this->starting_ &&
      (this->goal_elapsed_ms_ > GOAL_TIMEOUT_MS || this->goal_presses_ >= GOAL_MAX_PRESSES)) {
    this->log_(LogLevel::WARN, "Could not reach the goal (%u presses in %.1f s, panel %s, display '%s')",
               this->goal_presses_, this->goal_elapsed_ms_ / 1000.0, this->panel_name(),
               this->display_text_.c_str());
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
  if (this->goal_frames_ < Tracker::STABLE_FRAMES)
    return;  // the reading is from before the goal

  const bool want_off = this->goal_mode_ == Mode::OFF;
  const bool want_heat = this->goal_mode_ == Mode::HEAT;

  switch (this->panel_) {
    case Panel::NO_POWER:
    case Panel::UNKNOWN:
      return;  // wait
    case Panel::FIRST_START:
      if (want_off)
        return this->finish_goal_("off", now);
      return this->press_for_goal_(KEY_OK, now);
    case Panel::STANDBY:
      if (want_off)
        return this->finish_goal_("off", now);
      if (this->goal_seen_on_)
        return;  // on a moment ago: see above
      return this->press_for_goal_(KEY_POWER, now);
    case Panel::MENU:
      return this->press_for_goal_(KEY_PROG, now);  // leave the menu (leaves the board in program mode)
    case Panel::DISPLAY_OFF:
      if (want_off)
        return this->press_for_goal_(KEY_POWER, now);
      return this->press_for_goal_(KEY_DOWN, now);  // turns the light on; in manual it only shows the setpoint
    case Panel::PROGRAM:
      if (want_off)
        return this->press_for_goal_(KEY_POWER, now);
      if (want_heat)
        return this->press_for_goal_(KEY_MANUAL, now);
      return this->finish_goal_("program mode", now);
    case Panel::MANUAL:
      if (want_off)
        return this->press_for_goal_(KEY_POWER, now);
      if (!want_heat)
        return this->press_for_goal_(KEY_PROG, now, PROG_LONG_MS);  // opens the menu; leaving it ends in program
      if (std::isnan(this->goal_setpoint_))
        return this->finish_goal_("manual mode", now);
      if (!this->setpoint_shown_)
        return this->press_for_goal_(KEY_UP, now);  // the first press only shows the setpoint
      if (std::fabs(this->setpoint_ - this->goal_setpoint_) < 0.25f) {
        this->keep_setpoint_(now);
        return this->finish_goal_("setpoint", now);
      }
      return this->press_for_goal_(this->setpoint_ < this->goal_setpoint_ ? KEY_UP : KEY_DOWN, now);
  }
}

// ---------------------------------------------------------------------------------------------
// Display light and temperature peek
// ---------------------------------------------------------------------------------------------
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
    this->press_(KEY_LEFT);
    return true;
  }

  // Turned on by hand, in manual, with a setpoint that is not the one that counts (after a power
  // cut, or because another one was asked for while it was off), and they have not touched it: put
  // that one. A goal like any other, but it does not turn the radiator on: it is on now, so if the
  // next frames show it off, someone has turned it off.
  if (this->saved_.setpoint_lost && this->observed_mode_() == Mode::HEAT && !this->given_up_()) {
    this->log_(LogLevel::INFO, "The board has another setpoint: putting back %.1f", this->saved_.setpoint);
    this->start_goal_(Mode::HEAT, this->saved_.setpoint, now);
    this->goal_seen_on_ = true;
    return true;
  }

  // Setpoint unknown (the ESP restarted): in manual, the first press of up only shows it.
  if (!std::isnan(this->setpoint_)) {
    this->setpoint_tries_ = 0;
  } else if (this->panel_ == Panel::MANUAL && this->setpoint_tries_ < LIGHT_MAX_TRIES) {
    this->setpoint_tries_++;
    this->log_(LogLevel::DEBUG, "Setpoint unknown: pressing up to show it");
    this->press_(KEY_UP);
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
  this->press_(KEY_LEFT);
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
