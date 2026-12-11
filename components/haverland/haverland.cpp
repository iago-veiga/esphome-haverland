#include "haverland.h"

#include <cmath>

#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::haverland {

static const char *const TAG = "haverland";

static const char *const KEY_NAME[KEY_COUNT] = {"ok", "up", "prog", "down", "manual", "left", "power"};

static constexpr float MIN_SETPOINT = 5.0f;   // measured on the panel
static constexpr float MAX_SETPOINT = 32.0f;  // measured on the panel
static constexpr uint32_t GAP_MS = 600;       // after releasing a key, before deciding the next
static constexpr uint32_t GOAL_TIMEOUT_MS = 90000;
static constexpr uint16_t GOAL_MAX_PRESSES = 100;
static constexpr uint32_t NO_SCAN_MS = 300;         // no D1 edges = no mains
static constexpr uint32_t RESTORE_DELAY_MS = 3000;  // after mains returns, before restoring
static constexpr uint32_t RESTORE_DECIDE_MS = 15000; // longest wait for a known panel state
static constexpr uint32_t PROG_LONG_MS = 2100;      // PROG held this long opens the menu
static constexpr uint32_t NOISE_GAP_US = 5000;      // D1 edges closer than this are noise
static constexpr uint32_t NOISE_BURST = 20;         // noise edges in a row that mute D1
static constexpr uint32_t MUTE_MS = 100;            // how long D1 stays muted after a burst
static constexpr uint32_t SETTLE_MS = 2000;         // after the ESP's own press, before trusting the panel
static constexpr uint32_t HAND_IDLE_MS = 15000;     // after someone uses the panel, before fixing the light
static constexpr uint32_t PEEK_MAX_MS = 6000;       // longest the light stays on for a peek
static constexpr uint32_t PEEK_RETRY_MS = 60000;    // peek interval while there is no reading
static constexpr uint32_t PEEK_FIRST_MS = 10000;    // first peek after the ESP starts
// The heat-demand dot blinks (~0.2 s off every 0.4 s), and the tracker only sees the blink
// after two cycles: until then an off phase looks like the end of the demand. A demand ends
// once the dot has been off this long.
static constexpr uint32_t DEMAND_HOLD_MS = 1000;
static constexpr uint8_t LIGHT_MAX_TRIES = 3;       // presses of the left key before giving up

static inline uint32_t now_ms() { return (uint32_t) (esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------------------------------------
// Interrupt-driven sampling. 2.5 ms slots: D1, D5, D4, D3, D2; two readings per slot, at +0.625
// and +1.875 ms (marsan.h explains why not mid-slot).
// ---------------------------------------------------------------------------------------------
static const uint32_t SAMPLE_OFFSET_US[10] = {625, 1875, 3125, 4375, 5625, 6875, 8125, 9375, 10625, 11875};

void HaverlandClimate::d1_isr_(void *arg) {
  auto *self = static_cast<HaverlandClimate *>(arg);
  uint64_t t0;
  gptimer_get_raw_count(self->timer_, &t0);
  self->last_edge_ms_.store((uint32_t) (esp_timer_get_time() / 1000), std::memory_order_relaxed);

  if (self->last_edge_t_ != 0) {
    uint32_t gap = (uint32_t) (t0 - self->last_edge_t_);
    if (gap < NOISE_GAP_US) {
      // Not a frame start: noise. Count it and, if it keeps coming, stop listening for a while.
      self->last_edge_t_ = t0;
      self->noise_edges_.fetch_add(1, std::memory_order_relaxed);
      if (++self->burst_ >= NOISE_BURST) {
        gpio_intr_disable(static_cast<gpio_num_t>(self->pins_.d1));
        self->d1_muted_.store(true, std::memory_order_relaxed);
      }
      self->sample_idx_ = 10;  // drop the frame in progress
      self->frame_t0_ = 0;
      return;
    }
    self->burst_ = 0;
    if (gap > self->max_gap_us_.load(std::memory_order_relaxed))
      self->max_gap_us_.store(gap, std::memory_order_relaxed);
  }
  self->last_edge_t_ = t0;

  // The previous frame counts if it was read completely and lasted as long as it should.
  BaseType_t woken = pdFALSE;
  if (self->sample_idx_ == 10 && self->frame_t0_ != 0) {
    uint64_t period = t0 - self->frame_t0_;
    if (period > marsan::FRAME_US - 500 && period < marsan::FRAME_US + 500) {
      xQueueSendFromISR(self->queue_, &self->cur_, &woken);
    } else {
      self->bad_period_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  self->frame_t0_ = t0;
  self->sample_idx_ = 0;
  gptimer_alarm_config_t alarm{};
  alarm.alarm_count = t0 + SAMPLE_OFFSET_US[0];
  gptimer_set_alarm_action(self->timer_, &alarm);
  if (woken)
    portYIELD_FROM_ISR();
}

bool HaverlandClimate::alarm_isr_(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *arg) {
  auto *self = static_cast<HaverlandClimate *>(arg);
  const uint32_t port = REG_READ(GPIO_IN_REG);
  int i = self->sample_idx_;
  if (i >= 10)
    return false;
  if (i % 2 == 0)
    self->cur_.a[i / 2] = port;
  else
    self->cur_.b[i / 2] = port;
  self->sample_idx_ = ++i;
  if (i < 10) {
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = self->frame_t0_ + SAMPLE_OFFSET_US[i];
    gptimer_set_alarm_action(timer, &alarm);
  } else {
    gptimer_set_alarm_action(timer, nullptr);
  }
  return false;
}

void HaverlandClimate::setup() {
  // Inputs: the harness already has 10 kΩ to ground on every line.
  gpio_config_t in{};
  in.pin_bit_mask = this->pins_.inputMask();
  in.mode = GPIO_MODE_INPUT;
  in.pull_up_en = GPIO_PULLUP_DISABLE;
  in.pull_down_en = GPIO_PULLDOWN_DISABLE;
  in.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&in);

  // Outputs to the optocouplers, low (key released).
  uint64_t out_mask = 0;
  for (auto g : this->key_gpio_) {
    out_mask |= 1ULL << g;
    gpio_set_level(g, 0);
  }
  gpio_config_t out{};
  out.pin_bit_mask = out_mask;
  out.mode = GPIO_MODE_OUTPUT;
  out.pull_up_en = GPIO_PULLUP_DISABLE;
  out.pull_down_en = GPIO_PULLDOWN_DISABLE;
  out.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&out);
  for (auto g : this->key_gpio_)
    gpio_set_level(g, 0);

  // Own version so it does not clash with the restore preference of the Climate class.
  this->pref_ = this->make_entity_preference<Persisted>(0x48415645);  // 'HAVE'
  if (!this->pref_.load(&this->persisted_)) {
    this->persisted_ = {static_cast<uint8_t>(climate::CLIMATE_MODE_OFF), NAN};
  }

  this->light_pref_ = this->make_entity_preference<PersistedLight>(0x4841564C);  // 'HAVL'
  PersistedLight lp{1, 0};
  if (this->light_pref_.load(&lp)) {
    this->light_wanted_ = lp.light != 0;
    this->peek_enabled_ = lp.peek != 0;
  }
  this->publish_light_switches_();

  this->mode = climate::CLIMATE_MODE_OFF;
  this->action = climate::CLIMATE_ACTION_OFF;
  this->target_temperature = this->persisted_.setpoint;
  this->queue_ = xQueueCreate(64, sizeof(RawFrame));
  if (this->room_sensor_ != nullptr)
    this->room_sensor_->add_on_state_callback([this](float) { this->publish_climate_(); });

  // Free-running 1 MHz timer: its count timestamps each frame start and its alarms trigger
  // the readings.
  gptimer_config_t tc{};
  tc.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  tc.direction = GPTIMER_COUNT_UP;
  tc.resolution_hz = 1000000;
  if (gptimer_new_timer(&tc, &this->timer_) != ESP_OK) {
    ESP_LOGE(TAG, "Could not create the timer");
    this->mark_failed();
    return;
  }
  gptimer_event_callbacks_t cbs{};
  cbs.on_alarm = &HaverlandClimate::alarm_isr_;
  gptimer_register_event_callbacks(this->timer_, &cbs, this);
  gptimer_enable(this->timer_);
  gptimer_start(this->timer_);

  // Interrupt on the rising edge of D1.
  esp_err_t err = gpio_install_isr_service(0);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {  // INVALID_STATE: already installed
    ESP_LOGE(TAG, "Could not install the GPIO interrupt service");
    this->mark_failed();
    return;
  }
  const auto d1 = static_cast<gpio_num_t>(this->pins_.d1);
  gpio_set_intr_type(d1, GPIO_INTR_POSEDGE);
  gpio_isr_handler_add(d1, &HaverlandClimate::d1_isr_, this);
  gpio_intr_enable(d1);
}

void HaverlandClimate::dump_config() {
  LOG_CLIMATE("", "Haverland RC-E (MARSAN-05)", this);
  ESP_LOGCONFIG(TAG, "  Heater power: %.0f W, restore after power loss: %s", this->heater_power_,
                YESNO(this->restore_after_power_loss_));
  ESP_LOGCONFIG(TAG, "  Segments Y1-Y8: GPIO %u %u %u %u %u %u %u %u", this->pins_.y[0], this->pins_.y[1],
                this->pins_.y[2], this->pins_.y[3], this->pins_.y[4], this->pins_.y[5], this->pins_.y[6],
                this->pins_.y[7]);
  ESP_LOGCONFIG(TAG, "  D1: GPIO %u, LEDs PROG/manual/comfort/eco: GPIO %u/%u/%u/%u, relay: GPIO %u",
                this->pins_.d1, this->pins_.prog, this->pins_.manual, this->pins_.comfort, this->pins_.eco,
                this->pins_.relay);
  ESP_LOGCONFIG(TAG, "  Keys ok/up/prog/down/manual/left/power: GPIO %d/%d/%d/%d/%d/%d/%d", this->key_gpio_[0],
                this->key_gpio_[1], this->key_gpio_[2], this->key_gpio_[3], this->key_gpio_[4], this->key_gpio_[5],
                this->key_gpio_[6]);
  ESP_LOGCONFIG(TAG, "  Saved: mode %u, setpoint %.1f", this->persisted_.mode, this->persisted_.setpoint);
  ESP_LOGCONFIG(TAG, "  Temperature timeout: %u s", (unsigned) (this->temperature_timeout_ms_ / 1000));
  if (this->room_sensor_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Room temperature sensor: '%s' (%s)", this->room_sensor_->get_name().c_str(),
                  this->room_always_ ? "always" : "when the panel cannot read it");
  if (this->light_switch_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Display light: %s (saved)", ONOFF(this->light_wanted_));
  if (this->peek_switch_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Temperature peek with the light off: %s, every %u s", ONOFF(this->peek_enabled_),
                  (unsigned) (this->peek_interval_ms_ / 1000));
  LOG_SENSOR("  ", "Temperature", this->temperature_sensor_);
  LOG_SENSOR("  ", "Power", this->power_sensor_);
  LOG_BINARY_SENSOR("  ", "Relay", this->relay_sensor_);
  LOG_BINARY_SENSOR("  ", "Heat demand", this->heat_demand_sensor_);
  LOG_TEXT_SENSOR("  ", "Display", this->display_sensor_);
  LOG_TEXT_SENSOR("  ", "Panel state", this->panel_state_sensor_);
}

climate::ClimateTraits HaverlandClimate::traits() {
  climate::ClimateTraits t;
  t.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE | climate::CLIMATE_SUPPORTS_ACTION);
  t.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_AUTO});
  t.set_visual_min_temperature(MIN_SETPOINT);
  t.set_visual_max_temperature(MAX_SETPOINT);
  t.set_visual_target_temperature_step(0.5f);
  t.set_visual_current_temperature_step(0.5f);
  return t;
}

// ---------------------------------------------------------------------------------------------
// Reading the panel
// ---------------------------------------------------------------------------------------------
void HaverlandClimate::loop() {
  const uint32_t now = now_ms();

  if (this->key_down_ && (int32_t) (now - this->release_ms_) >= 0) {
    gpio_set_level(this->key_gpio_[this->key_], 0);
    this->key_down_ = false;
    this->next_action_ms_ = now + GAP_MS;
    if (this->auto_press_)
      this->auto_release_ms_ = now;
  }

  RawFrame r;
  bool got_frames = false;
  for (int n = 0; n < 16 && xQueueReceive(this->queue_, &r, 0) == pdTRUE; n++) {
    marsan::Frame f;
    if (!marsan::assemble(this->pins_, r.a, r.b, f)) {
      this->frames_bad_++;
      continue;
    }
    this->frames_ok_++;
    got_frames = true;
    if (this->tracker_.feed(f))
      this->on_stable_frame_();
  }
  // The stable frame only changes when the display does: while it keeps showing the same
  // temperature, the reading is still fresh.
  if (got_frames && this->shows_temperature_) {
    this->temperature_ms_ = now;
    this->peek_last_ms_ = now;
  }
  // Signed: on_stable_frame_() stamps demand_ms_ with a fresh now_ms().
  if (this->demand_ && !this->demand_dot_ && (int32_t) (now - this->demand_ms_) >= (int32_t) DEMAND_HOLD_MS) {
    this->demand_ = false;
    this->publish_all_();
  }

  // Noise on D1 (see d1_isr_): re-enable the interrupt after a burst, and report it.
  if (this->d1_muted_.load(std::memory_order_relaxed)) {
    if (this->muted_ms_ == 0) {
      this->muted_ms_ = now;
    } else if (now - this->muted_ms_ >= MUTE_MS) {
      this->muted_ms_ = 0;
      this->burst_ = 0;
      this->d1_muted_.store(false, std::memory_order_relaxed);
      this->last_edge_ms_.store(now, std::memory_order_relaxed);  // not a power cut
      gpio_intr_enable(static_cast<gpio_num_t>(this->pins_.d1));
    }
  }
  const uint32_t noise = this->noise_edges_.load(std::memory_order_relaxed);
  if (noise != 0 && now - this->noise_logged_ms_ >= 10000) {
    this->noise_edges_.fetch_sub(noise, std::memory_order_relaxed);
    this->noise_total_ += noise;
    this->noise_logged_ms_ = now;
    ESP_LOGW(TAG, "Noise on the D1 line: %u spurious edges in the last 10 s (%u in total). Check the D1 "
                  "wire and keep it away from mains and the relay.",
             (unsigned) noise, (unsigned) this->noise_total_);
  }

  // Gaps in the scan (more than 4 frames without a D1 edge) are logged: the board pauses
  // the scan for ~64 ms now and then inside the menu.
  const uint32_t gap = this->max_gap_us_.load(std::memory_order_relaxed);
  if (gap > 4 * marsan::FRAME_US) {
    this->max_gap_us_.store(0, std::memory_order_relaxed);
    ESP_LOGD(TAG, "Scan gap of %.1f ms (panel %s, display '%s')", gap / 1000.0f, this->panel_name_(),
             this->display_text_.c_str());
  }

  // No scan = no mains. When it returns, the board starts in standby.
  // Signed: the interrupt may have stored an edge later than `now`.
  const int32_t since_edge = (int32_t) (now - this->last_edge_ms_.load(std::memory_order_relaxed));
  const bool scanning = since_edge < (int32_t) NO_SCAN_MS;
  if (!scanning && !this->no_power_) {
    ESP_LOGW(TAG, "No display scan: the board has no mains");
    this->no_power_ = true;
    this->panel_ = Panel::NO_POWER;
    this->tracker_.reset();
    this->relay_ = this->demand_ = this->demand_dot_ = false;
    this->setpoint_shown_ = false;
    this->shows_temperature_ = false;
    this->peek_active_ = false;
    this->publish_all_();
  } else if (scanning && this->no_power_) {
    ESP_LOGI(TAG, "Display scan detected: the board has mains");
    this->no_power_ = false;
    this->power_back_ms_ = now;
    this->pending_restore_ = this->restore_after_power_loss_;
  }

  // The panel reading goes stale while the radiator is off: drop it after the timeout.
  // Signed: on_stable_frame_() above stamps temperature_ms_ with a fresh now_ms(), which can
  // be later than `now`; unsigned, that difference wraps and the reading is dropped at once.
  if (!std::isnan(this->temperature_) && this->temperature_timeout_ms_ != 0 &&
      (int32_t) (now - this->temperature_ms_) > (int32_t) this->temperature_timeout_ms_) {
    ESP_LOGD(TAG, "No temperature on the panel for %u s: unknown", (unsigned) (this->temperature_timeout_ms_ / 1000));
    this->temperature_ = NAN;
    if (this->temperature_sensor_ != nullptr)
      this->temperature_sensor_->publish_state(NAN);
    this->publish_climate_();
  }

  // The display text is published at most once per second (Pr:Hd blinks as a whole).
  if (this->display_sensor_ != nullptr && this->display_text_ != this->display_published_ &&
      now - this->display_published_ms_ >= 1000) {
    this->display_published_ = this->display_text_;
    this->display_published_ms_ = now;
    this->display_sensor_->publish_state(this->display_text_);
  }

  this->step_goal_();
}

Panel HaverlandClimate::classify_(const marsan::Frame &f) const {
  const std::string t = marsan::text(f);
  if (t.rfind("Pr", 0) == 0)
    return Panel::FIRST_START;
  if (f.status & marsan::ST_PROG)
    return Panel::MENU;
  if (marsan::blank(f)) {
    if (f.status == 0)
      return (f.d5 & marsan::D5_DOT) ? Panel::STANDBY : Panel::UNKNOWN;  // dark phase of Pr:Hd
    return Panel::DISPLAY_OFF;
  }
  if (f.status & marsan::ST_MANUAL)
    return Panel::MANUAL;
  if (f.status & (marsan::ST_COMFORT | marsan::ST_ECO))
    return Panel::PROGRAM;
  return Panel::UNKNOWN;
}

void HaverlandClimate::on_stable_frame_() {
  this->frame_ = this->tracker_.stable();
  const marsan::Frame &f = this->frame_;
  const uint32_t now = now_ms();

  if (this->trace_)
    ESP_LOGI(TAG, "frame: %s", marsan::describe(f, this->tracker_.blinkMask()).c_str());

  const Panel prev = this->panel_;
  const bool prev_setpoint_shown = this->setpoint_shown_;
  Panel p = this->classify_(f);
  if (p != Panel::UNKNOWN)
    this->panel_ = p;

  float v;
  this->shows_temperature_ = marsan::temperature(f, v);
  if (this->shows_temperature_) {
    this->temperature_ = v;
    this->temperature_ms_ = now;
    if (this->temperature_sensor_ != nullptr &&
        (!this->temperature_sensor_->has_state() || this->temperature_sensor_->state != v))
      this->temperature_sensor_->publish_state(v);
  }
  this->setpoint_shown_ = false;
  if ((f.status & marsan::ST_MANUAL) && !(f.status & marsan::ST_PROG) && marsan::setpoint(f, v)) {
    this->setpoint_ = v;
    this->setpoint_shown_ = true;
  }
  this->relay_ = f.relay;
  this->demand_dot_ = (f.dig[3] & marsan::D4_HEAT) != 0;
  if (this->demand_dot_) {
    this->demand_ms_ = now;
    this->demand_ = true;
  }
  this->display_text_ = marsan::text(f);

  // Someone using the panel by hand (a new panel state, or the setpoint shown by up/down).
  // Turning the light on or off there becomes the wanted state, and the ESP leaves the light
  // alone for a while.
  // The first state seen after a restart or a power cut is not a hand change.
  const bool known_before = prev != Panel::UNKNOWN && prev != Panel::NO_POWER;
  if (known_before && (this->panel_ != prev || (this->setpoint_shown_ && !prev_setpoint_shown)) &&
      !this->esp_acting_(now)) {
    this->hand_ms_ = now;
    this->light_tries_ = 0;
    const bool was_lit = prev == Panel::MANUAL || prev == Panel::PROGRAM;
    const bool is_lit = this->panel_ == Panel::MANUAL || this->panel_ == Panel::PROGRAM;
    bool wanted = this->light_wanted_;
    if (prev == Panel::DISPLAY_OFF && is_lit)
      wanted = true;
    else if (was_lit && this->panel_ == Panel::DISPLAY_OFF)
      wanted = false;
    if (wanted != this->light_wanted_) {
      ESP_LOGI(TAG, "Display light turned %s on the panel", wanted ? "on" : "off");
      this->light_wanted_ = wanted;
      this->save_light_();
      this->publish_light_switches_();
    }
  }

  climate::ClimateMode m = this->observed_mode_();
  if (m != climate::CLIMATE_MODE_OFF)
    this->last_on_mode_ = m;

  if (this->hold_persist_ && this->panel_ != this->held_panel_ && this->panel_ != Panel::NO_POWER)
    this->hold_persist_ = false;  // someone changed the panel by hand

  // Changes made on the panel are remembered too, to restore them after a power cut, except
  // right after mains returns (the board starts in standby by itself).
  if (!this->goal_active_ && !this->pending_restore_ && !this->hold_persist_ && now - this->power_back_ms_ > 10000 &&
      (this->panel_ == Panel::STANDBY || this->panel_ == Panel::MANUAL || this->panel_ == Panel::PROGRAM)) {
    // After the ESP restarts the setpoint stays unknown until the panel shows it: keep the saved one.
    const bool known = m == climate::CLIMATE_MODE_HEAT && !std::isnan(this->setpoint_);
    this->save_persisted_(m, known ? this->setpoint_ : this->persisted_.setpoint);
  }

  this->publish_all_();
}

climate::ClimateMode HaverlandClimate::observed_mode_() const {
  switch (this->panel_) {
    case Panel::MANUAL:
      return climate::CLIMATE_MODE_HEAT;
    case Panel::PROGRAM:
      return climate::CLIMATE_MODE_AUTO;
    case Panel::DISPLAY_OFF:
      return (this->frame_.status & marsan::ST_MANUAL) ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_AUTO;
    case Panel::MENU:
      return this->last_on_mode_;
    default:
      return climate::CLIMATE_MODE_OFF;
  }
}

const char *HaverlandClimate::panel_name_() const {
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
      if (this->frame_.status & marsan::ST_COMFORT)
        return "program (comfort)";
      if (this->frame_.status & marsan::ST_ECO)
        return "program (eco)";
      return "program";
    case Panel::MENU:
      return "programming menu";
    default:
      return "unknown";
  }
}

void HaverlandClimate::publish_all_() {
  if (this->relay_sensor_ != nullptr)
    this->relay_sensor_->publish_state(this->relay_);
  if (this->heat_demand_sensor_ != nullptr)
    this->heat_demand_sensor_->publish_state(this->demand_);
  if (this->power_sensor_ != nullptr) {
    float w = this->relay_ ? this->heater_power_ : 0.0f;
    if (!this->power_sensor_->has_state() || this->power_sensor_->state != w)
      this->power_sensor_->publish_state(w);
  }
  if (this->panel_state_sensor_ != nullptr) {
    const char *name = this->panel_name_();
    if (!this->panel_state_sensor_->has_state() || this->panel_state_sensor_->state != name)
      this->panel_state_sensor_->publish_state(name);
  }
  this->publish_climate_();
}

float HaverlandClimate::current_temperature_() const {
  if (this->room_sensor_ != nullptr && (this->room_always_ || std::isnan(this->temperature_)) &&
      this->room_sensor_->has_state())
    return this->room_sensor_->state;
  return this->temperature_;
}

void HaverlandClimate::publish_climate_() {
  climate::ClimateMode mode = this->goal_active_ ? this->goal_mode_ : this->observed_mode_();
  float target = NAN;
  if (this->goal_active_ && !std::isnan(this->goal_setpoint_))
    target = this->goal_setpoint_;
  else if (mode == climate::CLIMATE_MODE_HEAT)
    // Until the panel shows the setpoint (after the ESP restarts), the saved one: without a
    // target, Home Assistant hides the setpoint control.
    target = std::isnan(this->setpoint_) ? this->persisted_.setpoint : this->setpoint_;

  climate::ClimateAction action;
  if (this->relay_ || this->demand_)
    action = climate::CLIMATE_ACTION_HEATING;
  else if (this->observed_mode_() == climate::CLIMATE_MODE_OFF)
    action = climate::CLIMATE_ACTION_OFF;
  else
    action = climate::CLIMATE_ACTION_IDLE;

  bool same_target = (std::isnan(target) && std::isnan(this->target_temperature)) || target == this->target_temperature;
  const float current = this->current_temperature_();
  bool same_current = (std::isnan(current) && std::isnan(this->current_temperature)) ||
                      current == this->current_temperature;
  if (mode == this->mode && action == this->action && same_target && same_current)
    return;
  this->mode = mode;
  this->action = action;
  this->target_temperature = target;
  this->current_temperature = current;
  this->publish_state();
}

// ---------------------------------------------------------------------------------------------
// Writing: goal and key presses
// ---------------------------------------------------------------------------------------------
void HaverlandClimate::control(const climate::ClimateCall &call) {
  climate::ClimateMode mode = this->observed_mode_();
  float setpoint = NAN;

  if (call.get_mode().has_value())
    mode = *call.get_mode();
  if (call.get_target_temperature().has_value()) {
    float t = *call.get_target_temperature();
    t = std::round(t * 2.0f) / 2.0f;
    setpoint = std::fmax(MIN_SETPOINT, std::fmin(MAX_SETPOINT, t));
    // The setpoint can only be set in manual: changing it from another mode switches to manual.
    if (!call.get_mode().has_value() && mode != climate::CLIMATE_MODE_HEAT)
      mode = climate::CLIMATE_MODE_HEAT;
  } else if (mode == climate::CLIMATE_MODE_HEAT) {
    setpoint = std::isnan(this->setpoint_) ? this->persisted_.setpoint : this->setpoint_;
  }

  this->goal_mode_ = mode;
  this->goal_setpoint_ = mode == climate::CLIMATE_MODE_HEAT ? setpoint : NAN;
  this->goal_active_ = true;
  this->goal_started_ms_ = now_ms();
  this->goal_presses_ = 0;
  this->pending_restore_ = false;
  this->hold_persist_ = false;
  ESP_LOGI(TAG, "Goal: mode %s, setpoint %.1f", LOG_STR_ARG(climate::climate_mode_to_string(mode)),
           this->goal_setpoint_);
  this->save_persisted_(mode, mode == climate::CLIMATE_MODE_HEAT ? this->goal_setpoint_ : this->persisted_.setpoint);
  this->publish_climate_();
}

void HaverlandClimate::save_persisted_(climate::ClimateMode mode, float setpoint) {
  Persisted p{static_cast<uint8_t>(mode), setpoint};
  bool same_sp = (std::isnan(p.setpoint) && std::isnan(this->persisted_.setpoint)) || p.setpoint == this->persisted_.setpoint;
  if (p.mode == this->persisted_.mode && same_sp)
    return;
  this->persisted_ = p;
  this->pref_.save(&this->persisted_);
}

void HaverlandClimate::press_(Key key, uint32_t ms) {
  ESP_LOGD(TAG, "Pressing %s (%u ms) on '%s'", KEY_NAME[key], (unsigned) ms, this->display_text_.c_str());
  gpio_set_level(this->key_gpio_[key], 1);
  this->auto_press_ = true;
  this->key_ = key;
  this->key_down_ = true;
  this->release_ms_ = now_ms() + ms;
  this->goal_presses_++;
}

void HaverlandClimate::press_key(const std::string &name, uint32_t ms) {
  for (int k = 0; k < KEY_COUNT; k++) {
    if (name != KEY_NAME[k])
      continue;
    if (this->key_down_ || this->goal_active_) {
      ESP_LOGW(TAG, "Manual key press refused: another one is in progress");
      return;
    }
    ms = ms < 50 ? 50 : (ms > 10000 ? 10000 : ms);
    ESP_LOGI(TAG, "Manual key press: %s, %u ms, display '%s'", KEY_NAME[k], (unsigned) ms,
             this->display_text_.c_str());
    this->press_(static_cast<Key>(k), ms);
    this->auto_press_ = false;  // counts as a press by hand
    return;
  }
  ESP_LOGW(TAG, "Unknown key '%s' (ok, up, prog, down, manual, left, power)", name.c_str());
}

void HaverlandClimate::finish_goal_(const char *why) {
  ESP_LOGI(TAG, "Goal finished (%s): panel %s, setpoint %.1f", why, this->panel_name_(), this->setpoint_);
  this->goal_active_ = false;
  this->publish_all_();
}

void HaverlandClimate::step_goal_() {
  const uint32_t now = now_ms();
  if (this->key_down_ || (int32_t) (now - this->next_action_ms_) < 0)
    return;

  // After a power cut the board comes back in standby: put back the last known state.
  // The ESP also starts as if mains had just returned, but when only the ESP restarted (an OTA,
  // a crash) the board kept running: then there is nothing to put back, and doing it would undo
  // what was changed on the panel while the ESP was starting.
  if (this->pending_restore_ && !this->no_power_ && now - this->power_back_ms_ > RESTORE_DELAY_MS) {
    const bool board_reset = this->panel_ == Panel::STANDBY || this->panel_ == Panel::FIRST_START;
    if (!board_reset && (this->panel_ == Panel::UNKNOWN || this->panel_ == Panel::NO_POWER) &&
        now - this->power_back_ms_ < RESTORE_DECIDE_MS)
      return;  // the panel state is not known yet
    this->pending_restore_ = false;
    auto mode = static_cast<climate::ClimateMode>(this->persisted_.mode);
    if (!board_reset) {
      ESP_LOGI(TAG, "Board already running (panel %s): nothing to restore", this->panel_name_());
    } else if (mode != climate::CLIMATE_MODE_OFF) {
      ESP_LOGI(TAG, "Mains is back: restoring mode %s", LOG_STR_ARG(climate::climate_mode_to_string(mode)));
      this->goal_mode_ = mode;
      this->goal_setpoint_ = mode == climate::CLIMATE_MODE_HEAT ? this->persisted_.setpoint : NAN;
      this->goal_active_ = true;
      this->goal_started_ms_ = now;
      this->goal_presses_ = 0;
    }
  }

  if (!this->goal_active_) {
    this->step_light_();
    return;
  }
  if (now - this->goal_started_ms_ > GOAL_TIMEOUT_MS || this->goal_presses_ >= GOAL_MAX_PRESSES) {
    ESP_LOGW(TAG, "Could not reach the goal (%u presses, panel %s, display '%s')", this->goal_presses_,
             this->panel_name_(), this->display_text_.c_str());
    // Keep the saved goal: what the panel shows now is not what was asked for.
    this->hold_persist_ = true;
    this->held_panel_ = this->panel_;
    this->finish_goal_("given up");
    return;
  }

  const bool want_off = this->goal_mode_ == climate::CLIMATE_MODE_OFF;
  const bool want_heat = this->goal_mode_ == climate::CLIMATE_MODE_HEAT;

  switch (this->panel_) {
    case Panel::NO_POWER:
    case Panel::UNKNOWN:
      return;  // wait
    case Panel::FIRST_START:
      if (want_off)
        return this->finish_goal_("off");
      return this->press_(KEY_OK);
    case Panel::STANDBY:
      if (want_off)
        return this->finish_goal_("off");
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
      return this->finish_goal_("program mode");
    case Panel::MANUAL:
      if (want_off)
        return this->press_(KEY_POWER);
      if (!want_heat)
        return this->press_(KEY_PROG, PROG_LONG_MS);  // opens the menu; leaving it ends in program
      if (std::isnan(this->goal_setpoint_))
        return this->finish_goal_("manual mode");
      if (!this->setpoint_shown_)
        return this->press_(KEY_UP);  // the first press only shows the setpoint
      if (std::fabs(this->setpoint_ - this->goal_setpoint_) < 0.25f)
        return this->finish_goal_("setpoint");
      return this->press_(this->setpoint_ < this->goal_setpoint_ ? KEY_UP : KEY_DOWN);
  }
}

// ---------------------------------------------------------------------------------------------
// Display light and temperature peek
// ---------------------------------------------------------------------------------------------
bool HaverlandClimate::esp_acting_(uint32_t now) const {
  if (this->goal_active_ || this->peek_active_ || (this->key_down_ && this->auto_press_))
    return true;
  return this->auto_release_ms_ != 0 && (int32_t) (now - this->auto_release_ms_) < (int32_t) SETTLE_MS;
}

// One step towards the wanted light, when there is no goal. Returns true while busy.
bool HaverlandClimate::step_light_() {
  const uint32_t now = now_ms();
  if (this->no_power_ || this->pending_restore_)
    return false;
  const bool lit = this->panel_ == Panel::MANUAL || this->panel_ == Panel::PROGRAM;
  const bool dark = this->panel_ == Panel::DISPLAY_OFF;
  if (!lit && !dark) {  // off, menu, first start: nothing to do with the light
    this->peek_active_ = false;
    return false;
  }
  // A peek ends as soon as the temperature is read: the panel has already reacted, so the
  // light goes off again without waiting (it stays on for under a second).
  bool peek_read = false;
  if (this->peek_active_) {
    peek_read = lit && this->shows_temperature_ && (int32_t) (this->temperature_ms_ - this->peek_started_ms_) > 0;
    const bool late = now - this->peek_started_ms_ > PEEK_MAX_MS;
    if (!peek_read && !late)
      return true;
    if (peek_read)
      ESP_LOGD(TAG, "Peek: %.1f °C after %u ms", this->temperature_, (unsigned) (now - this->peek_started_ms_));
    else
      ESP_LOGW(TAG, "Peek: no temperature after %u ms (display '%s')", (unsigned) PEEK_MAX_MS,
               this->display_text_.c_str());
    this->peek_active_ = false;
    this->light_tries_ = 0;
  }

  // Otherwise wait until the panel has reacted to the last press of the ESP, and leave the
  // person at the panel alone for a while.
  if (!peek_read) {
    if (this->auto_release_ms_ != 0 && (int32_t) (now - this->auto_release_ms_) < (int32_t) SETTLE_MS)
      return true;
    if (this->hand_ms_ != 0 && (int32_t) (now - this->hand_ms_) < (int32_t) HAND_IDLE_MS)
      return false;
  }

  // Without a reading the peek does not wait for the whole interval: the first one comes
  // 10 s after the ESP starts, and then one every minute until it reads something.
  uint32_t peek_wait = this->peek_interval_ms_;
  if (std::isnan(this->temperature_))
    peek_wait = this->peek_last_ms_ == 0 ? PEEK_FIRST_MS : PEEK_RETRY_MS;
  if (dark && !this->light_wanted_ && this->peek_enabled_ && this->peek_interval_ms_ != 0 &&
      now - this->peek_last_ms_ >= peek_wait) {
    ESP_LOGD(TAG, "Peek: turning the light on to read the temperature");
    this->peek_active_ = true;
    this->peek_started_ms_ = now;
    this->peek_last_ms_ = now;
    this->press_(KEY_LEFT);
    return true;
  }

  // Setpoint unknown (the ESP restarted): in manual, the first press of up only shows it.
  if (!std::isnan(this->setpoint_)) {
    this->setpoint_tries_ = 0;
  } else if (this->panel_ == Panel::MANUAL && this->setpoint_tries_ < LIGHT_MAX_TRIES) {
    this->setpoint_tries_++;
    ESP_LOGD(TAG, "Setpoint unknown: pressing up to show it");
    this->press_(KEY_UP);
    return true;
  }

  if (lit == this->light_wanted_) {
    this->light_tries_ = 0;
    return false;
  }
  if (this->light_tries_ >= LIGHT_MAX_TRIES)
    return false;  // the left key does nothing here (e.g. frost-protection plan); retried after a change
  if (++this->light_tries_ == LIGHT_MAX_TRIES)
    ESP_LOGW(TAG, "Display light: last try to turn it %s", this->light_wanted_ ? "on" : "off");
  ESP_LOGD(TAG, "Turning the display light %s", this->light_wanted_ ? "on" : "off");
  this->press_(KEY_LEFT);
  return true;
}

void HaverlandClimate::set_display_light(bool on) {
  ESP_LOGI(TAG, "Display light: %s", on ? "on" : "off");
  this->light_wanted_ = on;
  this->light_tries_ = 0;
  this->hand_ms_ = 0;  // an explicit request: do not wait for the panel to be idle
  this->save_light_();
  this->publish_light_switches_();
}

void HaverlandClimate::set_temperature_peek(bool on) {
  ESP_LOGI(TAG, "Temperature peek: %s", on ? "on" : "off");
  this->peek_enabled_ = on;
  this->save_light_();
  this->publish_light_switches_();
}

void HaverlandClimate::save_light_() {
  PersistedLight lp{static_cast<uint8_t>(this->light_wanted_), static_cast<uint8_t>(this->peek_enabled_)};
  this->light_pref_.save(&lp);
}

void HaverlandClimate::publish_light_switches_() {
  if (this->light_switch_ != nullptr)
    this->light_switch_->publish_state(this->light_wanted_);
  if (this->peek_switch_ != nullptr)
    this->peek_switch_->publish_state(this->peek_enabled_);
}

void HaverlandSwitch::write_state(bool state) {
  if (this->kind_ == LIGHT)
    this->parent_->set_display_light(state);
  else
    this->parent_->set_temperature_peek(state);
}

}  // namespace esphome::haverland
