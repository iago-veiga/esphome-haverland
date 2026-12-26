#include "haverland.h"

#include <cmath>

#include <esp_system.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::haverland {

static const char *const TAG = "haverland";

static constexpr marsan::Ms NO_SCAN_MS = 300;        // no D1 edges = no mains
static constexpr uint32_t MIN_RISES = 2;             // segment lines seen going up: the board is running
static constexpr int QUEUE_FRAMES = 64;             // 0.8 s
static constexpr uint32_t NOISE_GAP_US = 5000;      // D1 edges closer than this are noise
static constexpr uint32_t NOISE_BURST = 20;         // noise edges in a row that mute D1
static constexpr uint32_t MUTE_MS = 100;            // how long D1 stays muted after a burst

static bool same_value(float a, float b) { return (std::isnan(a) && std::isnan(b)) || a == b; }
static inline marsan::Ms now_ms() { return esp_timer_get_time() / 1000; }

// ---------------------------------------------------------------------------------------------
// Interrupt-driven sampling. 2.5 ms slots: D1, D5, D4, D3, D2; two readings per slot, at +0.625
// and +1.875 ms (marsan.h explains why not mid-slot).
// ---------------------------------------------------------------------------------------------
static const uint32_t SAMPLE_OFFSET_US[10] = {625, 1875, 3125, 4375, 5625, 6875, 8125, 9375, 10625, 11875};

void HaverlandClimate::d1_isr_(void *arg) {
  auto *self = static_cast<HaverlandClimate *>(arg);
  uint64_t t0;
  gptimer_get_raw_count(self->timer_, &t0);
  const marsan::Ms now = now_ms();
  self->last_edge_ms_.store((uint32_t) now, std::memory_order_relaxed);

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
    if (gap >= NO_SCAN_MS * 1000)
      self->cut_.store(true, std::memory_order_relaxed);
  }
  self->last_edge_t_ = t0;

  // The previous frame counts if it was read completely and lasted as long as it should.
  BaseType_t woken = pdFALSE;
  if (self->sample_idx_ == 10 && self->frame_t0_ != 0) {
    uint64_t period = t0 - self->frame_t0_;
    if (period > marsan::FRAME_US - 500 && period < marsan::FRAME_US + 500) {
      self->cur_.at = now;
      if (xQueueSendFromISR(self->queue_, &self->cur_, &woken) != pdTRUE)
        self->overflow_.store(true, std::memory_order_relaxed);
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

// Whether the ESP starts because it was without power, and the board with it: then there may be
// something to restore. Any other reason (a crash, an update, a reset over USB) leaves the board
// running. A brownout counts as a power cut: it is what a dip in the mains looks like.
static bool started_by_power_on() {
  const esp_reset_reason_t reason = esp_reset_reason();
  return reason == ESP_RST_POWERON || reason == ESP_RST_BROWNOUT;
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
  for (auto &key : this->keys_) {
    out_mask |= 1ULL << key.gpio;
    gpio_set_level(key.gpio, 0);
  }
  gpio_config_t out{};
  out.pin_bit_mask = out_mask;
  out.mode = GPIO_MODE_OUTPUT;
  out.pull_up_en = GPIO_PULLUP_DISABLE;
  out.pull_down_en = GPIO_PULLDOWN_DISABLE;
  out.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&out);
  for (auto &key : this->keys_) {
    gpio_set_level(key.gpio, 0);
    esp_timer_create_args_t args{};
    args.callback = &HaverlandClimate::release_key_;
    args.arg = &key;
    args.name = "haverland_key";
    if (esp_timer_create(&args, &key.release_timer) != ESP_OK) {
      key.release_timer = nullptr;
      ESP_LOGW(TAG, "Could not create a key release timer: that key is released from the main loop");
    }
  }

  // Own version so it does not clash with the restore preference of the Climate class.
  this->pref_ = this->make_entity_preference<Persisted>(0x48415645);  // 'HAVE'
  this->light_pref_ = this->make_entity_preference<PersistedLight>(0x4841564C);  // 'HAVL'
  this->goal_pref_ = this->make_entity_preference<PersistedGoal>(0x48415647);  // 'HAVG'
  this->setpoint_pref_ = this->make_entity_preference<PersistedSetpoint>(0x48415653);  // 'HAVS'
  marsan::Saved saved;
  Persisted p;
  if (this->pref_.load(&p)) {
    saved.mode = static_cast<marsan::Mode>(p.mode);
    saved.setpoint = p.setpoint;
  }
  PersistedLight lp;
  if (this->light_pref_.load(&lp)) {
    saved.light = lp.light != 0;
    saved.peek = lp.peek != 0;
  }
  PersistedGoal g;
  if (this->goal_pref_.load(&g))
    saved.goal_tries = g.tries;
  PersistedSetpoint sp;
  if (this->setpoint_pref_.load(&sp))
    saved.setpoint_lost = sp.lost != 0;
  this->controller_.begin(saved, started_by_power_on());
  this->publish_light_switches_();

  this->mode = climate::CLIMATE_MODE_OFF;
  this->action = climate::CLIMATE_ACTION_OFF;
  this->target_temperature = saved.setpoint;
  this->queue_ = xQueueCreate(QUEUE_FRAMES, sizeof(RawFrame));
  if (this->queue_ == nullptr) {
    ESP_LOGE(TAG, "Could not create the frame queue");
    this->mark_failed();
    return;
  }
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
  const marsan::Saved &saved = this->controller_.saved();
  ESP_LOGCONFIG(TAG, "  Heater power: %.0f W, restore after power loss: %s", this->heater_power_,
                YESNO(this->controller_.restore_after_power_loss()));
  ESP_LOGCONFIG(TAG, "  Segments Y1-Y8: GPIO %u %u %u %u %u %u %u %u", this->pins_.y[0], this->pins_.y[1],
                this->pins_.y[2], this->pins_.y[3], this->pins_.y[4], this->pins_.y[5], this->pins_.y[6],
                this->pins_.y[7]);
  ESP_LOGCONFIG(TAG, "  D1: GPIO %u, LEDs PROG/manual/comfort/eco: GPIO %u/%u/%u/%u, relay: GPIO %u",
                this->pins_.d1, this->pins_.prog, this->pins_.manual, this->pins_.comfort, this->pins_.eco,
                this->pins_.relay);
  ESP_LOGCONFIG(TAG, "  Keys ok/up/prog/down/manual/left/power: GPIO %d/%d/%d/%d/%d/%d/%d", this->keys_[0].gpio,
                this->keys_[1].gpio, this->keys_[2].gpio, this->keys_[3].gpio, this->keys_[4].gpio, this->keys_[5].gpio,
                this->keys_[6].gpio);
  ESP_LOGCONFIG(TAG, "  Saved: mode %s, setpoint %.1f", marsan::mode_name(saved.mode), saved.setpoint);
  ESP_LOGCONFIG(TAG, "  Temperature timeout: %u s", (unsigned) (this->controller_.temperature_timeout() / 1000));
  if (this->room_sensor_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Room temperature sensor: '%s' (%s)", this->room_sensor_->get_name().c_str(),
                  this->room_always_ ? "always" : "when the panel cannot read it");
  if (this->light_switch_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Display light: %s (saved)", ONOFF(saved.light));
  if (this->peek_switch_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Temperature peek with the light off: %s, every %u s", ONOFF(saved.peek),
                  (unsigned) (this->controller_.temperature_peek_interval() / 1000));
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
  t.set_visual_min_temperature(marsan::MIN_SETPOINT);
  t.set_visual_max_temperature(marsan::MAX_SETPOINT);
  t.set_visual_target_temperature_step(0.5f);
  t.set_visual_current_temperature_step(0.5f);
  return t;
}

// ---------------------------------------------------------------------------------------------
// Reading the panel
// ---------------------------------------------------------------------------------------------
// Whether the display is being refreshed, that is, whether the board has mains.
bool HaverlandClimate::scanning_(marsan::Ms now) {
  if (this->d1_muted_.load(std::memory_order_relaxed))
    return this->scan_;  // not listening: nothing new to say
  const uint32_t edge = this->last_edge_ms_.load(std::memory_order_relaxed);
  if (edge != this->edge_raw_) {
    this->edge_raw_ = edge;
    this->edge_ms_ = now + (int32_t) (edge - (uint32_t) now);  // maybe later than `now`
  }
  this->scan_ = now - this->edge_ms_ < NO_SCAN_MS;
  return this->scan_;
}

void HaverlandClimate::loop() {
  const marsan::Ms now64 = now_ms();
  const uint32_t now = (uint32_t) now64;

  // Noise on D1 (see d1_isr_): re-enable the interrupt after a burst, and report it.
  if (this->d1_muted_.load(std::memory_order_relaxed)) {
    if (this->muted_ms_ == 0) {
      this->muted_ms_ = now;
    } else if (now - this->muted_ms_ >= MUTE_MS) {
      this->muted_ms_ = 0;
      this->burst_ = 0;
      this->last_edge_t_ = 0;  // the time muted is not a gap in the scan
      this->d1_muted_.store(false, std::memory_order_relaxed);
      this->last_edge_ms_.store(now, std::memory_order_relaxed);  // not a power cut
      gpio_intr_enable(static_cast<gpio_num_t>(this->pins_.d1));
    }
  }

  const bool scanning = this->scanning_(now64);
  // Whether the board is scanning although D1 does not come: the segment lines keep going up, while
  // without mains they can only fall. If loop() has been held up there is no telling: dead.
  const bool dead = this->rises_ < MIN_RISES;
  const uint32_t port = REG_READ(GPIO_IN_REG);
  uint32_t up = 0;
  for (const uint8_t gpio : this->pins_.y)
    up |= port & ~this->port_ & (1UL << gpio);
  this->port_ = port;
  if (now64 - this->edge_ms_ < 5 * marsan::FRAME_US / 1000)
    this->rises_ = 0;
  else if (up != 0)
    this->rises_++;

  // Without mains, or if it went and came back since the last time, what is in the queue does not
  // count.
  const bool cut = this->cut_.exchange(false, std::memory_order_relaxed);
  if (!scanning || cut) {
    xQueueReset(this->queue_);
    if (scanning)
      this->controller_.tick(now64, false, dead);
  }
  // All of them, before deciding anything: the last ones are what the panel shows now.
  RawFrame r;
  for (int n = 0; n < QUEUE_FRAMES && xQueueReceive(this->queue_, &r, 0) == pdTRUE; n++) {
    marsan::Frame f;
    if (!marsan::assemble(this->pins_, r.a, r.b, f)) {
      this->frames_bad_++;
      continue;
    }
    this->frames_ok_++;
    this->controller_.feed(f, r.at);
  }
  if (this->overflow_.exchange(false, std::memory_order_relaxed) || this->d1_muted_.load(std::memory_order_relaxed))
    this->controller_.missed_frames();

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
    ESP_LOGD(TAG, "Scan gap of %.1f ms (panel %s, display '%s')", gap / 1000.0f, this->controller_.panel_name(),
             this->controller_.display_text().c_str());
  }

  this->controller_.tick(now64, scanning, dead);

  // The display text is published at most once per second (Pr:Hd blinks as a whole).
  const std::string &text = this->controller_.display_text();
  if (this->display_sensor_ != nullptr && text != this->display_published_ &&
      now - this->display_published_ms_ >= 1000) {
    this->display_published_ = text;
    this->display_published_ms_ = now;
    this->display_sensor_->publish_state(text);
  }
}

// ---------------------------------------------------------------------------------------------
// Entities
// ---------------------------------------------------------------------------------------------
void HaverlandClimate::changed() {
  const marsan::Controller &c = this->controller_;
  if (this->temperature_sensor_ != nullptr) {
    // Nothing is published until the first reading.
    const float t = c.temperature();
    if (!same_value(this->temperature_sent_, t)) {
      this->temperature_sent_ = t;
      this->temperature_sensor_->publish_state(t);
    }
  }
  if (this->relay_sensor_ != nullptr)
    this->relay_sensor_->publish_state(c.relay());
  if (this->heat_demand_sensor_ != nullptr)
    this->heat_demand_sensor_->publish_state(c.demand());
  if (this->power_sensor_ != nullptr) {
    const float w = c.relay() ? this->heater_power_ : 0.0f;
    if (this->power_sent_ != w) {  // NAN before the first one
      this->power_sent_ = w;
      this->power_sensor_->publish_state(w);
    }
  }
  if (this->panel_state_sensor_ != nullptr) {
    const char *name = c.panel_name();
    if (!this->panel_state_sensor_->has_state() || this->panel_state_sensor_->state != name)
      this->panel_state_sensor_->publish_state(name);
  }
  this->publish_climate_();
}

float HaverlandClimate::current_temperature_() const {
  const float t = this->controller_.temperature();
  if (this->room_sensor_ != nullptr && (this->room_always_ || std::isnan(t)) && this->room_sensor_->has_state())
    return this->room_sensor_->state;
  return t;
}

void HaverlandClimate::publish_climate_() {
  const marsan::Controller &c = this->controller_;
  const auto mode = static_cast<climate::ClimateMode>(c.mode());
  const float target = c.target();

  climate::ClimateAction action;
  if (c.relay() || c.demand())
    action = climate::CLIMATE_ACTION_HEATING;
  else if (!c.is_on())
    action = climate::CLIMATE_ACTION_OFF;
  else
    action = climate::CLIMATE_ACTION_IDLE;

  const float current = this->current_temperature_();
  if (mode == this->mode && action == this->action && same_value(target, this->target_temperature) &&
      same_value(current, this->current_temperature))
    return;
  this->mode = mode;
  this->action = action;
  this->target_temperature = target;
  this->current_temperature = current;
  this->publish_state();
}

void HaverlandClimate::publish_light_switches_() {
  const marsan::Saved &saved = this->controller_.saved();
  if (this->light_switch_ != nullptr)
    this->light_switch_->publish_state(saved.light);
  if (this->peek_switch_ != nullptr)
    this->peek_switch_->publish_state(saved.peek);
}

void HaverlandClimate::control(const climate::ClimateCall &call) {
  marsan::Mode mode;
  float setpoint;
  const bool has_mode = call.get_mode().has_value();
  const bool has_setpoint = call.get_target_temperature().has_value();
  if (has_mode)
    mode = static_cast<marsan::Mode>(*call.get_mode());
  if (has_setpoint)
    setpoint = *call.get_target_temperature();
  this->controller_.set(has_mode ? &mode : nullptr, has_setpoint ? &setpoint : nullptr, now_ms());
}

void HaverlandClimate::set_display_light(bool on) { this->controller_.set_light(on, now_ms()); }

void HaverlandClimate::set_temperature_peek(bool on) { this->controller_.set_peek(on, now_ms()); }

void HaverlandSwitch::write_state(bool state) {
  if (this->kind_ == LIGHT)
    this->parent_->set_display_light(state);
  else
    this->parent_->set_temperature_peek(state);
}

void HaverlandClimate::press_key(const std::string &name, uint32_t ms) {
  for (int k = 0; k < marsan::KEY_COUNT; k++) {
    const auto key = static_cast<marsan::Key>(k);
    if (name == marsan::key_name(key))
      return this->controller_.press_key(key, ms);
  }
  ESP_LOGW(TAG, "Unknown key '%s' (ok, up, prog, down, manual, left, power)", name.c_str());
}

// ---------------------------------------------------------------------------------------------
// What the controller asks for (marsan::Host)
// ---------------------------------------------------------------------------------------------
marsan::Ms HaverlandClimate::key_down(marsan::Key key, uint32_t ms) {
  KeyOutput &out = this->keys_[key];
  out.release_ms.store((uint32_t) now_ms() + ms);
  gpio_set_level(out.gpio, 1);
  if (out.release_timer != nullptr)
    esp_timer_start_once(out.release_timer, ms * 1000ULL);
  return now_ms();
}

// From the timer task. If it comes so late that the key is down again, that press is not its own.
void HaverlandClimate::release_key_(void *arg) {
  auto *out = static_cast<KeyOutput *>(arg);
  if ((int32_t) ((uint32_t) now_ms() - out->release_ms.load()) >= 0)
    gpio_set_level(out->gpio, 0);
}

// The controller has seen that the time is up. The timer has normally released the key by now.
void HaverlandClimate::key_up(marsan::Key key) {
  KeyOutput &out = this->keys_[key];
  if (out.release_timer != nullptr)
    esp_timer_stop(out.release_timer);  // an error if it has already fired, which is fine
  gpio_set_level(out.gpio, 0);
}

void HaverlandClimate::save(const marsan::Saved &saved) {
  const Persisted p{static_cast<uint8_t>(saved.mode), saved.setpoint};
  const PersistedLight lp{static_cast<uint8_t>(saved.light), static_cast<uint8_t>(saved.peek)};
  const PersistedGoal g{saved.goal_tries};
  const PersistedSetpoint sp{static_cast<uint8_t>(saved.setpoint_lost)};
  this->pref_.save(&p);
  this->light_pref_.save(&lp);
  this->goal_pref_.save(&g);
  this->setpoint_pref_.save(&sp);
  this->publish_light_switches_();
}

bool HaverlandClimate::sync() { return global_preferences->sync(); }

void HaverlandClimate::log(marsan::LogLevel level, const char *msg) {
  switch (level) {
    case marsan::LogLevel::WARN:
      ESP_LOGW(TAG, "%s", msg);
      break;
    case marsan::LogLevel::INFO:
      ESP_LOGI(TAG, "%s", msg);
      break;
    case marsan::LogLevel::DEBUG:
      ESP_LOGD(TAG, "%s", msg);
      break;
  }
}

}  // namespace esphome::haverland
