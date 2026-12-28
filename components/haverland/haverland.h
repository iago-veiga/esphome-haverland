#pragma once

// Haverland RC-E radiator (original MARSAN-05 board) as an ESPHome climate entity.
//
// This file only connects things: the panel (interrupts, GPIO), the flash and the entities. What
// the panel state means and which key to press next is decided in controller.h.
//
// Reading is interrupt driven. The rising edge of D1 (frame start) starts the count and a
// hardware timer alarm reads the GPIO port at the ten sample points of the frame (marsan.h).
// Complete frames go through a queue; loop() decodes, filters and publishes them. There are no
// busy loops: both cores stay free for Wi-Fi and ESPHome.
// Writing: the ESP "presses" the keys through optocouplers, one at a time.

#include <atomic>
#include <cmath>
#include <string>

#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"

#include "controller.h"
#include "marsan.h"

namespace esphome::haverland {

struct RawFrame {
  uint32_t a[5];
  uint32_t b[5];
  marsan::Ms at;  // when it was read: loop() may get to it much later
};

struct Persisted {
  uint8_t mode;  // climate::ClimateMode
  float setpoint;
} __attribute__((packed));

struct PersistedLight {
  uint8_t light;  // the display light should be on
  uint8_t peek;   // peek at the temperature while the light is off
} __attribute__((packed));

struct PersistedGoal {
  uint8_t tries;  // marsan::Saved::goal_tries; what was asked for is in Persisted
} __attribute__((packed));

struct PersistedSetpoint {
  uint8_t lost;  // marsan::Saved::setpoint_lost
} __attribute__((packed));

class HaverlandClimate;

// Switches that belong to the climate entity: the display light and the temperature peek.
class HaverlandSwitch : public switch_::Switch {
 public:
  enum Kind : uint8_t { LIGHT, PEEK };
  void set_parent(HaverlandClimate *parent, Kind kind) {
    this->parent_ = parent;
    this->kind_ = kind;
  }

 protected:
  void write_state(bool state) override;
  HaverlandClimate *parent_{nullptr};
  Kind kind_{LIGHT};
};

class HaverlandClimate : public climate::Climate, public Component, public marsan::Host {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  void set_heater_power(float watts) { this->heater_power_ = watts; }
  void set_restore_after_power_loss(bool restore) { this->controller_.set_restore_after_power_loss(restore); }
  void set_segment_pin(int i, uint8_t gpio) { this->pins_.y[i] = gpio; }
  void set_input_pins(uint8_t d1, uint8_t prog, uint8_t manual, uint8_t comfort, uint8_t eco, uint8_t relay) {
    this->pins_.d1 = d1;
    this->pins_.prog = prog;
    this->pins_.manual = manual;
    this->pins_.comfort = comfort;
    this->pins_.eco = eco;
    this->pins_.relay = relay;
  }
  void set_key_pin(int i, uint8_t gpio) { this->keys_[i].gpio = static_cast<gpio_num_t>(gpio); }
  void set_temperature_sensor(sensor::Sensor *s) { this->temperature_sensor_ = s; }
  void set_power_sensor(sensor::Sensor *s) { this->power_sensor_ = s; }
  void set_relay_sensor(binary_sensor::BinarySensor *s) { this->relay_sensor_ = s; }
  void set_heat_demand_sensor(binary_sensor::BinarySensor *s) { this->heat_demand_sensor_ = s; }
  void set_display_sensor(text_sensor::TextSensor *s) { this->display_sensor_ = s; }
  void set_panel_state_sensor(text_sensor::TextSensor *s) { this->panel_state_sensor_ = s; }
  void set_temperature_timeout(uint32_t ms) { this->controller_.set_temperature_timeout(ms); }
  void set_room_temperature_sensor(sensor::Sensor *s, bool always) {
    this->room_sensor_ = s;
    this->room_always_ = always;
  }
  void set_display_light_switch(HaverlandSwitch *s) { this->light_switch_ = s; }
  void set_temperature_peek_switch(HaverlandSwitch *s) { this->peek_switch_ = s; }
  void set_temperature_peek_interval(uint32_t ms) { this->controller_.set_temperature_peek_interval(ms); }

  // Display light (left key) and temperature peek, from the switches.
  void set_display_light(bool on);
  void set_temperature_peek(bool on);

  // Diagnostics (haverland.press_key / haverland.set_trace actions).
  // Keys: ok, up, prog, down, manual, left, power.
  void press_key(const std::string &name, uint32_t ms);
  void set_trace(bool on) { this->controller_.set_trace(on); }

  // marsan::Host: what the controller asks for.
  marsan::Ms key_down(marsan::Key key, uint32_t ms) override;
  void key_up(marsan::Key key) override;
  void save(const marsan::Saved &saved) override;
  bool sync() override;
  void changed() override;
  void log(marsan::LogLevel level, const char *msg) override;

 protected:
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;

  static void d1_isr_(void *arg);
  static bool alarm_isr_(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *arg);

  static void release_key_(void *arg);

  bool scanning_(marsan::Ms now);
  void publish_climate_();
  float current_temperature_() const;
  void publish_light_switches_();

  // Configuration
  float heater_power_{1000};
  marsan::PinMap pins_;
  // Each key has its one-shot timer, which releases it: if loop() is held up with a key down, the
  // board would repeat it, or take it for a long press. One timer per key, so that a late one does
  // not release the next key.
  struct KeyOutput {
    gpio_num_t gpio;
    esp_timer_handle_t release_timer{nullptr};
    std::atomic<uint32_t> release_ms{0};  // when the current press ends
  };
  KeyOutput keys_[marsan::KEY_COUNT] = {{GPIO_NUM_1},  {GPIO_NUM_2},  {GPIO_NUM_42}, {GPIO_NUM_41},
                                        {GPIO_NUM_40}, {GPIO_NUM_39}, {GPIO_NUM_21}};
  sensor::Sensor *temperature_sensor_{nullptr};
  sensor::Sensor *power_sensor_{nullptr};
  binary_sensor::BinarySensor *relay_sensor_{nullptr};
  binary_sensor::BinarySensor *heat_demand_sensor_{nullptr};
  text_sensor::TextSensor *display_sensor_{nullptr};
  text_sensor::TextSensor *panel_state_sensor_{nullptr};
  // Optional room sensor (e.g. imported from Home Assistant) for the climate entity: used when
  // the panel reading is unknown, or always.
  sensor::Sensor *room_sensor_{nullptr};
  bool room_always_{false};
  HaverlandSwitch *light_switch_{nullptr};
  HaverlandSwitch *peek_switch_{nullptr};

  // Reading
  QueueHandle_t queue_{nullptr};
  std::atomic<uint32_t> last_edge_ms_{0};  // written by the interrupt; loop() keeps it in 64 bits
  uint32_t edge_raw_{0};
  marsan::Ms edge_ms_{-1000000};  // long before the start: no edge yet
  bool scan_{false};
  std::atomic<uint32_t> bad_period_{0};
  std::atomic<uint32_t> max_gap_us_{0};  // longest gap between D1 edges since last logged
  std::atomic<bool> cut_{false};         // a gap as long as a power cut, maybe with loop() held up
  std::atomic<bool> overflow_{false};    // frames lost because the queue was full
  uint32_t port_{0};                     // the lines, as loop() last saw them
  uint32_t rises_{0};                    // times it has seen a segment line go up since D1 is missing
  // Noise on D1: edges closer than a frame can be. A burst disables the interrupt for a while
  // instead of starving the CPU (interrupt watchdog).
  std::atomic<uint32_t> noise_edges_{0};
  std::atomic<bool> d1_muted_{false};
  volatile uint32_t burst_{0};
  uint32_t muted_ms_{0};
  uint32_t noise_logged_ms_{0};
  uint32_t noise_total_{0};
  gptimer_handle_t timer_{nullptr};
  // Interrupt state (both ISRs run on the same core and do not preempt each other).
  volatile uint64_t frame_t0_{0};
  volatile uint64_t last_edge_t_{0};
  volatile int sample_idx_{10};  // 10 = frame complete or not started
  RawFrame cur_{};
  uint32_t frames_ok_{0};
  uint32_t frames_bad_{0};

  // Deciding
  marsan::Controller controller_{this};
  // As they were sent: the state of the sensor may be another one, if it has filters.
  float temperature_sent_{NAN};
  float power_sent_{NAN};
  std::string display_published_;
  uint32_t display_published_ms_{0};

  // Saved in several preferences, so the older ones keep their size (and their saved value) when
  // something is added.
  ESPPreferenceObject pref_;
  ESPPreferenceObject light_pref_;
  ESPPreferenceObject goal_pref_;
  ESPPreferenceObject setpoint_pref_;
};

}  // namespace esphome::haverland
