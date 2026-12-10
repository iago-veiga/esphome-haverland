#pragma once

// Haverland RC-E radiator (original MARSAN-05 board) as an ESPHome climate entity.
//
// Reading is interrupt driven. The rising edge of D1 (frame start) starts the count and a
// hardware timer alarm reads the GPIO port at the ten sample points of the frame (marsan.h).
// Complete frames go through a queue; loop() decodes, filters and publishes them. There are no
// busy loops: both cores stay free for Wi-Fi and ESPHome.
// Writing: the ESP "presses" the keys through optocouplers. To change mode or setpoint a goal
// is set and loop() takes one step at a time (one key press), checking the result on the
// display before the next one. It never presses blindly, and the panel keeps working by hand.

#include <atomic>
#include <string>

#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"

#include "marsan.h"

namespace esphome::haverland {

// What the panel shows, worked out from the display and the LEDs.
enum class Panel : uint8_t {
  UNKNOWN,
  NO_POWER,     // no scan: the board has no mains
  STANDBY,      // off (only the dot)
  FIRST_START,  // "Pr:Hd" after power-up; OK turns it on
  DISPLAY_OFF,  // on, with the display light off (left key)
  MANUAL,       // hand LED
  PROGRAM,      // sun (comfort) or moon (eco) LED
  MENU,         // programming menu (PROG LED)
};

// Same order as KEYS in climate.py.
enum Key : uint8_t { KEY_OK, KEY_UP, KEY_PROG, KEY_DOWN, KEY_MANUAL, KEY_LEFT, KEY_POWER, KEY_COUNT };

struct RawFrame {
  uint32_t a[5];
  uint32_t b[5];
};

struct Persisted {
  uint8_t mode;  // climate::ClimateMode
  float setpoint;
} __attribute__((packed));

// Display light and temperature peek, saved apart so the mode/setpoint preference keeps its
// size (and its saved value) from earlier versions.
struct PersistedLight {
  uint8_t light;  // the display light should be on
  uint8_t peek;   // peek at the temperature while the light is off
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

class HaverlandClimate : public climate::Climate, public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  void set_heater_power(float watts) { this->heater_power_ = watts; }
  void set_restore_after_power_loss(bool restore) { this->restore_after_power_loss_ = restore; }
  void set_segment_pin(int i, uint8_t gpio) { this->pins_.y[i] = gpio; }
  void set_input_pins(uint8_t d1, uint8_t prog, uint8_t manual, uint8_t comfort, uint8_t eco, uint8_t relay) {
    this->pins_.d1 = d1;
    this->pins_.prog = prog;
    this->pins_.manual = manual;
    this->pins_.comfort = comfort;
    this->pins_.eco = eco;
    this->pins_.relay = relay;
  }
  void set_key_pin(int i, uint8_t gpio) { this->key_gpio_[i] = static_cast<gpio_num_t>(gpio); }
  void set_temperature_sensor(sensor::Sensor *s) { this->temperature_sensor_ = s; }
  void set_power_sensor(sensor::Sensor *s) { this->power_sensor_ = s; }
  void set_relay_sensor(binary_sensor::BinarySensor *s) { this->relay_sensor_ = s; }
  void set_heat_demand_sensor(binary_sensor::BinarySensor *s) { this->heat_demand_sensor_ = s; }
  void set_display_sensor(text_sensor::TextSensor *s) { this->display_sensor_ = s; }
  void set_panel_state_sensor(text_sensor::TextSensor *s) { this->panel_state_sensor_ = s; }
  void set_temperature_timeout(uint32_t ms) { this->temperature_timeout_ms_ = ms; }
  void set_room_temperature_sensor(sensor::Sensor *s, bool always) {
    this->room_sensor_ = s;
    this->room_always_ = always;
  }
  void set_display_light_switch(HaverlandSwitch *s) { this->light_switch_ = s; }
  void set_temperature_peek_switch(HaverlandSwitch *s) { this->peek_switch_ = s; }
  void set_temperature_peek_interval(uint32_t ms) { this->peek_interval_ms_ = ms; }

  // Display light (left key) and temperature peek, from the switches.
  void set_display_light(bool on);
  void set_temperature_peek(bool on);

  // Diagnostics (haverland.press_key / haverland.set_trace actions).
  // Keys: ok, up, prog, down, manual, left, power.
  void press_key(const std::string &name, uint32_t ms);
  void set_trace(bool on) { this->trace_ = on; }

 protected:
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;

  static void d1_isr_(void *arg);
  static bool alarm_isr_(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *arg);

  void on_stable_frame_();
  Panel classify_(const marsan::Frame &f) const;
  climate::ClimateMode observed_mode_() const;
  void publish_all_();
  void publish_climate_();
  float current_temperature_() const;
  void step_goal_();
  void finish_goal_(const char *why);
  void press_(Key key, uint32_t ms = 150);
  void save_persisted_(climate::ClimateMode mode, float setpoint);
  void save_light_();
  void publish_light_switches_();
  bool step_light_();
  bool esp_acting_(uint32_t now) const;
  const char *panel_name_() const;

  // Configuration
  float heater_power_{1000};
  bool restore_after_power_loss_{true};
  marsan::PinMap pins_;
  gpio_num_t key_gpio_[KEY_COUNT] = {GPIO_NUM_1,  GPIO_NUM_2,  GPIO_NUM_42, GPIO_NUM_41,
                                     GPIO_NUM_40, GPIO_NUM_39, GPIO_NUM_21};
  sensor::Sensor *temperature_sensor_{nullptr};
  sensor::Sensor *power_sensor_{nullptr};
  binary_sensor::BinarySensor *relay_sensor_{nullptr};
  binary_sensor::BinarySensor *heat_demand_sensor_{nullptr};
  text_sensor::TextSensor *display_sensor_{nullptr};
  text_sensor::TextSensor *panel_state_sensor_{nullptr};
  // The panel only shows the room temperature while the radiator is on. After this long
  // without a reading the value is dropped (unknown) instead of going stale. 0 = never.
  uint32_t temperature_timeout_ms_{600000};
  // Optional room sensor (e.g. imported from Home Assistant) for the climate entity: used when
  // the panel reading is unknown, or always.
  sensor::Sensor *room_sensor_{nullptr};
  bool room_always_{false};
  HaverlandSwitch *light_switch_{nullptr};
  HaverlandSwitch *peek_switch_{nullptr};
  // With the light off, turn it on this often for a moment to read the temperature. 0 = never.
  uint32_t peek_interval_ms_{0};

  // Reading
  QueueHandle_t queue_{nullptr};
  std::atomic<uint32_t> last_edge_ms_{0};
  std::atomic<uint32_t> bad_period_{0};
  std::atomic<uint32_t> max_gap_us_{0};  // longest gap between D1 edges since last logged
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
  marsan::Tracker tracker_;
  marsan::Frame frame_;
  uint32_t frames_ok_{0};
  uint32_t frames_bad_{0};
  bool trace_{false};

  // Observed state
  Panel panel_{Panel::UNKNOWN};
  climate::ClimateMode last_on_mode_{climate::CLIMATE_MODE_HEAT};
  float temperature_{NAN};
  uint32_t temperature_ms_{0};  // when the panel last showed the temperature
  bool shows_temperature_{false};  // the stable frame shows the temperature
  float setpoint_{NAN};         // manual-mode setpoint, the last one seen on the display
  bool setpoint_shown_{false};  // the display is showing the setpoint right now
  bool relay_{false};
  bool demand_{false};
  bool demand_dot_{false};  // heat-demand dot in the last stable frame (demand_ holds it through a blink)
  uint32_t demand_ms_{0};   // last time the dot was seen on
  bool no_power_{true};
  uint32_t power_back_ms_{0};
  bool pending_restore_{false};
  // After a goal is given up, what the panel shows is not what the user wants: do not save it
  // until someone changes the panel (it leaves held_panel_) or a new goal arrives.
  bool hold_persist_{false};
  Panel held_panel_{Panel::UNKNOWN};
  std::string display_text_;
  std::string display_published_;
  uint32_t display_published_ms_{0};

  // Pending goal (from Home Assistant or after a power cut)
  bool goal_active_{false};
  climate::ClimateMode goal_mode_{climate::CLIMATE_MODE_OFF};
  float goal_setpoint_{NAN};
  uint32_t goal_started_ms_{0};
  uint16_t goal_presses_{0};
  uint32_t next_action_ms_{0};
  bool key_down_{false};
  Key key_{KEY_OK};
  uint32_t release_ms_{0};

  ESPPreferenceObject pref_;
  Persisted persisted_{static_cast<uint8_t>(climate::CLIMATE_MODE_OFF), NAN};

  // Display light. The wanted state follows the switch and the hand: if someone turns the
  // light on or off on the panel, that becomes the wanted state. After its own presses (a
  // goal, a peek) the ESP puts the light back as wanted.
  bool light_wanted_{true};
  bool peek_enabled_{false};
  bool auto_press_{false};         // the key being pressed was pressed by the ESP itself
  uint32_t auto_release_ms_{0};    // when the ESP last released a key of its own
  uint32_t hand_ms_{0};            // when someone last used the panel by hand
  uint8_t light_tries_{0};         // presses without the light changing; gives up at 3
  uint8_t setpoint_tries_{0};      // presses of up to read an unknown setpoint; gives up at 3
  bool peek_active_{false};        // light turned on to read the temperature
  uint32_t peek_started_ms_{0};
  uint32_t peek_last_ms_{0};       // when the last peek started (or would have)
  ESPPreferenceObject light_pref_;
};

}  // namespace esphome::haverland
