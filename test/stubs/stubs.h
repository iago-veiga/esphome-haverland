// The part of ESP-IDF and ESPHome that haverland.cpp uses, on a PC: a clock moved by the test, a
// GPIO port read from the simulated panel, timers and a flash that can fail. The other headers
// here only include this one. Whether the component fits the real ones is checked by compiling the
// example (CI).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <vector>

// ---- What the test moves (test_component.cpp) ----
enum esp_reset_reason_t {
  ESP_RST_UNKNOWN, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT,
  ESP_RST_WDT, ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT, ESP_RST_SDIO, ESP_RST_USB,
};
struct SimTimer {
  void (*callback)(void *);
  void *arg;
  int64_t at;        // 0 = stopped
  int64_t fires_at;  // the time is up and the callback is on its way: a stop is too late (0 = no)
};
struct Sim {
  int64_t us = 1000000;  // since the ESP started
  esp_reset_reason_t reset_reason = ESP_RST_POWERON;
  std::function<uint32_t()> port;           // GPIO_IN_REG
  std::function<void(int, bool)> set_gpio;  // the optocouplers
  void (*d1)(void *) = nullptr;             // interrupt of D1
  void *d1_arg = nullptr;
  bool d1_enabled = false;
  std::function<void()> alarm;  // hardware timer
  int64_t alarm_at = 0;         // 0 = none
  std::deque<SimTimer> timers;  // esp_timer
  std::map<uint32_t, std::string> nvs, pending;
  bool nvs_fails = false;
  std::function<void(char, const char *)> log;
};
extern Sim sim;
void sim_log(char level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

// ---- ESP-IDF ----
using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_ERR_INVALID_STATE = 0x103;
inline esp_reset_reason_t esp_reset_reason() { return sim.reset_reason; }

#define GPIO_IN_REG 0
#define REG_READ(reg) sim.port()
enum gpio_num_t : int {
  GPIO_NUM_1 = 1, GPIO_NUM_2 = 2, GPIO_NUM_21 = 21, GPIO_NUM_39 = 39, GPIO_NUM_40 = 40, GPIO_NUM_41 = 41,
  GPIO_NUM_42 = 42,
};
enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT, GPIO_PULLUP_DISABLE, GPIO_PULLDOWN_DISABLE, GPIO_INTR_DISABLE, GPIO_INTR_POSEDGE };
struct gpio_config_t {
  uint64_t pin_bit_mask;
  int mode, pull_up_en, pull_down_en, intr_type;
};
inline esp_err_t gpio_config(const gpio_config_t *) { return ESP_OK; }
inline esp_err_t gpio_set_level(gpio_num_t gpio, uint32_t level) { return sim.set_gpio(gpio, level != 0), ESP_OK; }
inline esp_err_t gpio_install_isr_service(int) { return ESP_OK; }
inline esp_err_t gpio_set_intr_type(gpio_num_t, int) { return ESP_OK; }
inline esp_err_t gpio_isr_handler_add(gpio_num_t, void (*isr)(void *), void *arg) {
  sim.d1 = isr, sim.d1_arg = arg;
  return ESP_OK;
}
inline esp_err_t gpio_intr_enable(gpio_num_t) { return sim.d1_enabled = true, ESP_OK; }
inline esp_err_t gpio_intr_disable(gpio_num_t) { return sim.d1_enabled = false, ESP_OK; }

using gptimer_handle_t = struct gptimer_t *;
struct gptimer_alarm_event_data_t {};
struct gptimer_alarm_config_t {
  uint64_t alarm_count;
};
struct gptimer_config_t {
  int clk_src, direction;
  uint32_t resolution_hz;
};
struct gptimer_event_callbacks_t {
  bool (*on_alarm)(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *);
};
enum { GPTIMER_CLK_SRC_DEFAULT, GPTIMER_COUNT_UP };
inline esp_err_t gptimer_new_timer(const gptimer_config_t *, gptimer_handle_t *) { return ESP_OK; }
inline esp_err_t gptimer_register_event_callbacks(gptimer_handle_t, const gptimer_event_callbacks_t *cbs, void *arg) {
  sim.alarm = [on_alarm = cbs->on_alarm, arg] { on_alarm(nullptr, nullptr, arg); };
  return ESP_OK;
}
inline esp_err_t gptimer_enable(gptimer_handle_t) { return ESP_OK; }
inline esp_err_t gptimer_start(gptimer_handle_t) { return ESP_OK; }
inline esp_err_t gptimer_get_raw_count(gptimer_handle_t, uint64_t *count) { return *count = sim.us, ESP_OK; }
inline esp_err_t gptimer_set_alarm_action(gptimer_handle_t, const gptimer_alarm_config_t *alarm) {
  sim.alarm_at = alarm != nullptr ? alarm->alarm_count : 0;
  return ESP_OK;
}

using esp_timer_handle_t = SimTimer *;
struct esp_timer_create_args_t {
  void (*callback)(void *);
  void *arg;
  const char *name;
};
inline int64_t esp_timer_get_time() { return sim.us; }
inline esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out) {
  sim.timers.push_back({args->callback, args->arg, 0, 0});
  *out = &sim.timers.back();  // a deque does not move them
  return ESP_OK;
}
inline esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us) { return t->at = sim.us + us, ESP_OK; }
inline esp_err_t esp_timer_stop(esp_timer_handle_t t) {
  const bool running = t->at != 0;
  t->at = 0;
  return running ? ESP_OK : ESP_ERR_INVALID_STATE;
}

using BaseType_t = int;
constexpr BaseType_t pdFALSE = 0, pdTRUE = 1;
#define portYIELD_FROM_ISR()
struct SimQueue {
  size_t length, size;
  std::deque<std::string> items;
};
using QueueHandle_t = SimQueue *;
inline QueueHandle_t xQueueCreate(size_t length, size_t size) { return new SimQueue{length, size, {}}; }
inline BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *item, BaseType_t *) {
  if (q->items.size() >= q->length)
    return pdFALSE;
  q->items.emplace_back(static_cast<const char *>(item), q->size);
  return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t q, void *item, int) {
  if (q->items.empty())
    return pdFALSE;
  std::memcpy(item, q->items.front().data(), q->size);
  q->items.pop_front();
  return pdTRUE;
}
inline BaseType_t xQueueReset(QueueHandle_t q) { return q->items.clear(), pdTRUE; }

// ---- ESPHome ----
#define ESP_LOGE(tag, ...) sim_log('E', __VA_ARGS__)
#define ESP_LOGW(tag, ...) sim_log('W', __VA_ARGS__)
#define ESP_LOGI(tag, ...) sim_log('I', __VA_ARGS__)
#define ESP_LOGD(tag, ...) sim_log('D', __VA_ARGS__)
#define ESP_LOGCONFIG(tag, ...) sim_log('C', __VA_ARGS__)
#define YESNO(b) ((b) ? "YES" : "NO")
#define ONOFF(b) ((b) ? "ON" : "OFF")
#define LOG_CLIMATE(prefix, type, obj)
#define LOG_SENSOR(prefix, type, obj)
#define LOG_BINARY_SENSOR(prefix, type, obj)
#define LOG_TEXT_SENSOR(prefix, type, obj)

namespace esphome {

namespace setup_priority {
constexpr float HARDWARE = 800;
}

class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0; }
  void mark_failed() {}
};

// save() leaves it waiting; sync() writes it, and forgets what was waiting also if it fails.
struct ESPPreferenceObject {
  uint32_t key;
  template<class T> bool save(const T *v) {
    sim.pending[this->key] = std::string(reinterpret_cast<const char *>(v), sizeof(T));
    return true;
  }
  template<class T> bool load(T *v) {
    const auto it = sim.nvs.find(this->key);
    if (it == sim.nvs.end() || it->second.size() != sizeof(T))
      return false;
    std::memcpy(v, it->second.data(), sizeof(T));
    return true;
  }
};
struct ESPPreferences {
  bool sync() {
    if (!sim.nvs_fails)
      for (const auto &p : sim.pending)
        sim.nvs[p.first] = p.second;
    sim.pending.clear();
    return !sim.nvs_fails;
  }
};
inline ESPPreferences sim_preferences, *global_preferences = &sim_preferences;

namespace sensor {
struct Sensor {
  float state{NAN}, offset{0};  // offset: a filter
  std::vector<float> published;
  std::vector<std::function<void(float)>> callbacks;
  bool has_state() const { return !this->published.empty(); }
  std::string get_name() const { return "sensor"; }
  void add_on_state_callback(std::function<void(float)> cb) { this->callbacks.push_back(std::move(cb)); }
  void publish_state(float v) {
    this->published.push_back(v);
    this->state = v + this->offset;
    for (const auto &cb : this->callbacks)
      cb(this->state);
  }
};
}  // namespace sensor

namespace binary_sensor {
struct BinarySensor {
  bool state{false};
  void publish_state(bool v) { this->state = v; }
};
}  // namespace binary_sensor

namespace text_sensor {
struct TextSensor {
  std::string state;
  bool has_state() const { return !this->state.empty(); }
  void publish_state(const std::string &v) { this->state = v; }
};
}  // namespace text_sensor

namespace switch_ {
struct Switch {
  virtual ~Switch() = default;
  bool state{false};
  void publish_state(bool v) { this->state = v; }
  void turn(bool v) { this->write_state(v); }

 protected:
  virtual void write_state(bool state) = 0;
};
}  // namespace switch_

namespace climate {
enum ClimateMode : uint8_t { CLIMATE_MODE_OFF = 0, CLIMATE_MODE_HEAT = 3, CLIMATE_MODE_AUTO = 6 };
enum ClimateAction : uint8_t { CLIMATE_ACTION_OFF = 0, CLIMATE_ACTION_HEATING = 3, CLIMATE_ACTION_IDLE = 4 };
enum { CLIMATE_SUPPORTS_CURRENT_TEMPERATURE = 1, CLIMATE_SUPPORTS_ACTION = 2 };
struct ClimateTraits {
  void add_feature_flags(uint32_t) {}
  void set_supported_modes(std::initializer_list<ClimateMode>) {}
  void set_visual_min_temperature(float) {}
  void set_visual_max_temperature(float) {}
  void set_visual_target_temperature_step(float) {}
  void set_visual_current_temperature_step(float) {}
};
struct ClimateCall {
  std::optional<ClimateMode> mode;
  std::optional<float> target;
  const std::optional<ClimateMode> &get_mode() const { return this->mode; }
  const std::optional<float> &get_target_temperature() const { return this->target; }
};
class Climate {
 public:
  virtual ~Climate() = default;
  void call(const ClimateCall &call) { this->control(call); }
  void publish_state() {}
  ClimateMode mode{CLIMATE_MODE_OFF};
  ClimateAction action{CLIMATE_ACTION_OFF};
  float target_temperature{NAN}, current_temperature{NAN};

 protected:
  virtual ClimateTraits traits() = 0;
  virtual void control(const ClimateCall &call) = 0;
  template<class T> ESPPreferenceObject make_entity_preference(uint32_t version) { return {version}; }
};
}  // namespace climate

}  // namespace esphome
