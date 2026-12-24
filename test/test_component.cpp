// The ESPHome component (haverland.cpp) on a PC, against the simulated panel: `make test`.
//
// What to do is tested in test_controller.cpp. This is about how it gets there: the interrupts
// that read the panel, the loop held up, the timers that release the keys, the flash and the
// sensors. ESP-IDF and ESPHome are replaced by stubs/.
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <memory>

#include "board.h"
#include "haverland.h"

using namespace esphome;
using haverland::HaverlandClimate;
using haverland::HaverlandSwitch;

Sim sim;
static bool verbose = false;
static int failures = 0;
#define CHECK(cond)                                                 \
  do {                                                              \
    if (!(cond)) {                                                  \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
      failures++;                                                   \
    }                                                               \
  } while (0)

void sim_log(char level, const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof buf, fmt, args);
  va_end(args);
  if (verbose)
    std::printf("    %10.2f  [%c] %s\n", sim.us / 1e6, level, buf);
  if (sim.log)
    sim.log(level, buf);
}

struct Esp {
  Board board;
  std::unique_ptr<HaverlandClimate> c;
  sensor::Sensor temperature, power;
  binary_sensor::BinarySensor relay;
  text_sensor::TextSensor display, panel;
  HaverlandSwitch light, peek;
  bool blocked = false;        // loop() is not called
  int64_t timers_late_us = 0;  // from when a timer is up to its callback
  std::string warnings;

  explicit Esp(esp_reset_reason_t reason = ESP_RST_POWERON) {
    sim = Sim();
    start(reason);
  }
  void start(esp_reset_reason_t reason) {
    const auto nvs = sim.nvs;  // the only thing that survives
    sim = Sim();
    sim.nvs = nvs;
    sim.reset_reason = reason;
    sim.log = [this](char level, const char *msg) {
      if (level == 'W')
        warnings += std::string(msg) + "\n";
    };
    sim.port = [this] { return port(); };
    sim.set_gpio = [this](int gpio, bool level) {
      static const int GPIOS[KEY_COUNT] = {1, 2, 42, 41, 40, 39, 21};
      for (int k = 0; k < KEY_COUNT; k++)
        if (GPIOS[k] == gpio)
          board.esp[k] = level;
    };
    c = std::make_unique<HaverlandClimate>();
    light.set_parent(c.get(), HaverlandSwitch::LIGHT);
    peek.set_parent(c.get(), HaverlandSwitch::PEEK);
    c->set_display_light_switch(&light);
    c->set_temperature_peek_switch(&peek);
    c->set_temperature_peek_interval(600000);
    c->set_temperature_timeout(900000);
    c->set_temperature_sensor(&temperature);
    c->set_power_sensor(&power);
    c->set_relay_sensor(&relay);
    c->set_display_sensor(&display);
    c->set_panel_state_sensor(&panel);
    c->set_heater_power(1130);
    c->setup();
  }

  int slot = 0;
  uint32_t port() const {
    const PinMap pins;
    const Frame f = board.frame();
    const uint8_t bus[5] = {f.dig[0], f.d5, f.dig[3], f.dig[2], f.dig[1]};
    uint32_t v = 0;
    for (int i = 0; i < 8; i++)
      if (bus[slot] >> i & 1)
        v |= 1u << pins.y[i];
    if (slot == SLOT_D1)
      v |= 1u << pins.d1;
    const uint8_t leds[4] = {pins.prog, pins.manual, pins.comfort, pins.eco};
    for (int i = 0; i < 4; i++)
      if (!(f.status >> i & 1))  // active low
        v |= 1u << leds[i];
    if (f.relay)
      v |= 1u << pins.relay;
    return v;
  }
  void edge() {
    if (sim.d1_enabled)
      sim.d1(sim.d1_arg);
  }
  // One frame of the panel, and one pass of the main loop.
  void frame() {
    const int64_t t0 = sim.us;
    board.step(sim.us);
    if (board.mains)
      edge();
    for (int i = 0; i < 10; i++) {
      sim.us = t0 + SAMPLE_A_US + i * (SAMPLE_B_US - SAMPLE_A_US);
      slot = i / 2;
      if (sim.alarm_at != 0 && sim.alarm_at <= sim.us) {
        sim.alarm_at = 0;
        sim.alarm();
      }
    }
    sim.us = t0 + FRAME_US;
    for (SimTimer &t : sim.timers) {
      if (t.at != 0 && sim.us >= t.at)
        t.at = 0, t.fires_at = sim.us + timers_late_us;
      if (t.fires_at != 0 && sim.us >= t.fires_at) {
        t.fires_at = 0;
        t.callback(t.arg);
      }
    }
    if (!blocked)
      c->loop();
  }
  void run(double seconds) {
    for (const int64_t end = sim.us + (int64_t) (seconds * 1e6); sim.us < end;)
      frame();
  }
  bool run_until(double seconds, const std::function<bool()> &done) {
    for (const int64_t end = sim.us + (int64_t) (seconds * 1e6); sim.us < end && !done();)
      frame();
    return done();
  }
  void hand(Key k) {
    board.hand[k] = true;
    run(0.15);
    board.hand[k] = false;
    run(0.05);
  }
  void set(climate::ClimateMode mode) { c->call({mode, {}}); }
  void set(float target) { c->call({{}, target}); }
};

struct Test {
  const char *name;
  void (*run)();
};
static std::vector<Test> &tests() {
  static std::vector<Test> t;
  return t;
}
#define TEST(fn, name)                                                  \
  static void fn();                                                     \
  static const bool fn##_added = (tests().push_back({name, fn}), true); \
  static void fn()

TEST(whole, "From Home Assistant to the panel and back") {
  Esp e;
  e.run(20);
  CHECK(e.panel.state == "off" && e.c->mode == climate::CLIMATE_MODE_OFF && e.temperature.published.empty());
  e.set(21.0f);
  CHECK(e.c->mode == climate::CLIMATE_MODE_HEAT && e.c->target_temperature == 21.0f);
  e.run(20);
  CHECK(e.board.on && e.board.setpoint == 21.0f && e.panel.state == "manual" && e.display.state == "18.0°.");
  CHECK(e.c->action == climate::CLIMATE_ACTION_HEATING && e.relay.state && e.power.state == 1130);
  CHECK(e.temperature.state == 18.0f && e.c->current_temperature == 18.0f);
  e.light.turn(false);
  e.run(10);
  CHECK(!e.board.light && !e.light.state);
  e.set(climate::CLIMATE_MODE_OFF);
  e.run(10);
  CHECK(!e.board.on && e.c->action == climate::CLIMATE_ACTION_OFF && !e.relay.state && e.power.state == 0);
  CHECK(e.warnings.empty());
}

TEST(restart, "What is restored depends on why the ESP starts") {
  for (const auto reason : {ESP_RST_POWERON, ESP_RST_BROWNOUT, ESP_RST_INT_WDT, ESP_RST_SW, ESP_RST_USB}) {
    const bool power = reason == ESP_RST_POWERON || reason == ESP_RST_BROWNOUT;
    Esp e;
    e.run(20);
    e.set(21.0f);
    e.run(20);
    e.board.power_cut();
    e.board.mains = true;
    e.start(reason);
    e.run(30);
    CHECK(e.board.on == power && (!power || e.board.setpoint == 21.0f));
  }
}

TEST(old_flash, "The flash as v0.2.6 left it, without the goal") {
  Esp e;
  e.run(20);
  e.set(21.0f);
  e.run(20);
  CHECK(sim.nvs.size() == 3 && sim.nvs.erase(0x48415647) == 1);
  e.board.power_cut();
  e.board.mains = true;
  e.start(ESP_RST_POWERON);
  e.run(30);
  CHECK(e.board.on && e.board.setpoint == 21.0f);
}

TEST(half_written, "The mode did not reach the flash, but the goal did: the goal counts") {
  Esp e;
  e.run(20);
  e.board.on_relay_close = [&e] {
    sim.nvs[0x48415645][0] = climate::CLIMATE_MODE_OFF;
    e.board.on_relay_close = nullptr;
    e.start(ESP_RST_INT_WDT);
  };
  e.set(climate::CLIMATE_MODE_AUTO);
  e.run(40);
  CHECK(e.board.on && !e.board.manual && e.c->mode == climate::CLIMATE_MODE_AUTO);
}

TEST(flash_fails, "A failed write to the flash is tried again") {
  Esp e;
  e.run(20);
  e.set(22.0f);
  sim.nvs_fails = true;
  e.run(20);
  CHECK(sim.nvs[0x48415647][0] == 1 && e.warnings.find("flash") != std::string::npos);
  sim.nvs_fails = false;
  e.run(12);
  CHECK(sim.nvs[0x48415647][0] == 0);
}

TEST(blocked_key, "The main loop is held up with a key down: the key is released anyway") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.set(25.0f);
  CHECK(e.run_until(20, [&e] { return e.board.esp[KEY_UP] && e.board.setpoint == 23.0f; }));
  e.blocked = true;
  e.run(5);
  CHECK(e.board.setpoint == 23.0f);
  e.blocked = false;
  e.run(20);
  CHECK(e.board.setpoint == 25.0f);
}

TEST(blocked_frames, "After the main loop is held up, the frames that were waiting are not the panel") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.blocked = true;
  e.run(0.8);  // the queue is full: what comes next is lost
  e.hand(KEY_POWER);
  e.run(3);
  e.blocked = false;
  e.set(climate::CLIMATE_MODE_OFF);
  CHECK(!e.run_until(10, [&e] { return e.board.on; }));
  CHECK(e.c->mode == climate::CLIMATE_MODE_OFF);
}

TEST(late_timer, "A timer that comes late does not release the next key") {
  Esp e;
  e.run(20);
  e.timers_late_us = 1400000;
  e.c->press_key("left", 150);
  e.run(1);
  e.timers_late_us = 0;
  e.c->press_key("prog", 2100);
  int down = 0;
  for (int i = 0; i < 160; i++) {
    e.frame();
    down += e.board.esp[KEY_PROG];
  }
  CHECK(down == 160);
  e.run(1);
  CHECK(!e.board.esp[KEY_PROG]);
}

TEST(noise, "A burst of noise on D1, with the loop held up, is not a power cut") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.blocked = true;
  for (int i = 0; i < 40; i++) {
    sim.us += 50;
    e.edge();
  }
  CHECK(!sim.d1_enabled);
  e.hand(KEY_POWER);
  e.run(0.3);
  e.blocked = false;
  e.run(20);
  CHECK(sim.d1_enabled && !e.board.on);
  CHECK(e.warnings.find("Noise") != std::string::npos && e.warnings.find("no mains") == std::string::npos);
}

TEST(no_mains, "Without mains: known after two seconds, and still so 25 days later") {
  Esp e;
  e.board.power_cut();
  e.start(ESP_RST_SW);
  e.run(1.9);
  CHECK(e.panel.state != "no mains");
  e.run(0.5);
  CHECK(e.panel.state == "no mains");
  e.warnings.clear();
  for (int i = 0; i < 60; i++) {
    sim.us += 86400000000LL;
    e.run(1);
    CHECK(e.panel.state == "no mains");
  }
  CHECK(e.warnings.empty());
}

TEST(cut_queue, "Frames from before the power cut are not used after it") {
  Esp e;
  e.board.on = true;
  e.run(20);
  CHECK(e.relay.state);
  e.blocked = true;
  e.run(0.5);
  e.board.power_cut();
  e.run(0.5);
  e.blocked = false;
  e.run(1);
  CHECK(e.panel.state == "no mains" && !e.relay.state && e.power.state == 0);
  CHECK(e.c->action == climate::CLIMATE_ACTION_OFF);
}

TEST(filters, "Sensors with a filter: each reading is published once") {
  Esp e;
  e.temperature.offset = 1.0f;
  e.power.offset = 5.0f;
  e.board.on = true;
  e.run(60);
  e.hand(KEY_LEFT);
  e.run(60);
  CHECK(e.temperature.published.size() == 1 && e.temperature.state == 19.0f);
  CHECK(e.power.published.size() == 1 && e.power.state == 1135.0f);
}

int main(int argc, char **argv) {
  verbose = argc > 1;
  std::printf("The component against a simulated panel\n");
  for (const Test &t : tests()) {
    if (argc > 1 && !std::strstr(t.name, argv[1]))
      continue;
    const int before = failures;
    if (verbose)
      std::printf("  %s\n", t.name);
    t.run();
    std::printf("  %-4s %s\n", failures == before ? "ok" : "FAIL", t.name);
  }
  if (failures) {
    std::printf("%d failures\n", failures);
    return 1;
  }
  std::printf("All good\n");
  return 0;
}
