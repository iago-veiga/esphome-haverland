// The ESPHome component (haverland.cpp) on a PC, against the simulated panel: `make test`.
//
// What to do is tested in test_controller.cpp. This is about how it gets there: the interrupts
// that read the panel, the loop held up, the timers that release the keys, the flash and the
// sensors. ESP-IDF and ESPHome are replaced by stubs/.
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>

#include "board.h"
#include "haverland.h"

using namespace esphome;
using haverland::HaverlandClimate;
using haverland::HaverlandSwitch;

Sim sim;
static bool verbose = false;
static unsigned first_seed = 1, seeds = 100;  // of the random test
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
    const int64_t before = sim.us;
    sim = Sim();
    board.move_clock(sim.us - before);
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

  int slot = 0, frames = 0;
  uint32_t dead_port = 0;  // the lines without mains
  uint32_t port() const {
    if (!board.mains)
      return dead_port;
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
    slot = frames++ % 5;  // the loop does not go with the frames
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
  void set(climate::ClimateMode mode, float target) { c->call({mode, target}); }
  void set_only(float target) { c->call({{}, target}); }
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
  e.set(climate::CLIMATE_MODE_HEAT, 21.0f);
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
    e.set(climate::CLIMATE_MODE_HEAT, 21.0f);
    e.run(20);
    e.board.power_cut();
    e.board.mains = true;
    e.start(reason);
    e.run(30);
    CHECK(e.board.on == power && (!power || e.board.setpoint == 21.0f));
  }
}

TEST(goal_off_cut, "Off by hand after the last step towards 25 C, then unplugged") {
  for (const double delay : {0.5, 0.8, 1.2}) {
    Esp e;
    e.run(20);
    e.set(climate::CLIMATE_MODE_HEAT, 19.0f);
    e.run(20);
    e.set(climate::CLIMATE_MODE_OFF);
    e.run(40);
    e.set(climate::CLIMATE_MODE_HEAT, 25.0f);
    e.run(10.95);  // the last up key has been released, still in the gap before checking
    CHECK(e.board.on && e.board.setpoint == 25.0f && !e.board.esp[KEY_UP]);
    e.hand(KEY_POWER);
    e.run(delay - 0.2);  // hand() has already taken 0.2 s
    CHECK(!e.board.on && e.panel.state == "off");
    e.board.power_cut();
    e.board.mains = true;
    e.start(ESP_RST_POWERON);
    CHECK(!e.run_until(30, [&e] { return e.board.on; }));
  }
}

TEST(old_flash, "The flash as v0.2.6 left it, without the goal") {
  Esp e;
  e.run(20);
  e.set(climate::CLIMATE_MODE_HEAT, 21.0f);
  e.run(20);
  CHECK(sim.nvs.size() == 4 && sim.nvs.erase(0x48415653) == 1 && sim.nvs.erase(0x48415647) == 1);
  e.board.power_cut();
  e.board.mains = true;
  e.start(ESP_RST_POWERON);
  e.run(30);
  CHECK(e.board.on && e.board.setpoint == 21.0f);
}

TEST(factory_setpoint, "Turned on by hand after a power cut while off, with the ESP restarting: the last setpoint") {
  for (const bool old : {false, true}) {  // the flash as v0.3.0 left it: put back too, as the cut comes later
    Esp e;
    e.run(20);
    e.set(climate::CLIMATE_MODE_HEAT, 19.0f);
    e.run(20);
    e.set(climate::CLIMATE_MODE_OFF);
    e.run(20);
    if (old)
      CHECK(sim.nvs.erase(0x48415653) == 1);
    e.board.power_cut();
    e.board.mains = true;
    e.start(ESP_RST_POWERON);
    e.run(20);
    CHECK(!e.board.on && sim.nvs.at(0x48415653)[0] == 1);
    e.hand(KEY_POWER);
    e.run(1);
    e.hand(KEY_OK);
    e.run(1);
    e.start(ESP_RST_INT_WDT);
    e.run(5);
    e.hand(KEY_MANUAL);
    e.run(12);
    CHECK(e.board.on && e.board.manual && e.board.setpoint == 22.0f && e.c->target_temperature == 19.0f);
    e.run(20);
    CHECK(e.board.on && e.board.setpoint == 19.0f && e.c->target_temperature == 19.0f);
    CHECK(sim.nvs.at(0x48415653)[0] == 0);
  }
}

TEST(old_goal, "Back to v0.2.6 with a goal pending, turned off, and forward again: it stays off") {
  Esp e;
  e.run(20);
  e.set(climate::CLIMATE_MODE_HEAT, 25.0f);
  e.run(1);
  CHECK(sim.nvs.at(0x48415647)[0] == 1);
  sim.nvs.at(0x48415645)[0] = climate::CLIMATE_MODE_OFF;  // v0.2.6 does not know about the goal
  e.board.power_cut();
  e.board.mains = true;
  e.start(ESP_RST_POWERON);
  e.run(20);
  CHECK(!e.board.on);
}

TEST(flash_fails, "A failed write to the flash is tried again") {
  Esp e;
  e.run(20);
  e.set(climate::CLIMATE_MODE_HEAT, 22.0f);
  e.run(1);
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
  e.set(climate::CLIMATE_MODE_HEAT, 25.0f);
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

TEST(blocked_off, "Turned off by hand with the loop held up, and then off from Home Assistant") {
  for (double before = 0; before < 0.7; before += 0.05) {
    Esp e;
    e.board.on = true;
    e.run(20);
    e.blocked = true;
    e.run(before);
    e.hand(KEY_POWER);
    e.blocked = false;
    e.set(climate::CLIMATE_MODE_OFF);
    CHECK(!e.run_until(5, [&e] { return e.board.on; }));  // not even for a moment
  }
}

TEST(blocked_on, "Turned on by hand with the loop held up, and then off from Home Assistant") {
  Esp e;
  e.run(20);
  e.blocked = true;
  e.hand(KEY_POWER);
  e.blocked = false;
  e.set(climate::CLIMATE_MODE_OFF);
  e.run(10);
  CHECK(!e.board.on);
}

TEST(muted_off, "Turned off by hand with D1 muted, and then off from Home Assistant") {
  Esp e;
  e.board.on = true;
  e.run(20);
  for (int i = 0; i < 30; i++) {
    sim.us += 50;
    e.edge();
  }
  e.blocked = true;
  e.hand(KEY_POWER);
  e.blocked = false;
  CHECK(!e.board.on && !sim.d1_enabled);
  e.set(climate::CLIMATE_MODE_OFF);
  CHECK(!e.run_until(5, [&e] { return e.board.on; }));
}

TEST(blocked_start, "An order after a hand, and both before the loop sees that mains is back") {
  for (double before = 0.2; before < 1.2; before += 0.1) {
    Esp e;
    e.run(20);
    e.board.power_cut();
    e.run(1);
    e.board.mains = true;
    e.frame();  // the first edge of D1, not a frame yet
    e.blocked = true;
    e.run(before);
    e.hand(KEY_POWER);
    e.set(climate::CLIMATE_MODE_HEAT, 23.0f);
    e.blocked = false;
    e.run(30);
    CHECK(e.board.on && e.board.manual && e.board.setpoint == 23.0f);
  }
}

TEST(cut_blocked, "A whole power cut of the board with the loop held up") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.blocked = true;
  e.board.power_cut();
  e.run(0.5);
  e.board.mains = true;
  e.run(0.2);
  e.blocked = false;
  e.run(20);
  CHECK(e.board.on);
}

TEST(no_scan_crash, "After a crash D1 takes long to come, and someone turns it off meanwhile") {
  Esp e;
  e.run(20);
  e.set(climate::CLIMATE_MODE_HEAT, 25.0f);
  CHECK(e.run_until(2, [&e] { return e.board.relay; }));
  e.start(ESP_RST_TASK_WDT);
  sim.d1_enabled = false;
  e.run(0.5);
  e.hand(KEY_POWER);
  e.run(2);
  CHECK(!e.board.on && e.panel.state == "no mains");
  sim.d1_enabled = true;
  e.run(20);
  CHECK(!e.board.on);
}

TEST(noisy_cut, "Noise on D1 during a power cut, with an order waiting for mains") {
  Esp e;
  e.c->set_restore_after_power_loss(false);
  e.run(20);
  e.board.power_cut();
  e.run(1);
  e.set(climate::CLIMATE_MODE_HEAT, 20.0f);
  e.edge();
  e.run(1);
  e.board.mains = true;
  e.run(20);
  CHECK(e.board.on && e.board.setpoint == 20.0f);
}

TEST(same_key, "A timer that comes late does not cut short another press of the same key") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.timers_late_us = 75000;
  e.c->press_key("prog", 150);
  e.run(0.2);
  e.timers_late_us = 0;
  e.c->press_key("prog", 2100);
  e.run(2.2);
  CHECK(e.board.menu);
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
    // The days go by in one step of the clock, and that is the only thing to warn about.
    CHECK(e.warnings.find("The clock went from") != std::string::npos);
    CHECK(e.warnings.find("No display scan") == std::string::npos);
    e.warnings.clear();
  }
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

TEST(last_word, "After the loop held up, noise, power cuts and restarts, the last order is obeyed") {
  for (unsigned seed = first_seed; seed < first_seed + seeds; seed++) {
    std::mt19937 rnd(seed);
    const auto pick = [&rnd](int n) { return (int) (rnd() % n); };
    static const climate::ClimateMode MODES[] = {climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT,
                                                 climate::CLIMATE_MODE_AUTO};
    static const double GAPS[] = {0.02, 0.1, 0.4, 1, 3, 10};
    const int before = failures;
    Esp e;
    e.run(pick(8));
    for (int i = 0; i < 15; i++) {
      switch (pick(8)) {
        case 0: case 1:
          e.set(MODES[pick(3)]);
          break;
        case 2:
          e.set_only(5.0f + pick(55) * 0.5f);
          break;
        case 3:
          e.hand((Key) pick(KEY_COUNT));
          break;
        case 4:
          e.blocked = true;
          break;
        case 5:  // noise on D1
          for (int n = pick(40); n > 0; n--)
            sim.us += 50, e.edge();
          break;
        case 6:  // the board loses its mains, or only the scan does
          (pick(2) ? e.board.power_cut() : (void) 0);
          sim.d1_enabled = false;
          e.run(GAPS[pick(6)]);
          e.board.mains = sim.d1_enabled = true;
          break;
        case 7:
          e.board.on_relay_close = nullptr;
          if (pick(2))
            e.start(pick(2) ? ESP_RST_INT_WDT : ESP_RST_POWERON);
          break;
      }
      e.run(GAPS[pick(6)]);
      e.blocked = e.blocked && pick(3) != 0;
    }
    if (pick(2))
      e.hand(KEY_POWER);
    e.run(0.2);
    e.blocked = false;  // the last frames may still be in the queue
    const climate::ClimateMode m = MODES[pick(3)];
    const float sp = 15.0f + pick(20) * 0.5f;
    if (m == climate::CLIMATE_MODE_HEAT)
      e.set(climate::CLIMATE_MODE_HEAT, sp);
    else
      e.set(m);
    if (m == climate::CLIMATE_MODE_OFF && !e.board.on && std::count(e.board.esp, e.board.esp + KEY_COUNT, true) == 0)
      CHECK(!e.run_until(5, [&e] { return e.board.on; }));  // not even for a moment
    e.run(60);
    CHECK(e.board.on == (m != climate::CLIMATE_MODE_OFF) && !e.board.menu && e.c->mode == m);
    CHECK(m != climate::CLIMATE_MODE_HEAT || (e.board.manual && e.board.setpoint == sp));
    CHECK(m != climate::CLIMATE_MODE_AUTO || !e.board.manual);
    for (int k = 0; k < KEY_COUNT; k++)
      CHECK(!e.board.esp[k]);
    if (failures != before) {
      std::printf("  seed %u\n", seed);
      break;
    }
  }
}

TEST(short_cut, "A power cut too short to notice, I/O by hand, and program from Home Assistant") {
  for (double before = 10; before < 11; before += 0.1) {
    Esp e;
    e.board.on = true;
    e.board.manual = false;
    e.run(before);
    e.board.power_cut();
    e.run(0.1);
    e.board.mains = true;
    e.hand(KEY_POWER);
    CHECK(e.board.first);
    e.set(climate::CLIMATE_MODE_AUTO);
    e.run(20);
    CHECK(e.board.on && !e.board.manual);
  }
}

TEST(d1_lost, "D1 lost for a while: what happens to the radiator meanwhile is not a power cut") {
  for (const bool light : {true, false}) {
    for (double before = 0; before < 3; before += 0.45) {
      Esp e;
      e.run(20);
      e.light.turn(light);
      e.set(climate::CLIMATE_MODE_HEAT, 21.0f);
      e.run(20);
      CHECK(e.board.on && e.board.light == light);
      sim.d1_enabled = false;
      e.run(before);
      e.hand(KEY_POWER);
      e.run(0.5);
      CHECK(!e.board.on);
      sim.d1_enabled = true;
      CHECK(!e.run_until(20, [&e] { return e.board.on; }));
      CHECK(sim.nvs.at(0x48415645)[0] == climate::CLIMATE_MODE_OFF);
    }
  }
  // With the menu being opened by the ESP, on the way to the program.
  for (double before = 0.2; before < 2.2; before += 0.2) {
    Esp e;
    e.board.on = true;
    e.run(20);
    e.set(climate::CLIMATE_MODE_AUTO);
    e.run(before);
    sim.d1_enabled = false;
    e.run(0.4);
    sim.d1_enabled = true;
    e.run(20);
    CHECK(e.board.on && !e.board.manual && !e.board.menu);
  }
  // Without anyone touching it, at any moment of an order.
  for (double before = 0; before < 4; before += 0.3) {
    Esp e;
    e.run(20);
    e.set(climate::CLIMATE_MODE_HEAT, 24.0f);
    e.run(before);
    sim.d1_enabled = false;
    e.run(1);
    sim.d1_enabled = true;
    e.run(20);
    CHECK(e.board.on && e.board.setpoint == 24.0f);
  }
}

TEST(lost_hand, "A hand while no frame is read, and then an order: the order is obeyed") {
  // The loop held up since the ESP started: the queue only has what the panel showed then. With D1
  // muted after a burst of noise, it takes even longer to know. Pr:Hd may be in its dark phase.
  for (double before = 0.8; before < 2; before += 0.05) {
    Esp e;
    e.board.power_cut();
    e.board.mains = true;
    e.start(ESP_RST_INT_WDT);
    e.blocked = true;
    e.run(before);
    for (int i = 0; i < 30; i++)
      sim.us += 50, e.edge();
    e.hand(KEY_POWER);
    CHECK(e.board.first);
    e.run(1);
    e.set(climate::CLIMATE_MODE_AUTO);
    e.blocked = false;
    e.run(30);
    CHECK(e.board.on && !e.board.manual && e.c->mode == climate::CLIMATE_MODE_AUTO);
  }
  // D1 muted, on the way to another setpoint.
  Esp e;
  e.board.on = true;
  e.run(20);
  e.set(climate::CLIMATE_MODE_HEAT, 21.0f);
  CHECK(e.run_until(3, [&e] { return e.board.setpoint == 21.0f && !e.board.esp[KEY_DOWN]; }));
  e.run(0.15);
  for (int i = 0; i < 30; i++)
    sim.us += 50, e.edge();
  CHECK(!sim.d1_enabled);
  e.blocked = true;
  e.hand(KEY_DOWN);
  CHECK(e.board.setpoint == 20.5f);
  e.set(climate::CLIMATE_MODE_HEAT, 23.5f);
  e.blocked = false;
  e.run(20);
  CHECK(e.board.setpoint == 23.5f);
}

TEST(board_cut, "The board loses its mains and the ESP does not: the radiator is turned on again") {
  for (const bool light : {true, false}) {
    for (double cut = 0.35; cut < 3; cut += 0.4) {
      Esp e;
      e.dead_port = light ? 0 : 0xFF0;  // some may stay high for a while, but still
      e.run(20);
      e.light.turn(light);
      e.set(climate::CLIMATE_MODE_HEAT, 21.0f);
      e.run(20);
      e.board.power_cut();
      e.run(cut);
      e.board.mains = true;
      e.run(20);
      CHECK(e.board.on && e.board.setpoint == 21.0f && e.board.light == light);
    }
  }
}

TEST(lost_frames, "Turned off by hand while the queue is full, and off from Home Assistant on its way") {
  for (double before = 0.6; before < 0.9; before += 0.0125) {
    Esp e;
    e.board.on = true;
    e.run(20);
    e.set(climate::CLIMATE_MODE_OFF);
    CHECK(e.run_until(1, [] { return sim.nvs.at(0x48415645)[0] == climate::CLIMATE_MODE_OFF; }));
    CHECK(!e.board.esp[KEY_POWER]);
    e.blocked = true;
    e.run(before);
    e.board.hand[KEY_POWER] = true;
    e.run(0.0625);
    e.board.hand[KEY_POWER] = false;
    e.frame();
    CHECK(!e.board.on);
    e.blocked = false;
    CHECK(!e.run_until(5, [&e] { return e.board.on; }));
  }
}

TEST(start_hand_off, "An order before the first frame, and then off by hand while the ESP starts") {
  Esp e;
  e.board.on = true;
  e.set(climate::CLIMATE_MODE_HEAT, 26.0f);
  e.run(1.5);
  CHECK(e.board.on && e.panel.state == "manual");
  e.hand(KEY_POWER);
  CHECK(!e.board.on);
  CHECK(!e.run_until(10, [&e] { return e.board.on; }));
}

TEST(start_hand_cycle, "An order without mains, and then on and off by hand as soon as it is back") {
  Esp e;
  e.run(20);
  e.board.power_cut();
  e.run(1.5);  // Pr:Hd starts in its dark phase
  e.set(climate::CLIMATE_MODE_HEAT, 26.0f);
  e.board.mains = true;
  e.hand(KEY_POWER);
  CHECK(e.board.first);
  e.hand(KEY_OK);
  e.run(1.5);
  CHECK(e.board.on && e.board.relay);
  e.hand(KEY_POWER);
  CHECK(!e.board.on);
  CHECK(!e.run_until(10, [&e] { return e.board.on; }));
}

TEST(d1_lost_order, "D1 lost just after an order, and off by hand meanwhile") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.c->set_restore_after_power_loss(false);
  e.set(climate::CLIMATE_MODE_HEAT, 26.0f);  // the panel is already on, but no frame after this order will show it
  sim.d1_enabled = false;
  e.run(1);
  e.hand(KEY_POWER);
  CHECK(!e.board.on);
  e.run(1);
  sim.d1_enabled = true;
  CHECK(!e.run_until(10, [&e] { return e.board.on; }));
}

TEST(old_reading, "Off by hand and then an order, long after the last frame that could be read") {
  Esp e;
  e.board.on = true;
  e.run(20);
  sim.d1_enabled = false;
  e.run(0.25);  // it sees that the board is running, and then the loop is held up
  e.blocked = true;
  e.run(5);
  sim.d1_enabled = true;
  e.hand(KEY_POWER);
  CHECK(!e.board.on);
  e.run(0.2);
  e.set(climate::CLIMATE_MODE_AUTO);
  e.blocked = false;
  e.run(30);
  CHECK(e.board.on && !e.board.manual);
}

TEST(same_ms, "An order as soon as there is no mains, with the restore disabled") {
  Esp e;
  e.c->set_restore_after_power_loss(false);
  e.run(20);
  e.board.power_cut();
  CHECK(e.run_until(1, [&e] { return e.panel.state == "no mains"; }));
  e.set(climate::CLIMATE_MODE_HEAT, 23.0f);  // after the tick that detected the cut, in the same millisecond
  e.run(2);
  e.board.mains = true;
  e.run(30);
  CHECK(e.board.on && e.board.manual && e.board.setpoint == 23.0f);
}

TEST(muted_reading, "Off by hand with D1 muted, and off from Home Assistant on its way") {
  Esp e;
  e.board.on = true;
  e.run(20);
  e.set(climate::CLIMATE_MODE_OFF);
  CHECK(e.run_until(1, [] { return sim.nvs.at(0x48415645)[0] == climate::CLIMATE_MODE_OFF; }));
  CHECK(!e.board.esp[KEY_POWER]);
  e.blocked = true;
  for (int i = 0; i < 30; i++)
    sim.us += 50, e.edge();
  CHECK(!sim.d1_enabled);
  e.board.hand[KEY_POWER] = true;
  e.run(0.05);
  e.board.hand[KEY_POWER] = false;
  e.frame();
  CHECK(!e.board.on);
  e.blocked = false;
  CHECK(!e.run_until(5, [&e] { return e.board.on; }));
}

// Without arguments, every test; with a word, only those with it in the name, and their log. With
// two numbers after it, the first seed and how many (the log, if it is only one).
int main(int argc, char **argv) {
  if (argc == 4)
    first_seed = std::strtoul(argv[2], nullptr, 10), seeds = std::strtoul(argv[3], nullptr, 10);
  verbose = argc == 2 || seeds == 1;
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
