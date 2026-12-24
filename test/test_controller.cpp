// Controller tests on a PC, against a simulated panel: `make test` from the repository root.
//
// Board behaves as described in docs/panel-protocol.md (what each key does, how long the setpoint
// stays on the display, what a power cut resets). Rig is the ESP: it reads the frames, presses
// the keys, and loses its memory when it restarts, except what had reached the flash.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "controller.h"

using namespace marsan;

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static bool verbose = false;

struct Board {
  bool mains = true, on = false, light = true, manual = true, menu = false, first = false, relay = false;
  bool never_started = false;  // since the last power cut: the first I/O shows Pr:Hd
  bool dead_keys = false;
  float setpoint = 22, room = 18;
  int64_t us = 0, setpoint_until = 0;
  bool esp[KEY_COUNT] = {}, hand[KEY_COUNT] = {}, was[KEY_COUNT] = {};
  int64_t since[KEY_COUNT] = {}, repeat_at[KEY_COUNT] = {};
  std::function<void()> on_relay_close;

  void power_cut() {
    mains = on = menu = first = manual = relay = false;
    light = true;
    never_started = true;
    setpoint = 22;
    setpoint_until = 0;
  }
  void hit(int k, bool repeat) {
    if (!mains || dead_keys)
      return;
    if (repeat && k != KEY_UP && k != KEY_DOWN)
      return;
    if (first) {
      if (k == KEY_OK)
        first = never_started = false, on = true, manual = false;
      return;
    }
    if (!on) {
      if (k == KEY_POWER)
        (never_started ? first : on) = true, light = true;
      return;
    }
    if (k == KEY_POWER) {
      on = menu = false;
      light = true;
    } else if (menu) {
      if (k == KEY_PROG)
        menu = manual = false;
    } else if (k == KEY_LEFT) {
      light = !light;
    } else if (k == KEY_MANUAL) {
      manual = !manual;
    } else if (k == KEY_UP || k == KEY_DOWN) {
      if (light && manual && us < setpoint_until)
        setpoint = std::max(5.0f, std::min(32.0f, setpoint + (k == KEY_UP ? 0.5f : -0.5f)));
      light = true;
      if (manual)
        setpoint_until = us + 2700000;
    }
  }
  void step(int64_t now_us) {
    us = now_us;
    for (int k = 0; k < KEY_COUNT; k++) {
      const bool down = esp[k] || hand[k];
      if (down && !was[k]) {
        since[k] = us;
        repeat_at[k] = us + 600000;
        hit(k, false);
      } else if (down && us >= repeat_at[k]) {
        repeat_at[k] += 200000;
        hit(k, true);
      }
      if (down && k == KEY_PROG && us - since[k] >= 2000000 && on && !menu)
        menu = true, since[k] = INT64_MAX / 2;
      was[k] = down;
    }
    const bool heat = mains && on && !menu && (!manual || setpoint > room);
    const bool closes = heat && !relay;
    relay = heat;
    if (closes && on_relay_close)
      on_relay_close();
  }
  Frame frame() const {
    static const uint8_t SEG[] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
    Frame f;
    f.relay = relay;
    auto text4 = [&f](uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
      f.dig[0] = a, f.dig[1] = b, f.dig[2] = c, f.dig[3] = d;
    };
    if (first) {  // Pr:Hd, blinking as a whole
      if ((us / 500000) % 2 == 0)
        text4(0x73, 0x50, 0x76, 0x5E), f.d5 = D5_COLON;
      return f;
    }
    f.d5 = D5_DOT;
    if (!on)
      return f;
    f.status = manual ? ST_MANUAL : ST_COMFORT;
    if (menu) {
      f.status |= ST_PROG;
      text4(0x76, 0x5C, 0x50, 0x77);  // HorA
      return f;
    }
    if (!light) {
      f.d5 = 0;
      return f;
    }
    const bool sp = manual && us < setpoint_until;
    const int t = (int) std::lround((sp ? setpoint : room) * 10);
    text4(t >= 100 ? SEG[t / 100] : 0, SEG[t / 10 % 10] | SEG_DP, SEG[t % 10], sp ? 0 : 0x61);
    return f;
  }
};

struct Rig : Host {
  Board board;
  std::unique_ptr<Controller> c;
  Saved flash, ram;  // ram: saved, but not in flash yet
  bool restore = true;
  int64_t us = 1000000, boot_us = 0, flush_us = 0, esp_back_us = 0;
  std::vector<std::string> log_lines;
  int presses = 0, writes = 0, crashes = 0;

  explicit Rig(bool boot = true) {
    if (boot)
      start(true);
  }
  // ESP
  void start(bool power_on) {
    ram = flash;
    boot_us = us;
    flush_us = us + 60000000;
    c = std::make_unique<Controller>(this);
    c->set_restore_after_power_loss(restore);
    c->set_temperature_timeout(900000);
    c->set_temperature_peek_interval(600000);
    c->begin(flash, power_on);
  }
  // Hangs and restarts: what had not reached the flash is lost, and the keys are released.
  void crash(double seconds = 6) {
    note("*** ESP crash ***");
    crashes++;
    c.reset();
    for (bool &k : board.esp)
      k = false;
    esp_back_us = us + (int64_t) (seconds * 1e6);
  }
  // A power cut of the radiator, which also feeds the ESP.
  void power_cut(double seconds) {
    board.power_cut();
    crash(1e6);
    run(seconds);
    board.mains = true;
    start(true);
  }
  Ms now() const { return (us - boot_us) / 1000; }

  void frame() {
    board.step(us);
    if (!c && us >= esp_back_us)
      start(false);
    if (c && board.mains)
      c->feed(board.frame(), now());
    us += FRAME_US;
    if (c)
      c->tick(now(), board.mains);
    if (us >= flush_us) {  // ESPHome writes the preferences every minute
      flash = ram;
      flush_us += 60000000;
    }
  }
  void run(double seconds) {
    for (const int64_t end = us + (int64_t) (seconds * 1e6); us < end;)
      frame();
  }
  bool run_until(double seconds, const std::function<bool()> &done) {
    for (const int64_t end = us + (int64_t) (seconds * 1e6); us < end;) {
      if (done())
        return true;
      frame();
    }
    return done();
  }
  // Someone at the panel.
  void hand(Key k, double seconds = 0.15) {
    board.hand[k] = true;
    run(seconds);
    board.hand[k] = false;
    run(0.05);
  }
  // The interference of the relay closing hangs the ESP, the next n times.
  void crash_on_relay(int n) {
    board.on_relay_close = [this, n]() mutable {
      if (n-- > 0)
        crash();
    };
  }
  // Home Assistant
  void set(Mode m) { c->set(&m, nullptr, now()); }
  void set(float sp) { c->set(nullptr, &sp, now()); }
  void set(Mode m, float sp) { c->set(&m, &sp, now()); }

  bool logged(const char *what) const {
    return std::any_of(log_lines.begin(), log_lines.end(),
                       [what](const std::string &l) { return l.find(what) != std::string::npos; });
  }
  void note(const char *msg) const {
    if (verbose)
      std::printf("    %10.2f  %s\n", us / 1e6, msg);
  }

  // Host
  void key_down(Key key, uint32_t) override {
    board.esp[key] = true;
    presses++;
  }
  void key_up(Key key) override { board.esp[key] = false; }
  void save(const Saved &s) override { ram = s; }
  void sync() override {
    flash = ram;
    writes++;
  }
  void changed() override {}
  void log(LogLevel, const char *msg) override {
    log_lines.push_back(msg);
    note(msg);
  }
};

struct Test {
  const char *name;
  void (*run)();
};
static std::vector<Test> &tests() {
  static std::vector<Test> t;
  return t;
}
#define TEST(fn, name)                                       \
  static void fn();                                          \
  static const bool fn##_added = (tests().push_back({name, fn}), true); \
  static void fn()

TEST(turn_on, "Turn on at a setpoint, change it, program mode, turn off") {
  Rig r;
  r.run(20);
  CHECK(r.c->panel() == Panel::STANDBY && r.presses == 0);
  r.set(21.0f);
  CHECK(r.c->mode() == Mode::HEAT && r.c->target() == 21.0f);  // published at once
  r.run(20);
  CHECK(r.board.on && r.board.manual && r.board.setpoint == 21.0f && !r.c->goal_active());
  r.set(23.5f);
  r.run(20);
  CHECK(r.board.setpoint == 23.5f);
  r.set(Mode::AUTO);
  r.run(20);
  CHECK(r.board.on && !r.board.manual && r.c->mode() == Mode::AUTO && std::isnan(r.c->target()));
  r.set(Mode::OFF);
  r.run(20);
  CHECK(!r.board.on && r.c->mode() == Mode::OFF && !r.c->goal_active());
}

TEST(power_cut, "Power cut: the last mode and setpoint come back") {
  Rig r;
  r.run(20);
  r.set(19.5f);
  r.run(100);
  r.power_cut(5);
  r.run(40);
  CHECK(r.board.on && r.board.manual && r.board.setpoint == 19.5f);

  // Changed on the panel: that is what comes back.
  r.hand(KEY_UP);
  r.hand(KEY_UP);
  r.run(100);
  CHECK(r.board.setpoint == 20.0f);
  r.power_cut(5);
  r.run(40);
  CHECK(r.board.on && r.board.setpoint == 20.0f);

  r.set(Mode::OFF);
  r.run(100);
  r.power_cut(5);
  r.run(40);
  CHECK(!r.board.on && !r.board.first);
}

TEST(no_restore, "Power cut with the restore disabled: the board stays off") {
  Rig r(false);
  r.restore = false;
  r.start(true);
  r.run(20);
  r.set(19.5f);
  r.run(100);
  r.power_cut(5);
  r.run(40);
  CHECK(!r.board.on && r.presses > 0);
}

TEST(esp_restart, "Only the ESP restarts: the panel is left as it is") {
  Rig r;
  r.run(20);
  r.set(21.0f);
  r.run(100);
  r.crash();
  r.run(2);
  r.hand(KEY_UP);  // someone raises it while the ESP is starting
  r.hand(KEY_UP);
  r.run(40);
  CHECK(r.board.on && r.board.manual && r.board.setpoint == 21.5f);
  CHECK(r.c->target() == 21.5f);  // read again
}

TEST(light, "Display light off, peek at the temperature, light turned on by hand") {
  Rig r;
  r.run(20);
  r.set(21.0f);
  r.run(20);
  r.c->set_light(false, r.now());
  r.c->set_peek(true, r.now());
  r.run(10);
  CHECK(!r.board.light);
  r.board.room = 19.5f;
  r.run(620);
  CHECK(!r.board.light && r.c->temperature() == 19.5f && r.logged("Peek: 19.5"));
  r.hand(KEY_LEFT);
  r.run(60);
  CHECK(r.board.light && r.c->saved().light);
}

TEST(give_up, "Keys that do nothing: the goal is given up, and kept for the next power cut") {
  Rig r;
  r.run(20);
  r.board.dead_keys = true;
  r.set(21.0f);
  r.run(120);
  CHECK(!r.c->goal_active() && r.logged("Could not reach the goal"));
  CHECK(r.c->mode() == Mode::OFF && r.c->saved().mode == Mode::HEAT);
}

TEST(long_idle, "25 days without a key press: a command still works") {
  Rig r;
  r.run(20);
  r.set(20.0f);
  r.run(20);
  r.set(Mode::OFF);
  r.run(20);
  r.us += 25LL * 86400 * 1000000;
  r.run(5);
  r.set(21.0f);
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 21.0f);
}

TEST(mode_after_setpoint, "Setpoint and, before it is reached, the mode in another call") {
  Rig r;
  r.run(20);
  r.set(20.0f);
  r.run(20);
  r.set(23.0f);
  r.run(0.3);
  r.set(Mode::HEAT);
  CHECK(r.c->target() == 23.0f);
  r.run(20);
  CHECK(r.board.setpoint == 23.0f);

  r.set(Mode::OFF);
  r.run(20);
  r.set(Mode::HEAT);
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 23.0f);
}

TEST(setpoint_with_off, "Off or program with a setpoint: kept for the next time in manual") {
  Rig r;
  r.run(20);
  r.set(20.0f);
  r.run(20);
  r.set(Mode::OFF, 17.0f);
  r.run(100);
  CHECK(!r.board.on);
  r.set(Mode::HEAT);
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 17.0f);
  r.set(Mode::AUTO, 19.0f);
  r.run(20);
  CHECK(!r.board.manual && std::isnan(r.c->target()));
  r.set(Mode::HEAT);
  r.run(20);
  CHECK(r.board.manual && r.board.setpoint == 19.0f);

  // Turned on by hand in between: the panel wins.
  r.set(Mode::OFF, 17.0f);
  r.run(20);
  r.hand(KEY_POWER);
  r.run(60);
  CHECK(r.board.setpoint == 19.0f);
  r.hand(KEY_UP);
  r.run(20);
  r.set(Mode::HEAT);
  r.run(20);
  CHECK(r.board.setpoint == 19.0f);
}

TEST(goal_resumed, "The ESP restarts halfway through a goal: it is taken up again") {
  Rig r;
  r.run(20);
  r.set(20.0f);
  r.run(20);
  r.set(Mode::OFF);
  r.run(20);
  r.crash_on_relay(1);
  r.set(Mode::AUTO);  // turns on in manual; the relay closes before it gets to the program
  r.run(40);
  CHECK(r.crashes == 1);
  CHECK(r.board.on && !r.board.manual && r.c->mode() == Mode::AUTO);

  r.set(Mode::OFF);
  r.run(20);
  r.crash_on_relay(1);
  r.set(23.0f);
  r.run(40);
  CHECK(r.crashes == 2);
  CHECK(r.board.on && r.board.manual && r.board.setpoint == 23.0f);

  // Restoring after a power cut, too.
  r.run(60);
  r.power_cut(5);
  r.crash_on_relay(1);
  r.run(60);
  CHECK(r.crashes == 4);  // the power cut counts as one
  CHECK(r.board.on && r.board.manual && r.board.setpoint == 23.0f);
}

TEST(goal_resumed_limit, "The ESP keeps restarting: the goal is not taken up forever") {
  Rig r;
  r.run(20);
  r.set(20.0f);
  r.run(20);
  r.board.dead_keys = true;
  r.set(23.0f);
  for (int i = 0; i < 6; i++) {
    r.run(10);
    r.crash(2);
  }
  r.run(20);
  const int presses = r.presses;
  CHECK(r.logged("Goal given up"));
  r.crash();
  r.board.dead_keys = false;
  r.run(60);
  CHECK(r.presses <= presses + 1);  // only to read the setpoint
  CHECK(r.board.setpoint == 20.0f && !r.c->goal_active() && r.flash.goal_tries == 0);
}

TEST(off_stays_off, "Turned off and the ESP restarts: it stays off") {
  Rig r;
  r.run(20);
  r.set(21.0f);
  r.run(100);
  r.set(Mode::OFF);  // from Home Assistant, and a crash before the preferences are written
  r.run(5);
  r.crash();
  r.run(60);
  CHECK(!r.board.on && r.c->mode() == Mode::OFF);

  // By hand, while the ESP is starting.
  r.set(21.0f);
  r.run(100);
  r.crash();
  r.run(3);
  r.hand(KEY_POWER);
  r.run(60);
  CHECK(!r.board.on);

  // By hand, just after it has started; and then a power cut, much later.
  r.set(21.0f);
  r.run(100);
  r.crash();
  r.run(11);
  r.hand(KEY_POWER);
  r.run(600);
  r.crash();
  r.run(60);
  CHECK(!r.board.on);
  r.power_cut(5);
  r.run(60);
  CHECK(!r.board.on && !r.board.first);
}

TEST(hand_off_wins, "Turned off by hand while the ESP was after a goal: it stays off") {
  // With the ESP running.
  Rig r;
  r.run(20);
  r.set(30.0f);
  r.run(3);
  CHECK(r.board.on && r.c->goal_active());
  r.hand(KEY_POWER);
  r.run(60);
  CHECK(!r.board.on && !r.c->goal_active() && r.c->mode() == Mode::OFF);
  r.power_cut(5);
  r.run(60);
  CHECK(!r.board.on && !r.board.first);

  // While it restarts.
  Rig q;
  q.run(20);
  q.crash_on_relay(1);
  q.set(21.0f);
  CHECK(q.run_until(10, [&q] { return q.crashes == 1; }));
  q.run(3);
  q.hand(KEY_POWER);
  q.run(60);
  CHECK(!q.board.on && q.c->mode() == Mode::OFF && !q.c->goal_active());
}

TEST(off_after_toggling, "Off, after someone turns it on and off several times in a row") {
  for (int toggles = 3; toggles <= 6; toggles++) {
    Rig r;
    r.run(20);
    for (int i = 0; i < toggles; i++) {
      r.hand(KEY_POWER, 0.1);
      r.run(0.25);
    }
    r.set(Mode::OFF);
    if (!r.board.on)
      CHECK(!r.run_until(5, [&r] { return r.board.on; }));  // not even for a moment
    r.run(20);
    CHECK(!r.board.on && r.c->mode() == Mode::OFF);
  }
}

TEST(saved_without_changes, "The state found at start is saved, even if the display never changes") {
  Rig r(false);
  r.board.on = true;
  r.board.setpoint = 20;
  r.start(false);
  r.run(30);
  CHECK(r.flash.mode == Mode::HEAT && r.flash.setpoint == 20.0f);
}

TEST(flash_writes, "Flash writes: few, and none while nothing changes") {
  Rig r;
  r.run(20);
  r.set(20.0f);
  r.run(20);
  int writes = r.writes;
  CHECK(writes <= 3);
  for (int i = 0; i < 8; i++)
    r.hand(KEY_UP);
  r.run(20);
  CHECK(r.board.setpoint == 23.5f && r.flash.setpoint == 23.5f && r.writes == writes + 1);
  writes = r.writes;
  r.run(600);
  CHECK(r.writes == writes);
}

TEST(light_hand, "Light turned back on right after the ESP turns it off: it stays on") {
  Rig r;
  r.run(20);
  r.set(21.0f);
  r.run(100);
  r.set(Mode::OFF);
  r.run(20);
  r.c->set_light(false, r.now());
  r.run(20);
  r.hand(KEY_POWER);  // on by hand, with the light not wanted
  CHECK(r.run_until(30, [&r] { return r.board.on && !r.board.light; }));
  r.run(0.7);
  r.hand(KEY_LEFT);
  const int presses = r.presses;
  r.run(120);
  CHECK(r.board.light && r.c->saved().light && r.presses == presses);

  r.hand(KEY_LEFT);  // and off by hand
  r.run(60);
  CHECK(!r.board.light && !r.c->saved().light && r.presses == presses);
}

TEST(peek_hand, "Someone uses the panel during a peek: the light is left to them for a while") {
  Rig r;
  r.run(20);
  r.set(21.0f);
  r.run(20);
  r.c->set_light(false, r.now());
  r.c->set_peek(true, r.now());
  r.run(20);
  CHECK(!r.board.light);
  // The setpoint is shown over the temperature, so the peek is still waiting for it.
  CHECK(r.run_until(700, [&r] { return r.board.esp[KEY_LEFT]; }));
  r.board.setpoint_until = r.board.us + 3000000;
  r.run(0.4);
  r.board.setpoint_until = 0;
  r.hand(KEY_MANUAL);
  const int presses = r.presses;
  r.run(10);
  CHECK(r.board.light && r.presses == presses);
  r.run(20);
  CHECK(!r.board.light);
}

TEST(no_scan, "The board has no mains when the ESP starts") {
  Rig r(false);
  r.board.mains = false;
  r.start(false);
  r.run(1);
  CHECK(r.c->panel() == Panel::UNKNOWN);
  r.run(5);
  CHECK(r.c->panel() == Panel::NO_POWER && r.logged("no mains"));
  r.board.mains = true;
  r.run(20);
  CHECK(r.c->panel() == Panel::STANDBY);
}

TEST(board_only_power_cut, "Only the board loses power: the setpoint seen before does not count") {
  Rig r(false);
  r.restore = false;
  r.start(true);
  r.run(20);
  r.set(19.0f);
  r.run(20);
  r.board.power_cut();
  r.run(5);
  CHECK(r.c->panel() == Panel::NO_POWER && r.c->display_text().empty());
  r.board.mains = true;
  r.run(20);
  CHECK(!r.board.on);
  r.hand(KEY_POWER);
  r.hand(KEY_OK);
  r.hand(KEY_MANUAL);  // at the factory 22 °C
  r.run(30);
  CHECK(r.board.manual && r.c->target() == 22.0f);
}

TEST(press_key, "haverland.press_key: refused during a goal, and ends a peek") {
  Rig r;
  r.run(20);
  r.set(21.0f);
  r.run(1);
  r.c->press_key(KEY_POWER, 150, r.now());
  CHECK(r.logged("Manual key press refused"));
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 21.0f);
  r.c->set_light(false, r.now());
  r.c->set_peek(true, r.now());
  r.run(20);
  CHECK(r.run_until(700, [&r] { return r.board.esp[KEY_LEFT]; }));
  r.board.setpoint_until = r.board.us + 3000000;  // the peek cannot read the temperature
  r.run(0.5);
  r.c->press_key(KEY_MANUAL, 150, r.now());
  const int presses = r.presses;
  r.run(10);
  CHECK(!r.board.manual && r.board.light && r.presses == presses);
}

// Without arguments, every test; with a word, only those with it in the name, and their log.
int main(int argc, char **argv) {
  verbose = argc > 1;
  std::printf("Controller against a simulated panel\n");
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
