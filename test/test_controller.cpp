// Controller tests on a PC, against a simulated panel: `make test` from the repository root.
//
// Board (board.h) is the panel. Rig is the ESP: it reads the frames, presses the keys, and loses
// its memory when it restarts, except what had reached the flash.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "board.h"

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static bool verbose = false;
static unsigned first_seed = 1, seeds = 400;  // of the random test

struct Rig : Host {
  Board board;
  std::unique_ptr<Controller> c;
  Saved flash, ram;  // ram: saved, but not in flash yet
  bool restore = true;
  bool blind = false;        // D1 comes, but the frames are not valid
  bool flash_fails = false;  // it cannot be written
  size_t lag = 0;            // frames from a key press to the display
  std::deque<Frame> shown;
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
  Ms now() const { return (us - boot_us) / 1000 + clock_off; }
  Ms clock_off = 0;  // the clock of the ESP has jumped
  Ms glitch = 0;     // the next tick reads a wrong time, only once
  Ms press_glitch = 0;  // or the next key press

  void frame() {
    board.step(us);
    if (!c && us >= esp_back_us)
      start(false);
    if (c && board.mains && !blind) {
      shown.push_back(board.frame());
      if (shown.size() > lag) {
        c->feed(shown.front(), now());
        shown.pop_front();
      }
    }
    us += FRAME_US;
    if (c)
      c->tick(now() + std::exchange(glitch, 0), board.mains);
    if (c && us >= flush_us) {  // ESPHome writes the preferences every minute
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
  void set(Mode m, float sp) { c->set(&m, &sp, now()); }
  void set_only(float sp) { c->set(nullptr, &sp, now()); }

  bool logged(const char *what) const {
    return std::any_of(log_lines.begin(), log_lines.end(),
                       [what](const std::string &l) { return l.find(what) != std::string::npos; });
  }
  void note(const char *msg) const {
    if (verbose)
      std::printf("    %10.2f  %s\n", us / 1e6, msg);
  }

  // Host
  Ms key_down(Key key, uint32_t) override {
    board.esp[key] = true;
    presses++;
    return now() + std::exchange(press_glitch, 0);
  }
  void key_up(Key key) override { board.esp[key] = false; }
  void save(const Saved &s) override { ram = s; }
  bool sync() override {
    if (flash_fails) {  // and what was waiting is forgotten, as in ESPHome
      ram = flash;
      return false;
    }
    writes += !(flash == ram);  // ESPHome only writes what has changed
    flash = ram;
    return true;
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
  r.set(Mode::HEAT, 21.0f);
  CHECK(r.c->mode() == Mode::HEAT && r.c->target() == 21.0f);  // published at once
  r.run(20);
  CHECK(r.board.on && r.board.manual && r.board.setpoint == 21.0f && !r.c->goal_active());
  r.set(Mode::HEAT, 23.5f);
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
  r.set(Mode::HEAT, 19.5f);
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
  r.set(Mode::HEAT, 19.5f);
  r.run(100);
  r.power_cut(5);
  r.run(40);
  CHECK(!r.board.on && r.presses > 0);
}

TEST(esp_restart, "Only the ESP restarts: the panel is left as it is") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 21.0f);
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
  r.set(Mode::HEAT, 21.0f);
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
  r.set(Mode::HEAT, 21.0f);
  r.run(120);
  CHECK(!r.c->goal_active() && r.logged("Could not reach the goal"));
  CHECK(r.c->mode() == Mode::OFF && r.c->saved().mode == Mode::HEAT);
}

TEST(long_idle, "25 days without a key press: a command still works") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 20.0f);
  r.run(20);
  r.set(Mode::OFF);
  r.run(20);
  r.us += 25LL * 86400 * 1000000;
  r.run(5);
  r.set(Mode::HEAT, 21.0f);
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 21.0f);
}

TEST(mode_after_setpoint, "Setpoint and, before it is reached, the mode in another call") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 20.0f);
  r.run(20);
  r.set(Mode::HEAT, 23.0f);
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
  r.set(Mode::HEAT, 20.0f);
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

  // Turned on by hand: the same, unless they choose another one.
  r.set(Mode::OFF, 17.0f);
  r.run(20);
  r.hand(KEY_POWER);
  r.run(60);
  CHECK(r.board.on && r.board.setpoint == 17.0f);
  r.set(Mode::OFF, 21.0f);
  r.run(20);
  r.hand(KEY_POWER);
  r.run(2);
  for (int i = 0; i < 5; i++)
    r.hand(KEY_UP);
  CHECK(r.board.setpoint == 19.0f);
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
  r.set(Mode::HEAT, 20.0f);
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
  r.set(Mode::HEAT, 23.0f);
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
  r.set(Mode::HEAT, 20.0f);
  r.run(20);
  r.board.dead_keys = true;
  r.set(Mode::HEAT, 23.0f);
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
  CHECK(r.board.setpoint == 20.0f && !r.c->goal_active() && r.flash.goal_tries == GOAL_GIVEN_UP);
}

TEST(off_stays_off, "Turned off and the ESP restarts: it stays off") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 21.0f);
  r.run(100);
  r.set(Mode::OFF);  // from Home Assistant, and a crash before the preferences are written
  r.run(5);
  r.crash();
  r.run(60);
  CHECK(!r.board.on && r.c->mode() == Mode::OFF);

  // By hand, while the ESP is starting.
  r.set(Mode::HEAT, 21.0f);
  r.run(100);
  r.crash();
  r.run(3);
  r.hand(KEY_POWER);
  r.run(60);
  CHECK(!r.board.on);

  // By hand, just after it has started; and then a power cut, much later.
  r.set(Mode::HEAT, 21.0f);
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
  r.set(Mode::HEAT, 30.0f);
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
  q.set(Mode::HEAT, 21.0f);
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
  r.set(Mode::HEAT, 20.0f);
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
  r.set(Mode::HEAT, 21.0f);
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
  r.set(Mode::HEAT, 21.0f);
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
  r.set(Mode::HEAT, 19.0f);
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
  r.set(Mode::HEAT, 21.0f);
  r.run(1);
  r.c->press_key(KEY_POWER, 150);
  CHECK(r.logged("Manual key press refused"));
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 21.0f);
  r.c->set_light(false, r.now());
  r.c->set_peek(true, r.now());
  r.run(20);
  CHECK(r.run_until(700, [&r] { return r.board.esp[KEY_LEFT]; }));
  r.board.setpoint_until = r.board.us + 3000000;  // the peek cannot read the temperature
  r.run(0.5);
  r.c->press_key(KEY_MANUAL, 150);
  const int presses = r.presses;
  r.run(10);
  CHECK(!r.board.manual && r.board.light && r.presses == presses);
}

TEST(hand_off_restart, "Turned off by hand while the ESP restarts after a crash of its own goal") {
  for (double delay : {2.0, 7.0, 8.5}) {  // ESP down; just started; about to decide
    Rig r;
    r.run(20);
    r.crash_on_relay(1);
    r.set(Mode::HEAT, 23.0f);
    r.run(delay);
    CHECK(r.crashes == 1 && r.board.on);
    r.hand(KEY_POWER);
    r.run(20);
    CHECK(!r.board.on && r.flash.mode == Mode::OFF && r.flash.goal_tries == 0);
  }
}

TEST(hand_after_power_cut, "Someone uses the panel in the seconds after a power cut: nothing is restored") {
  for (bool restore : {false, true}) {
    Rig r(false);
    r.restore = restore;
    r.start(true);
    r.run(20);
    r.set(Mode::HEAT, 26.0f);
    r.run(20);
    r.power_cut(2);
    r.run(0.4);
    r.hand(KEY_POWER);  // Pr:Hd
    r.run(0.5);
    r.hand(KEY_OK);  // on, in program mode
    r.run(0.5);
    if (restore)
      r.hand(KEY_POWER);
    const int presses = r.presses;
    r.run(20);
    CHECK(r.presses == presses && r.board.on == !restore && r.board.setpoint == 22.0f);
    CHECK(r.flash.mode == (restore ? Mode::OFF : Mode::AUTO));
  }
}

TEST(goal_and_board_cut, "The board loses its mains halfway through a goal, and the ESP does not") {
  for (bool restore : {false, true}) {
    Rig r(false);
    r.restore = restore;
    r.start(true);
    r.run(20);
    r.set(Mode::HEAT, 30.0f);
    r.run(3);
    CHECK(r.board.on && r.c->goal_active());
    r.board.power_cut();
    r.run(5);
    r.board.mains = true;
    r.run(40);
    CHECK(r.board.on == restore && !r.board.first);
    CHECK(!restore || r.board.setpoint == 30.0f);
  }
}

TEST(late_panel, "Restore disabled, and the panel cannot be read for a while after a power cut") {
  Rig r(false);
  r.restore = false;
  r.flash.mode = Mode::HEAT;
  r.flash.setpoint = 21;
  r.flash.goal_tries = 1;
  r.board.power_cut();
  r.board.mains = true;
  r.start(true);
  r.blind = true;
  r.run(16);
  r.blind = false;
  r.run(20);
  CHECK(!r.board.on && !r.board.first && r.presses == 0);
}

TEST(hand_off_flash, "Turned off by hand and, two seconds later, a power cut: it stays off") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.hand(KEY_POWER);
  r.run(2);
  r.power_cut(2);
  r.run(40);
  CHECK(!r.board.on && !r.board.first);
}

TEST(blind_presses, "Without a reading of the panel no key is pressed") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.set(Mode::OFF);
  r.blind = true;
  r.run(80);
  r.blind = false;
  r.run(5);
  CHECK(!r.board.on);

  Rig q;  // reading an unknown setpoint
  q.board.on = true;
  q.run(3);
  q.blind = true;
  q.run(5);
  q.blind = false;
  q.run(10);
  CHECK(q.board.setpoint == 22.0f && q.c->target() == 22.0f);
}

TEST(given_up_off, "Off given up: it is still what a power cut brings back") {
  for (bool restart : {false, true}) {
    Rig r;
    r.board.on = true;
    r.run(20);
    r.board.dead_keys = true;
    r.set(Mode::OFF);
    if (!restart)
      r.c->set_light(false, r.now());
    CHECK(r.run_until(100, [&r] { return !r.c->goal_active(); }));
    r.board.dead_keys = false;
    if (restart)
      r.crash();
    r.run(30);  // the ESP turns the light off, or reads the setpoint
    CHECK(r.flash.mode == Mode::OFF);
    r.power_cut(2);
    r.run(30);
    CHECK(!r.board.on && !r.board.first);
  }
}

TEST(given_up_hand, "Setpoint given up, and then changed by hand: the hand counts") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.board.dead_keys = true;
  r.set(Mode::HEAT, 26.0f);
  r.run(100);
  CHECK(!r.c->goal_active() && r.flash.setpoint == 26.0f);
  r.board.dead_keys = false;
  r.hand(KEY_DOWN);
  r.hand(KEY_DOWN);
  r.run(10);
  CHECK(r.board.setpoint == 21.5f && r.flash.setpoint == 21.5f && r.flash.mode == Mode::HEAT);
}

TEST(given_up_turned_off, "Heat given up; later it is off and the ESP restarts: a power cut does not turn it on") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.board.dead_keys = true;
  r.set(Mode::HEAT, 26.0f);
  r.run(100);
  r.board.dead_keys = false;
  r.crash();
  r.run(2);
  r.hand(KEY_POWER);  // the ESP cannot see it
  r.run(30);
  r.power_cut(2);
  r.run(40);
  CHECK(!r.board.on && !r.board.first);
}

TEST(crossed_orders, "Heat a moment after off or program, before the panel has changed") {
  for (Mode m : {Mode::OFF, Mode::AUTO}) {
    for (double gap : {0.05, 0.3, 1.0, 3.0}) {
      Rig r;
      r.board.on = true;
      r.run(20);
      r.set(m, 17.0f);
      r.run(gap);
      r.set(Mode::HEAT);
      r.run(30);
      CHECK(r.board.on && r.board.manual && r.board.setpoint == 17.0f && r.flash.setpoint == 17.0f);
    }
  }
  for (double gap : {0.05, 0.3, 1.0, 3.0}) {  // and off a moment after heat
    Rig r;
    r.run(20);
    r.set(Mode::HEAT, 23.0f);
    r.run(gap);
    r.set(Mode::OFF);
    r.run(30);
    CHECK(!r.board.on && r.flash.mode == Mode::OFF);
  }
}

TEST(turned_back, "Another setpoint, the other way, at any moment of the way to the first one") {
  for (int i = 0; i < 160; i++) {
    Rig r;
    r.lag = i % 2 ? 0 : 8;
    r.board.on = true;
    r.run(20);
    r.set(Mode::HEAT, 30.0f);
    r.run(2 + i * 0.0125);
    r.set(Mode::HEAT, 20.0f);
    r.run(30);
    CHECK(r.board.setpoint == 20.0f && !r.c->goal_active());
  }
}

TEST(order_without_mains, "An order while the board has no mains: kept until it has") {
  Rig r(false);
  r.restore = false;
  r.start(true);
  r.run(20);
  r.board.power_cut();
  r.run(5);
  r.set(Mode::HEAT, 23.0f);
  r.run(200);
  r.board.mains = true;
  r.run(40);
  CHECK(r.board.on && r.board.setpoint == 23.0f && r.flash.mode == Mode::HEAT);
}

TEST(light_off_after_goal, "Light turned off by hand right after a goal: it stays off") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 23.0f);
  CHECK(r.run_until(10, [&r] { return !r.c->goal_active(); }));
  r.hand(KEY_LEFT);
  r.run(60);
  CHECK(!r.board.light && !r.flash.light);
}

TEST(peek_setpoint_hand, "Someone changes the setpoint during the first peek: the light is left on") {
  Rig r(false);
  r.board.on = r.flash.peek = true;
  r.board.light = r.flash.light = false;
  r.start(false);
  CHECK(r.run_until(20, [&r] { return r.board.esp[KEY_UP]; }));  // reading the setpoint
  r.run(0.5);
  r.hand(KEY_DOWN);
  r.run(5);
  CHECK(r.board.setpoint == 21.5f && r.board.light);
}

TEST(demand, "Heat demand: from the dot of the panel, gone a second after the last one") {
  Rig r(false);
  r.board.on = true;
  r.board.light = r.flash.light = false;
  r.start(false);
  r.run(3);
  CHECK(r.c->relay() && r.c->demand());
  for (int i = 0; i < 400; i++) {  // it does not flicker with the blink
    r.frame();
    CHECK(r.c->demand());
  }
  r.hand(KEY_POWER);
  r.run(1.1);
  CHECK(!r.c->relay() && !r.c->demand());
}

TEST(redundant_orders, "Off when it is off, program when it is in program: nothing is written or pressed") {
  Rig r;
  r.run(20);
  for (int i = 0; i < 10; i++) {
    r.set(Mode::OFF);
    r.run(1);
  }
  CHECK(r.writes == 0 && r.presses == 0);
  r.set(Mode::AUTO);
  r.run(30);
  const int writes = r.writes, presses = r.presses;
  for (int i = 0; i < 10; i++) {
    r.set(Mode::AUTO);
    r.run(1);
  }
  CHECK(r.writes == writes && r.presses == presses && !r.board.manual);
  r.set(Mode::AUTO, 19.0f);  // but the setpoint for later is kept
  r.run(1);
  CHECK(r.flash.setpoint == 19.0f && r.presses == presses);
}

TEST(flash_fails, "The flash cannot be written for a while: it is tried again") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 22.0f);
  r.run(1);
  CHECK(r.flash.goal_tries == 1);
  r.flash_fails = true;
  r.run(20);
  CHECK(!r.c->goal_active() && r.board.on && r.flash.goal_tries == 1);
  r.flash_fails = false;
  r.run(12);
  CHECK(r.flash.goal_tries == 0 && r.flash.mode == Mode::HEAT && r.flash.setpoint == 22.0f);
}

TEST(long_press, "A long press lasts as long as it should, whatever delays it") {
  struct Slow : Rig {
    void log(LogLevel level, const char *msg) override {
      if (std::strstr(msg, "Pressing"))
        us += 300000;
      Rig::log(level, msg);
    }
  } r;
  r.board.on = true;
  r.run(20);
  r.set(Mode::AUTO);
  CHECK(r.run_until(2, [&r] { return r.board.esp[KEY_PROG]; }));
  const Ms down = r.now();
  CHECK(r.run_until(4, [&r] { return !r.board.esp[KEY_PROG]; }));
  CHECK(r.now() - down >= 2090 && r.board.menu);
}

TEST(old_frames, "Frames read a while ago do not say what the panel shows now") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.board.dead_keys = true;
  r.set(Mode::OFF);
  r.run(2);
  const int presses = r.presses;
  const Frame before = r.board.frame();
  const Ms then = r.now();
  r.us += 5000000;
  for (int i = 0; i < 64; i++) {
    r.c->feed(before, then + i * 12);
    r.c->tick(r.now(), true);
  }
  CHECK(r.presses == presses);
}

TEST(periodic_save, "On and off by hand, with the periodic write of ESPHome in between") {
  Rig r;
  r.board.manual = false;
  r.run(59);
  r.hand(KEY_POWER);
  r.run(1);
  CHECK(r.flash.mode == Mode::AUTO);
  r.hand(KEY_POWER);
  r.run(20);
  CHECK(r.flash.mode == Mode::OFF);
  r.power_cut(2);
  r.run(30);
  CHECK(!r.board.on);
}

TEST(off_while_giving_up, "Off by hand as the ESP gives up on a goal: it stays off") {
  Rig r;  // too many presses
  r.board.on = true;
  r.run(20);
  r.board.dead_keys = true;
  const int before = r.presses;
  r.set(Mode::HEAT, 30.0f);
  CHECK(r.run_until(90, [&] { return r.presses == before + 100; }));
  r.run(0.25);
  r.board.dead_keys = false;
  r.hand(KEY_POWER);
  r.run(10);
  CHECK(!r.board.on && r.flash.mode == Mode::OFF);
  r.power_cut(2);
  r.run(30);
  CHECK(!r.board.on);

  for (double t = 85; t < 91; t += 0.25) {  // too much time
    Rig q;
    q.board.on = true;
    q.run(20);
    q.set(Mode::HEAT, 30.0f);
    q.run(2);
    q.blind = true;
    q.run(t);
    q.blind = false;
    q.hand(KEY_POWER);
    q.run(10);
    CHECK(!q.board.on && q.flash.mode == Mode::OFF);
  }
}

TEST(cut_after_hand, "Turned on, off or to program mode by hand, and a power cut soon after") {
  for (const double t : {1.2, 2.0, 4.0, 10.0}) {
    Rig r;
    r.run(20);
    r.set(Mode::HEAT, 19.0f);
    r.run(20);
    r.set(Mode::OFF);
    r.run(60);
    r.hand(KEY_POWER);
    r.run(t);
    r.power_cut(5);
    r.run(30);
    CHECK(r.board.on && r.board.manual && r.board.setpoint == 19.0f);
    r.hand(KEY_MANUAL);
    r.run(t);
    r.power_cut(5);
    r.run(30);
    CHECK(r.board.on && !r.board.manual);
    r.hand(KEY_POWER);
    r.run(t);
    r.power_cut(5);
    r.run(30);
    CHECK(!r.board.on);
  }
}

TEST(first_start_saved, "Left in Pr:Hd by hand after a power cut: another one does not turn it on") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 24.0f);
  r.run(20);
  r.power_cut(2);
  r.run(0.4);
  r.hand(KEY_POWER);
  r.run(30);
  CHECK(r.board.first && !r.board.on && r.flash.mode == Mode::OFF);
  r.power_cut(2);
  r.run(30);
  CHECK(!r.board.on);
}

TEST(hand_before_order, "An order waiting for mains, and someone at the panel first") {
  Rig r;
  r.board.power_cut();
  r.run(5);
  r.set(Mode::HEAT, 30.0f);
  r.board.mains = true;
  r.run(0.4);
  r.hand(KEY_POWER);
  r.run(30);
  CHECK(r.board.first && !r.board.on && r.flash.mode == Mode::OFF && !r.c->goal_active());
}

TEST(hand_during_goal, "The setpoint, the light or the mode changed by hand while the ESP is after a goal") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.set(Mode::HEAT, 30.0f);
  CHECK(r.run_until(10, [&r] { return r.board.setpoint == 23.0f && !r.board.esp[KEY_UP]; }));
  r.hand(KEY_LEFT);
  r.run(40);
  CHECK(r.board.setpoint == 30.0f && !r.board.light && !r.flash.light);  // only the light

  r.hand(KEY_LEFT);
  r.set(Mode::HEAT, 22.0f);
  CHECK(r.run_until(10, [&r] { return r.board.setpoint == 28.0f && !r.board.esp[KEY_DOWN]; }));
  r.hand(KEY_UP);
  r.run(40);
  CHECK(r.board.setpoint >= 28.0f && r.flash.setpoint == r.board.setpoint && r.logged("changed on the panel"));

  r.set(Mode::HEAT, 22.0f);
  CHECK(r.run_until(10, [&r] { return r.board.setpoint == 27.0f && !r.board.esp[KEY_DOWN]; }));
  r.hand(KEY_MANUAL);
  r.run(40);
  CHECK(!r.board.manual && r.c->mode() == Mode::AUTO && r.flash.mode == Mode::AUTO);
}

TEST(order_unread, "Off just after a hand that could not be read") {
  for (bool on : {false, true}) {
    Rig r;
    r.board.on = on;
    r.run(20);
    r.blind = true;
    r.hand(KEY_POWER);
    CHECK(r.board.on == !on);
    r.set(Mode::OFF);
    r.blind = false;
    if (on)
      CHECK(!r.run_until(5, [&r] { return r.board.on; }));  // not even for a moment
    r.run(30);
    CHECK(!r.board.on && r.flash.mode == Mode::OFF);
  }
}

TEST(order_missed, "Off a few frames after a hand, and those frames could not be read") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.blind = true;
  r.board.hand[KEY_POWER] = true;
  r.run(0.03);
  CHECK(!r.board.on);
  r.board.hand[KEY_POWER] = false;
  r.set(Mode::OFF);
  r.run(0.03);
  r.blind = false;
  CHECK(!r.run_until(5, [&r] { return r.board.on; }));
}

TEST(start_off_cut, "Off by hand while the ESP starts, and then a power cut") {
  Rig r;
  r.run(20);
  r.crash_on_relay(1);
  r.set(Mode::HEAT, 30.0f);
  CHECK(r.run_until(10, [&r] { return r.crashes == 1 && r.c && r.c->is_on(); }));
  r.hand(KEY_POWER);
  r.run(1.5);
  r.power_cut(2);
  r.run(30);
  CHECK(!r.board.on);
}

TEST(early_hand, "Off by hand just after the ESP turns it on") {
  for (int i = 0; i < 32; i++) {
    for (int j = 0; j < 40; j++) {
      Rig r;
      r.run(20 + i * 0.0125);
      r.set(Mode::HEAT, 24.0f);
      CHECK(r.run_until(5, [&r] { return r.board.on && !r.board.esp[KEY_POWER]; }));
      r.run(0.0125 * (j + 1));
      r.hand(KEY_POWER);
      CHECK(!r.board.on);
      r.run(10);
      CHECK(!r.board.on && r.flash.mode == Mode::OFF);
    }
  }
}

TEST(restart_twice, "Turned on by hand after a power cut, and the relay restarts the ESP before it decides") {
  Rig r(false);
  r.restore = false;
  r.start(true);
  r.run(20);
  r.set(Mode::HEAT, 30.0f);
  r.run(2);
  CHECK(r.c->goal_active());
  r.power_cut(2);
  r.run(0.4);
  r.hand(KEY_POWER);
  r.run(0.6);
  r.crash_on_relay(1);
  r.hand(KEY_OK);
  CHECK(!r.c && r.board.on && !r.board.manual);
  r.run(40);
  CHECK(!r.board.manual && r.flash.mode == Mode::AUTO);
}

TEST(light_after_cut, "Turned on by hand after a power cut, and the light turned off") {
  Rig r;
  r.power_cut(2);
  r.run(0.4);
  r.hand(KEY_POWER);
  r.run(0.6);
  r.hand(KEY_OK);
  r.run(0.3);
  r.hand(KEY_LEFT);
  r.run(30);
  CHECK(r.board.on && !r.board.light && !r.flash.light);
}

TEST(first_batch, "A hand in the first frames read after a power cut, all at once") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 24.0f);
  r.run(20);
  r.power_cut(2);
  for (int i = 0; i < 16; i++) {
    r.board.hand[KEY_POWER] = i >= 8;
    r.board.step(r.us);
    r.c->feed(r.board.frame(), r.now());
    r.us += FRAME_US;
  }
  r.board.hand[KEY_POWER] = false;
  CHECK(r.c->panel() == Panel::FIRST_START);
  r.c->tick(r.now(), true);
  r.run(30);
  CHECK(!r.board.on);
}

TEST(goal_not_saved, "The goal cannot be written: turning on waits a little, turning off does not") {
  Rig r;
  r.run(20);
  r.crash_on_relay(1);
  r.flash_fails = true;
  r.set(Mode::HEAT, 16.0f);
  r.run(1.5);
  CHECK(!r.board.on);
  r.flash_fails = false;
  r.run(40);
  CHECK(r.crashes == 1 && r.board.on && r.board.setpoint == 16.0f);

  r.flash_fails = true;
  r.set(Mode::OFF);
  r.run(0.5);
  CHECK(!r.board.on);
  r.set(Mode::HEAT, 23.0f);  // and it does not wait forever
  r.run(20);
  CHECK(r.board.on && r.board.setpoint == 23.0f);
}

// A few minutes of anything: orders, hands, crashes, power cuts, a panel that cannot be read.
static void mess(Rig &r, std::mt19937 &rnd) {
  auto pick = [&rnd](int n) { return (int) (rnd() % n); };
  static const double GAPS[] = {0.05, 0.2, 0.5, 1, 2, 4, 9, 20};
  static const Mode MODES[] = {Mode::OFF, Mode::HEAT, Mode::AUTO};
  for (int i = 0; i < 12; i++) {
    switch (pick(10)) {
      case 0: case 1:
        if (r.c) r.set(MODES[pick(3)]);
        break;
      case 2:
        if (r.c) r.set_only(5.0f + pick(55) * 0.5f);
        break;
      case 3:
        if (r.c) r.set(MODES[pick(3)], 5.0f + pick(55) * 0.5f);
        break;
      case 4: case 5:
        r.hand((Key) pick(KEY_COUNT));
        break;
      case 6:
        r.crash(1 + pick(6));
        break;
      case 7:
        if (pick(2)) {
          r.power_cut(1 + pick(5));
        } else {  // only the board
          r.board.power_cut();
          r.run(1 + pick(5));
          r.board.mains = true;
        }
        break;
      case 8:
        (pick(2) ? r.blind : r.board.dead_keys) = true;
        break;
      case 9:
        if (r.c) pick(2) ? r.c->set_light(pick(2), r.now()) : r.c->set_peek(pick(2), r.now());
        break;
    }
    r.run(GAPS[pick(8)]);
    if (pick(3) == 0)
      r.blind = r.board.dead_keys = false;
  }
  r.blind = r.board.dead_keys = false;
}

TEST(last_word, "After anything at all, the last order is obeyed, and off by hand is off") {
  for (unsigned seed = first_seed; seed < first_seed + seeds; seed++) {
    std::mt19937 rnd(seed);
    const int before = failures;
    Rig r;
    if (rnd() % 2)
      r.crash_on_relay(1 + rnd() % 3);
    r.run(rnd() % 20);
    mess(r, rnd);
    CHECK(r.run_until(20, [&r] { return r.c != nullptr; }));
    r.board.on_relay_close = nullptr;

    static const Mode MODES[] = {Mode::OFF, Mode::HEAT, Mode::AUTO};
    const Mode m = MODES[rnd() % 3];
    const float sp = 15.0f + (rnd() % 20) * 0.5f;
    r.set(m, sp);
    r.run(70);
    CHECK(r.board.on == (m != Mode::OFF) && !r.board.menu && !r.c->goal_active());
    CHECK(m == Mode::OFF || !r.board.first);  // Pr:Hd is off too
    CHECK(m == Mode::OFF || r.board.manual == (m == Mode::HEAT));
    CHECK(m != Mode::HEAT || r.board.setpoint == sp);
    CHECK(r.c->mode() == m && r.flash.mode == m && r.flash.setpoint == sp && r.flash.goal_tries == 0);

    // The same after a power cut.
    r.power_cut(2);
    r.run(70);
    CHECK(r.board.on == (m != Mode::OFF) && (m != Mode::HEAT || r.board.setpoint == sp));

    // Off by hand, at any time after an order that turns it on, and then a crash or a power cut.
    r.set(rnd() % 2 ? Mode::HEAT : Mode::AUTO, sp + 3);
    CHECK(r.run_until(20, [&r] { return r.board.on && !r.board.esp[KEY_POWER]; }));
    r.run(0.05 + (rnd() % 640) * 0.0125);
    if (rnd() % 4 == 0)
      r.crash(1 + rnd() % 3), r.run((rnd() % 640) * 0.0125);
    r.hand(KEY_POWER);
    if (!r.board.on) {
      const int then = rnd() % 3;
      if (then == 2)
        CHECK(r.run_until(20, [&r] { return r.c != nullptr; }));  // it has to see it
      r.run(then == 2 ? 1.5 : (rnd() % 40) * 0.1);
      if (then == 1)
        r.crash();
      if (then == 2)
        r.power_cut(3);
      r.run(70);
      CHECK(!r.board.on && !r.board.first && r.c->mode() == Mode::OFF && r.flash.mode == Mode::OFF);
    }
    if (failures != before) {
      std::printf("  seed %u\n", seed);
      break;
    }
  }
}

TEST(hand_after_step, "The setpoint moved on by hand after the last step of the ESP") {
  for (double after = 0.15; after < 0.6; after += 0.05) {
    Rig r;
    r.board.on = true;
    r.run(20);
    r.set(Mode::HEAT, 22.5f);
    CHECK(r.run_until(3, [&r] { return r.board.setpoint == 22.5f && !r.board.esp[KEY_UP]; }));
    r.run(after);
    r.hand(KEY_UP);
    CHECK(r.board.setpoint == 23.0f);
    r.run(10);
    CHECK(r.board.setpoint == 23.0f && r.flash.setpoint == 23.0f);
  }
}

TEST(hand_mode, "Back to program by hand right after the ESP goes to manual, and the other way") {
  Rig r;
  r.board.on = true;
  r.board.manual = false;
  r.run(20);
  r.set(Mode::HEAT, 28.0f);
  CHECK(r.run_until(2, [&r] { return r.board.manual && !r.board.esp[KEY_MANUAL]; }));
  r.run(0.15);
  r.hand(KEY_MANUAL);
  CHECK(!r.board.manual);
  r.run(30);
  CHECK(!r.board.manual && r.flash.mode == Mode::AUTO);

  r.set(Mode::HEAT, 20.0f);
  r.run(20);
  r.set(Mode::AUTO);
  CHECK(r.run_until(5, [&r] { return !r.board.manual && !r.board.menu && !r.board.esp[KEY_PROG]; }));
  r.run(0.15);
  r.hand(KEY_MANUAL);
  CHECK(r.board.manual);
  r.run(30);
  CHECK(r.board.manual && r.flash.mode == Mode::HEAT);
}

TEST(hand_menu, "The menu opened by hand during a goal: it is left open") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.set(Mode::HEAT, 28.0f);
  r.run(1.2);
  r.hand(KEY_PROG, 2.2);
  CHECK(r.board.menu);
  r.run(10);
  CHECK(r.board.menu && !r.c->goal_active());
}

TEST(hand_light, "The light turned off and on by hand during a goal: it stays on") {
  Rig r;
  r.board.on = true;
  r.run(20);
  r.set(Mode::HEAT, 28.0f);
  r.run(1.15);
  r.hand(KEY_LEFT);
  CHECK(!r.board.light);
  r.hand(KEY_LEFT);
  CHECK(r.board.light);
  r.run(30);
  CHECK(r.board.light && r.flash.light && r.board.setpoint == 28.0f);
}

TEST(slow_light, "The board takes a while to light the display after turning on: that is not a hand") {
  for (double blank = 0.1; blank < 0.7; blank += 0.1) {
    Rig r;
    r.board.blank_on = blank;
    r.run(20);
    r.c->set_light(false, r.now());
    r.set(Mode::HEAT, 24.0f);
    r.run(30);
    CHECK(r.board.on && r.board.setpoint == 24.0f && !r.board.light && !r.flash.light);
  }
}

TEST(boot_leds, "LEDs lit as mains comes back, with an order waiting for it") {
  Rig r;
  r.board.power_cut();
  r.run(5);
  r.set(Mode::HEAT, 23.0f);
  r.board.mains = true;
  Frame boot;
  boot.status = ST_MANUAL;
  for (int i = 0; i < 12; i++) {
    r.c->feed(boot, r.now());
    r.us += FRAME_US;
    r.c->tick(r.now(), true);
  }
  r.run(30);
  CHECK(r.board.on && r.board.setpoint == 23.0f);
}

TEST(replaced_order, "Another order right after heat, and the relay restarts the ESP") {
  for (int frames = 0; frames < 80; frames++) {
    for (const Mode m : {Mode::OFF, Mode::AUTO}) {
      Rig r;
      r.run(20);
      r.crash_on_relay(1);
      r.set(Mode::HEAT, 28.0f);
      for (int i = 0; i < frames && r.c; i++)
        r.frame();
      if (!r.c)
        break;  // too late
      r.set(m);
      r.run(40);
      CHECK(r.board.on == (m != Mode::OFF) && (!r.board.on || !r.board.manual) && r.flash.mode == m);
    }
  }
}

TEST(first_start_dark, "I/O by hand as the ESP is about to restore, with Pr:Hd in its dark phase") {
  for (double cut = 2; cut < 3; cut += 0.2) {
    for (double before = 2.5; before < 3.1; before += 0.05) {
      Rig r;
      r.run(20);
      r.set(Mode::HEAT, 24.0f);
      r.run(20);
      r.power_cut(cut);
      r.run(before);
      if (r.c->goal_active())
        break;  // restoring already
      r.hand(KEY_POWER);
      CHECK(r.board.first);
      r.run(30);
      CHECK(!r.board.on && r.flash.mode == Mode::OFF);
    }
  }
}

TEST(gap_dark, "An order after a hand that nobody read, with Pr:Hd in its dark phase") {
  Rig r;
  r.run(10);
  r.board.power_cut();
  r.run(5);
  const Ms before = r.now();
  while (r.us % 1000000 != 400000)  // the dark phase begins in 100 ms
    r.us += 100;
  r.us += 1000000;
  r.set(Mode::AUTO);
  for (int i = 0; i < 10; i++)
    r.c->feed(r.board.frame(), before + i * 12);  // off: these were waiting
  r.c->tick(r.now(), true);
  r.board.mains = r.board.first = true;  // I/O by hand after them, and before the order
  r.us += 100000;
  r.run(30);
  CHECK(r.board.on && !r.board.manual);
}

TEST(early_light, "The light turned off by hand just after the ESP turns the radiator on") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 25.0f);
  CHECK(r.run_until(2, [&r] { return r.board.on && !r.board.esp[KEY_POWER]; }));
  r.run(0.3);
  r.hand(KEY_LEFT);
  CHECK(!r.board.light);
  r.run(30);
  CHECK(!r.board.light && !r.flash.light);
}

TEST(hand_then_order, "Manual by hand, program from Home Assistant, and the temperature changes meanwhile") {
  Rig r;
  r.board.on = true;
  r.board.manual = false;
  r.run(20);
  r.board.hand[KEY_MANUAL] = true;
  r.run(0.05);
  CHECK(r.board.manual);
  r.board.hand[KEY_MANUAL] = false;
  r.set(Mode::AUTO);
  r.run(0.025);
  r.board.room += 0.1f;  // restarts the eight-frame count, with no further key presses
  r.run(15);
  CHECK(!r.board.manual && !r.board.menu && r.flash.mode == Mode::AUTO);
}

TEST(quick_cut, "Turned on by hand, off again and unplugged straight away") {
  Rig r;
  r.run(20);
  r.hand(KEY_POWER);
  r.run(2);
  CHECK(r.board.on && r.flash.mode == Mode::HEAT);
  r.hand(KEY_POWER);
  r.run(0.5);
  CHECK(!r.board.on);
  r.power_cut(5);
  CHECK(!r.run_until(30, [&r] { return r.board.on; }));
}

TEST(setpoint_cut, "Turned on and the setpoint lowered by hand, and a power cut soon after") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 22.0f);
  r.run(20);
  r.set(Mode::OFF);
  r.run(30);
  r.hand(KEY_POWER);
  r.run(1.6);
  r.hand(KEY_DOWN);
  r.hand(KEY_DOWN);
  CHECK(r.board.setpoint == 21.5f);
  r.run(3.5);
  r.power_cut(5);
  r.run(30);
  CHECK(r.board.on && r.board.setpoint == 21.5f);
}

TEST(light_twice, "The light turned off and back on by hand just after the ESP turns the radiator on") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 25.0f);
  CHECK(r.run_until(2, [&r] { return r.board.on && !r.board.esp[KEY_POWER]; }));
  r.run(0.1);
  r.hand(KEY_LEFT);
  CHECK(!r.board.light);
  r.run(0.1);
  r.hand(KEY_LEFT);
  CHECK(r.board.light);
  r.run(30);
  CHECK(r.board.light && r.flash.light);
}

TEST(read_and_off, "The light turned on by hand to read it, then turned off and unplugged") {
  for (const double t : {1.0, 3.0, 4.6, 5.5}) {
    Rig r;
    r.run(20);
    r.set(Mode::HEAT, 22.0f);
    r.run(20);
    r.c->set_light(false, r.now());
    r.run(10);
    CHECK(r.board.on && !r.board.light && r.flash.mode == Mode::HEAT);
    r.hand(KEY_LEFT);
    r.run(t);
    CHECK(r.board.light);
    r.hand(KEY_POWER);
    r.run(0.3);  // half a second since I/O was pressed
    CHECK(!r.board.on);
    r.power_cut(5);
    CHECK(!r.run_until(30, [&r] { return r.board.on; }));
  }
}

// Whatever the ESP is doing, off is off: a power cut half a second later does not bring it back.
TEST(off_and_cut, "Turned off at any moment of any order, and unplugged half a second later") {
  struct Case {
    const char *name;
    std::function<void(Rig &)> before, order;
  };
  const auto at_19 = [](Rig &r) {
    r.set(Mode::HEAT, 19.0f);
    r.run(20);
  };
  const auto off = [at_19](Rig &r) {
    at_19(r);
    r.set(Mode::OFF);
    r.run(65);
  };
  const auto dark = [at_19](Rig &r) {
    at_19(r);
    r.c->set_light(false, r.now());
    r.run(20);
  };
  const auto to_25 = [](Rig &r) { r.set(Mode::HEAT, 25.0f); };
  const auto to_program = [](Rig &r) { r.set(Mode::AUTO); };
  const Case cases[] = {
      {"off, 25 C", off, to_25},
      {"off, program", off, to_program},
      {"off, on by hand", off, [](Rig &r) { r.hand(KEY_POWER); }},
      {"19 C, 25 C", at_19, to_25},
      {"19 C, program", at_19, to_program},
      {"19 C, a power cut", at_19, [](Rig &r) { r.power_cut(5); }},
      {"19 C, light off", at_19, [](Rig &r) { r.c->set_light(false, r.now()); }},
      {"light off, 25 C", dark, to_25},
      {"light off, light on", dark, [](Rig &r) { r.c->set_light(true, r.now()); }},
  };
  int tried = 0;
  for (const Case &k : cases) {
    for (const bool by_hand : {true, false}) {
      for (double t = 0.05; t < 13; t += 0.23) {
        Rig r;
        r.run(20);
        k.before(r);
        k.order(r);
        r.run(t);
        if (!r.board.on || r.board.esp[KEY_POWER])
          continue;
        if (by_hand)
          r.hand(KEY_POWER);
        else
          r.set(Mode::OFF);
        r.run(by_hand ? 0.3 : 0.5);
        if (by_hand && r.board.on)
          continue;  // that press did something else
        r.power_cut(5);
        tried++;
        if (r.run_until(30, [&r] { return r.board.on; })) {
          std::printf("    %s, off %s after %.2f s\n", k.name, by_hand ? "by hand" : "from Home Assistant", t);
          CHECK(!r.board.on);
        }
      }
    }
  }
  CHECK(tried > 700);
}

// Off at 19 °C, and a power cut: the board is off and at its factory setpoint, 22 °C.
static void cut_while_off(Rig &r) {
  r.run(20);
  r.set(Mode::HEAT, 19.0f);
  r.run(20);
  r.set(Mode::OFF);
  r.run(20);
  r.power_cut(5);
  r.run(30);
  CHECK(!r.board.on && !r.board.first && r.board.setpoint == 22.0f && r.flash.setpoint_lost);
}
// The first time after a power cut: Pr:Hd, program mode and, from there, manual.
static void on_by_hand(Rig &r) {
  r.hand(KEY_POWER);
  r.run(1);
  if (r.board.first)
    r.hand(KEY_OK);
  r.run(1);
  if (r.board.on && !r.board.manual)
    r.hand(KEY_MANUAL);
}

TEST(factory_setpoint, "Turned on by hand after a power cut while it was off: the last setpoint is put back") {
  for (const bool light : {true, false}) {
    Rig r;
    cut_while_off(r);
    if (!light)
      r.c->set_light(false, r.now());
    const int presses = r.presses;
    on_by_hand(r);
    r.run(13);
    CHECK(r.presses == presses && r.c->target() == 19.0f);  // the panel is left to them for a while
    r.run(20);
    CHECK(r.board.on && r.board.manual && r.board.setpoint == 19.0f && r.c->target() == 19.0f);
    CHECK(r.board.light == light);
    CHECK(r.flash.mode == Mode::HEAT && r.flash.setpoint == 19.0f && !r.flash.setpoint_lost && r.flash.goal_tries == 0);
    // Only once: from now on, the panel is what counts.
    r.hand(KEY_UP);
    r.hand(KEY_UP);
    const float chosen = r.board.setpoint;
    r.run(60);
    CHECK(chosen > 19.0f && r.board.setpoint == chosen && r.flash.setpoint == chosen);
  }
}

TEST(factory_board_only, "The same if only the board loses its mains") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 19.0f);
  r.run(20);
  r.set(Mode::OFF);
  r.run(20);
  r.board.power_cut();
  r.run(5);
  r.board.mains = true;
  r.run(20);
  CHECK(!r.board.on);
  on_by_hand(r);
  r.run(40);
  CHECK(r.board.on && r.board.setpoint == 19.0f && r.c->target() == 19.0f);
}

TEST(factory_early, "Turned on by hand before the ESP has decided what to restore") {
  Rig r;
  r.run(20);
  r.set(Mode::HEAT, 19.0f);
  r.run(20);
  r.power_cut(5);
  r.run(0.4);
  r.hand(KEY_POWER);
  r.run(0.5);
  r.hand(KEY_OK);
  r.run(0.5);
  r.hand(KEY_MANUAL);
  r.run(40);
  CHECK(r.board.on && r.board.setpoint == 19.0f && r.flash.setpoint == 19.0f);
}

TEST(factory_touched, "Turned on by hand after a power cut, and up or down pressed: their setpoint stays") {
  for (const int times : {1, 2, 4}) {  // the first one only shows it
    for (const Key key : {KEY_UP, KEY_DOWN}) {
      for (const double wait : {0.3, 5.0, 12.0}) {
        for (const double crash : {0.0, 0.3, 2.0, 5.0}) {  // seconds later; 0: it does not
          Rig r;
          cut_while_off(r);
          on_by_hand(r);
          r.run(wait);
          for (int i = 0; i < times; i++)
            r.hand(key);
          const float chosen = r.board.setpoint;
          CHECK(chosen == 22.0f + (key == KEY_UP ? 0.5f : -0.5f) * (times - 1));
          if (crash > 0) {
            r.run(crash);
            r.crash(2);
          }
          r.run(60);
          CHECK(r.board.on && r.board.setpoint == chosen && r.c->target() == chosen);
          CHECK(r.flash.setpoint == chosen && !r.flash.setpoint_lost);
        }
      }
    }
  }
}

TEST(factory_restart, "Turning it on restarts the ESP, with the factory setpoint: the last one is still put back") {
  for (const int crashes : {1, 2}) {
    Rig r;
    cut_while_off(r);
    r.crash_on_relay(crashes);
    on_by_hand(r);
    r.run(10);
    if (!r.board.manual)
      r.hand(KEY_MANUAL);
    r.run(60);
    CHECK(r.crashes == 2 && r.board.on && r.board.manual);  // the power cut counts as one
    CHECK(r.board.setpoint == 19.0f && r.flash.setpoint == 19.0f);
  }
  // And if it restarts halfway.
  for (double t = 0; t < 8; t += 0.3) {
    Rig r;
    cut_while_off(r);
    on_by_hand(r);
    CHECK(r.run_until(30, [&r] { return r.c->goal_active(); }));
    r.run(t);
    r.crash(3);
    r.run(60);
    CHECK(r.board.on && r.board.setpoint == 19.0f && r.flash.setpoint == 19.0f && !r.flash.setpoint_lost);
  }
}

TEST(factory_off, "Turned off while the last setpoint is put back: it stays off, and the setpoint waits") {
  int halfway = 0;
  for (const bool by_hand : {true, false}) {
    for (double t = 14.6; t < 22; t += 0.05) {  // from just before it starts until it is done
      Rig r;
      cut_while_off(r);
      on_by_hand(r);
      r.run(t);
      halfway += r.c->goal_active();
      if (by_hand)
        r.hand(KEY_POWER);
      else
        r.set(Mode::OFF);
      r.run(by_hand ? 0 : 1);
      CHECK(!r.board.on);
      CHECK(!r.run_until(40, [&r] { return r.board.on; }));
      CHECK(r.flash.mode == Mode::OFF && r.flash.setpoint == 19.0f);
      on_by_hand(r);
      r.run(40);
      CHECK(r.board.on && r.board.manual && r.board.setpoint == 19.0f && r.flash.setpoint == 19.0f);
    }
  }
  CHECK(halfway > 150);
}

TEST(factory_changed, "Raised by hand while the last setpoint is put back: the hand wins") {
  int raised = 0;
  for (const int times : {1, 3}) {
    for (double t = 0.1; t < 5; t += 0.1) {
      Rig r;
      cut_while_off(r);
      on_by_hand(r);
      CHECK(r.run_until(30, [&r] { return r.c->goal_active(); }));
      r.run(t);
      if (std::count(r.board.esp, r.board.esp + KEY_COUNT, true) != 0)
        continue;  // both keys at once are one press
      const float from = r.board.setpoint;
      r.hand(KEY_UP);
      if (r.board.setpoint <= from || !r.logged("changed on the panel"))
        continue;  // that press only showed it, or the ESP was already going down again
      raised++;
      for (int i = 1; i < times; i++)
        r.hand(KEY_UP);
      const float chosen = r.board.setpoint;
      CHECK(chosen == from + 0.5f * times);
      r.run(60);
      CHECK(r.board.on && r.board.setpoint == chosen && r.flash.setpoint == chosen && !r.flash.setpoint_lost);
    }
  }
  CHECK(raised > 20);
}

TEST(factory_start_touched, "Up pressed by hand while the ESP restarts, with the factory setpoint: it stays") {
  for (const double down : {0.5, 1.0, 1.5}) {
    Rig r;
    cut_while_off(r);
    on_by_hand(r);
    r.run(3);
    r.crash(down);
    r.run(0.1);
    r.hand(KEY_UP);
    r.hand(KEY_UP);
    CHECK(!r.c && r.flash.setpoint_lost);  // nobody has seen it
    r.run(60);
    CHECK(r.board.on && r.board.setpoint == 22.5f && r.flash.setpoint == 22.5f);
  }
}

TEST(factory_orders, "Orders after a power cut, and then manual by hand or from Home Assistant") {
  Rig r;  // off, when it is off
  cut_while_off(r);
  r.set(Mode::OFF);
  r.run(20);
  on_by_hand(r);
  r.run(40);
  CHECK(r.board.setpoint == 19.0f);

  Rig p;  // program
  cut_while_off(p);
  p.set(Mode::AUTO);
  p.run(20);
  CHECK(p.board.on && !p.board.manual && p.flash.setpoint_lost);
  p.hand(KEY_MANUAL);
  p.run(40);
  CHECK(p.board.manual && p.board.setpoint == 19.0f);

  Rig q;  // turned on by hand and, before the ESP puts it back, manual from Home Assistant
  cut_while_off(q);
  on_by_hand(q);
  q.run(3);
  q.set(Mode::HEAT);
  CHECK(q.c->target() == 19.0f);
  q.run(20);
  CHECK(q.board.setpoint == 19.0f && !q.flash.setpoint_lost);

  Rig h;  // the same, but it had been turned off halfway to the last setpoint
  cut_while_off(h);
  on_by_hand(h);
  CHECK(h.run_until(30, [&h] { return h.board.setpoint == 20.5f && !h.board.esp[KEY_DOWN]; }));
  h.hand(KEY_POWER);
  h.run(5);
  on_by_hand(h);
  h.run(3);
  CHECK(h.board.on && h.board.setpoint == 20.5f);
  h.set(Mode::HEAT);
  CHECK(h.c->target() == 19.0f);
  h.run(20);
  CHECK(h.board.setpoint == 19.0f && h.flash.setpoint == 19.0f);

  Rig o;  // off with a setpoint, as mains comes back
  o.run(20);
  o.set(Mode::HEAT, 19.0f);
  o.run(20);
  o.power_cut(5);
  o.run(0.5);
  o.set(Mode::OFF, 17.0f);
  o.run(20);
  CHECK(!o.board.on);
  on_by_hand(o);
  o.run(40);
  CHECK(o.board.on && o.board.setpoint == 17.0f);
}

TEST(factory_kept, "Nothing to put back: restore disabled, or no setpoint known") {
  for (const bool restore : {true, false}) {
    Rig r(false);
    r.restore = restore;
    if (!restore)
      r.flash.setpoint = 19, r.flash.setpoint_lost = true;  // as it was when it was enabled
    r.board.power_cut();
    r.board.mains = true;
    r.start(true);
    r.run(20);
    on_by_hand(r);
    r.run(40);
    CHECK(r.board.on && r.board.setpoint == 22.0f && r.c->target() == 22.0f);
    CHECK(r.flash.setpoint == 22.0f && !r.flash.setpoint_lost);
  }
}

TEST(factory_give_up, "The last setpoint cannot be put back: given up, not tried forever") {
  Rig r;
  cut_while_off(r);
  on_by_hand(r);
  r.board.dead_keys = true;
  r.run(120);
  CHECK(!r.c->goal_active() && r.logged("Could not reach the goal"));
  r.run(10);
  const int presses = r.presses;
  r.run(300);
  CHECK(r.presses == presses);
  r.board.dead_keys = false;
  r.hand(KEY_POWER);
  r.run(20);
  on_by_hand(r);  // someone is there: another try
  r.run(60);
  CHECK(r.board.on && r.board.setpoint == 19.0f);
}

TEST(only_setpoint, "The setpoint alone, with the radiator off: it stays off, and that is the one used later") {
  for (const bool restore : {true, false}) {
    for (const int then : {0, 1, 2, 3, 4}) {
      Rig r(false);
      r.restore = restore;
      r.start(true);
      r.run(20);
      r.set(Mode::HEAT, 20.0f);
      r.run(20);
      r.set(Mode::OFF);
      if (then != 4)  // 4: while it is being turned off
        r.run(20);
      const int presses = r.presses;
      r.set_only(18.0f);
      CHECK(r.c->mode() == Mode::OFF && r.c->target() == 18.0f);
      r.run(60);
      CHECK(!r.board.on && (then == 4 || r.presses == presses) && r.c->target() == 18.0f && r.flash.setpoint == 18.0f);
      if (then == 1)
        r.crash(), r.run(30);
      if (then == 2)
        r.power_cut(5), r.run(40);
      CHECK(!r.board.on && r.c->target() == 18.0f);
      if (then == 3)
        r.set(Mode::HEAT);
      else
        on_by_hand(r);
      r.run(60);
      CHECK(r.board.on && r.board.manual);
      // Without restore, after a power cut the board is left as it is.
      CHECK(r.board.setpoint == (then == 2 && !restore ? 22.0f : 18.0f) && r.c->target() == r.board.setpoint);
      CHECK(!r.flash.setpoint_lost && !r.c->goal_active());
    }
  }
}

TEST(only_setpoint_on, "The setpoint alone, with the radiator on or being turned on: it is obeyed at once") {
  for (const bool program : {false, true}) {
    for (const double wait : {0.05, 1.0, 30.0}) {
      Rig r;
      r.run(20);
      r.set(program ? Mode::AUTO : Mode::HEAT);
      r.run(wait);
      r.set_only(18.0f);
      CHECK(r.c->mode() == Mode::HEAT && r.c->target() == 18.0f);
      r.run(30);
      CHECK(r.board.on && r.board.manual && r.board.setpoint == 18.0f && !r.flash.setpoint_lost);
    }
  }
  // As mains comes back, on its way to the last mode.
  for (const Mode before : {Mode::HEAT, Mode::AUTO, Mode::OFF}) {
    const bool on = before != Mode::OFF;
    Rig r;
    r.run(20);
    r.set(Mode::HEAT, 20.0f);
    r.run(20);
    r.set(before);
    r.run(20);
    r.power_cut(5);
    r.run(1);
    r.set_only(18.0f);
    r.run(60);
    CHECK(r.board.on == on && r.c->target() == 18.0f && (!on || (r.board.manual && r.board.setpoint == 18.0f)));
  }
}

// As seen once on a radiator: given up after 0.9 s and one press, with the setpoint not set.
TEST(clock_jump, "The clock jumps, or is misread once, at any moment of an order: it is obeyed") {
  for (const Ms off : {90000, 268435, 100000000}) {
    for (int frames = 0; frames < 120; frames++) {
      for (const int kind : {0, 1, 2}) {
        Rig r;
        r.board.room = 17.5f;
        r.run(200);
        r.set(Mode::HEAT, 20.0f);
        for (int i = 0; i < frames; i++)
          r.frame();
        if (kind == 0)
          r.clock_off = off;
        else
          r.glitch = kind == 1 ? off : -off;
        r.run(30);
        if (!r.board.on || r.board.setpoint != 20.0f || r.c->goal_active() || !r.logged("The clock went from")) {
          std::printf("    kind %d, %lld ms, after %d frames\n", kind, (long long) off, frames);
          CHECK(false);
          return;
        }
      }
    }
  }
  // Misread as a key is pressed: that press takes longer, and nothing else.
  {
    Rig r;
    r.run(200);
    r.press_glitch = 100000000;
    r.set(Mode::HEAT, 20.0f);
    r.run(40);
    CHECK(r.board.on && r.board.setpoint == 20.0f && !r.c->goal_active());
  }
  // Misread as the order arrives.
  for (const Ms off : {-90001, -150000, 90000}) {
    Rig r;
    r.run(200);
    const float sp = 20.0f;
    const Mode m = Mode::HEAT;
    r.c->set(&m, &sp, r.now() + off);
    r.run(30);
    CHECK(r.board.on && r.board.setpoint == 20.0f && !r.c->goal_active() && r.logged("The clock went from"));
  }
}

TEST(give_up_time, "Given up after 90 s, not before, and no clock warnings on the way") {
  Rig r;
  r.run(20);
  r.blind = true;  // no key is pressed without seeing the panel
  r.set(Mode::HEAT, 20.0f);
  r.run(89);
  CHECK(r.c->goal_active());
  r.run(3);
  CHECK(!r.c->goal_active() && r.logged("Could not reach the goal") && !r.logged("The clock went from"));

  // A wrong time on the way does not make it wait for longer.
  r.set(Mode::HEAT, 21.0f);
  r.run(10);
  r.glitch = -100000000;
  r.run(83);
  CHECK(!r.c->goal_active());
}

// Without Home Assistant: hands, power cuts and restarts of the ESP. Whether it is on, and the
// setpoint in manual, are what the last hand left.
TEST(only_hands, "Hands, power cuts and restarts, without orders: always as the last hand left it") {
  for (unsigned seed = first_seed; seed < first_seed + seeds; seed++) {
    std::mt19937 rnd(seed);
    const auto pick = [&rnd](int n) { return (int) (rnd() % n); };
    const int before = failures;
    Rig r;
    r.board.room = 15 + pick(16) * 0.5f;
    r.run(20);
    float chosen = 15.0f + pick(20) * 0.5f;
    r.set(Mode::HEAT, chosen);
    r.run(30);
    for (int i = 0; i < 14 && failures == before; i++) {
      const bool busy = !r.c || r.c->goal_active();
      switch (pick(7)) {
        case 0: case 1:
          if (r.board.on)
            r.hand(KEY_POWER);
          else
            on_by_hand(r);
          break;
        case 2: case 3:
          if (!r.board.on || !r.board.manual || busy)
            break;
          for (int n = 1 + pick(4), key = pick(2) ? KEY_UP : KEY_DOWN; n > 0; n--)
            r.hand((Key) key);
          chosen = r.board.setpoint;
          CHECK(r.run_until(10, [&r] { return r.c != nullptr; }));
          r.run(4);  // the ESP has to see it, too
          break;
        case 4: {
          r.run(4);  // everything is saved
          const bool was_on = r.board.on;
          r.power_cut(1 + pick(5));
          r.run(30);
          CHECK(r.board.on == was_on);
          break;
        }
        case 5:
          r.run(pick(2) ? 0.3 : 4);
          r.crash(1 + pick(4));
          break;
        case 6:
          r.crash_on_relay(pick(2));
          break;
      }
      const bool is_on = r.board.on;
      r.run(pick(3) == 0 ? 1 + pick(20) : 45);
      CHECK(r.board.on == is_on && !r.board.first);
      if (r.run_until(5, [&r] { return r.c != nullptr; }) && pick(2)) {
        r.run(45);
        CHECK(!r.board.on || !r.board.manual || r.board.setpoint == chosen);
        CHECK(!r.board.on || !r.board.manual || r.c->target() == chosen);
        CHECK(r.flash.setpoint == chosen && !r.c->goal_active());
      }
    }
    if (failures != before) {
      std::printf("  seed %u\n", seed);
      break;
    }
  }
}

// Without arguments, every test; with a word, only those with it in the name, and their log. With
// two numbers after it, the first seed and how many (the log, if it is only one).
int main(int argc, char **argv) {
  if (argc == 4)
    first_seed = std::strtoul(argv[2], nullptr, 10), seeds = std::strtoul(argv[3], nullptr, 10);
  verbose = argc == 2 || seeds == 1;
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
