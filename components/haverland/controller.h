// What the component decides: which state the panel is in, and which key to press next to reach
// what Home Assistant (or the restore after a power cut) asked for.
//
// Plain C++17, no Arduino, ESP-IDF or ESPHome dependency, like marsan.h: the same code runs in
// the ESPHome component and on a PC against a simulated panel (test/test_controller.cpp).
// Everything that touches the outside world (keys, flash, log, entities) goes through Host.
//
// To change mode or setpoint a goal is set and tick() takes one step at a time (one key press),
// checking the result on the display before the next one. It never presses blindly, and the
// panel keeps working by hand: what someone does there wins over a goal still on its way.
#pragma once
#include <cmath>
#include <cstdint>
#include <string>

#include "marsan.h"

namespace marsan {

// Milliseconds since the ESP started. 64 bits: a 32-bit count wraps, and its signed differences
// turn negative after 25 days without a key press (a summer with the radiator off).
using Ms = int64_t;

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

// Same values as climate::ClimateMode: they are saved in flash.
enum class Mode : uint8_t { OFF = 0, HEAT = 3, AUTO = 6 };
const char *mode_name(Mode m);

// Same order as KEYS in climate.py.
enum Key : uint8_t { KEY_OK, KEY_UP, KEY_PROG, KEY_DOWN, KEY_MANUAL, KEY_LEFT, KEY_POWER, KEY_COUNT };
const char *key_name(Key key);

constexpr float MIN_SETPOINT = 5.0f;   // measured on the panel
constexpr float MAX_SETPOINT = 32.0f;  // measured on the panel

// What survives a restart of the ESP.
struct Saved {
  Mode mode{Mode::OFF};
  float setpoint{NAN};
  bool light{true};  // the display light should be on
  bool peek{false};  // peek at the temperature while the light is off
  // 0: no goal in progress. If the ESP restarts halfway, the goal is taken up again; this counts
  // the attempts.
  uint8_t goal_tries{0};
  // The board has another setpoint, and the one that counts is still the one above: it is at its
  // factory setpoint, after a power cut, or this one was asked for without turning the radiator on.
  bool setpoint_lost{false};

  bool operator==(const Saved &o) const {
    const bool same_setpoint = this->setpoint == o.setpoint || (std::isnan(this->setpoint) && std::isnan(o.setpoint));
    return same_setpoint && this->mode == o.mode && this->light == o.light && this->peek == o.peek &&
           this->goal_tries == o.goal_tries && this->setpoint_lost == o.setpoint_lost;
  }
};
// The goal could not be reached: mode and setpoint are what was asked for, not what the panel
// shows, until someone changes the panel or a new goal arrives.
constexpr uint8_t GOAL_GIVEN_UP = 255;

enum class LogLevel : uint8_t { WARN, INFO, DEBUG };

// The outside world, implemented by the component and by the tests.
class Host {
 public:
  virtual Ms key_down(Key key, uint32_t ms) = 0;  // press it, to be released after ms; returns when
  virtual void key_up(Key key) = 0;
  virtual void save(const Saved &saved) = 0;  // may take a while to reach the flash
  virtual bool sync() = 0;                    // to the flash, now; false if it could not
  virtual void changed() = 0;                 // something to publish
  virtual void log(LogLevel level, const char *msg) = 0;

 protected:
  ~Host() = default;
};

class Controller {
 public:
  explicit Controller(Host *host) : host_(host) {}

  // Configuration, before begin().
  void set_restore_after_power_loss(bool restore) { this->restore_after_power_loss_ = restore; }
  // The panel only shows the room temperature while the radiator is on. After this long
  // without a reading the value is dropped (unknown) instead of going stale. 0 = never.
  void set_temperature_timeout(uint32_t ms) { this->temperature_timeout_ms_ = ms; }
  // With the light off, turn it on this often for a moment to read the temperature. 0 = never.
  void set_temperature_peek_interval(uint32_t ms) { this->peek_interval_ms_ = ms; }

  bool restore_after_power_loss() const { return this->restore_after_power_loss_; }
  uint32_t temperature_timeout() const { return this->temperature_timeout_ms_; }
  uint32_t temperature_peek_interval() const { return this->peek_interval_ms_; }

  // power_on: the ESP starts because it was without power. As it is fed from the radiator, the
  // board was too. After a crash, a watchdog or an update, the board has kept running.
  void begin(const Saved &saved, bool power_on) {
    this->saved_ = this->written_ = saved;
    if ((power_on && !this->restore_after_power_loss_) || std::isnan(saved.setpoint))
      this->saved_.setpoint_lost = false;  // nothing to put back
    this->power_lost_ = power_on;
  }

  // A frame read from the panel, in order, and when it was read.
  void feed(const Frame &f, Ms at);
  // Some frames were lost after the last one fed: it does not say what the panel shows now.
  void missed_frames() { this->missed_ = true; }
  // After feeding the frames read since the last call, or with none. scanning: the display is
  // being refreshed. If it is not, dead: nothing has said since then that the board has mains.
  void tick(Ms now, bool scanning, bool dead = true);

  // Requests. set: null what the caller did not ask for. The setpoint alone does not turn the radiator
  // on: it is kept for when it is.
  void set(const Mode *mode, const float *setpoint, Ms now);
  void set_light(bool on, Ms now);
  void set_peek(bool on, Ms now);
  void press_key(Key key, uint32_t ms);
  void set_trace(bool on) { this->trace_ = on; }

  // State
  Panel panel() const { return this->panel_; }
  const char *panel_name() const;
  Mode mode() const { return this->goal_active_ ? this->goal_mode_ : this->observed_mode_(); }
  bool is_on() const { return this->observed_mode_() != Mode::OFF; }
  float target() const;
  float temperature() const { return this->temperature_; }
  bool relay() const { return this->relay_; }
  bool demand() const { return this->demand_; }
  const std::string &display_text() const { return this->display_text_; }
  const Saved &saved() const { return this->saved_; }
  bool goal_active() const { return this->goal_active_; }

 protected:
  void on_stable_frame_(Ms now);
  void on_hand_(Panel prev, bool setpoint_touched, Ms since, Ms now);
  void on_goal_change_(Panel prev, float prev_setpoint, Ms since, Ms now);
  void scan_back_(Ms now);
  Panel classify_(const Frame &f) const;
  Mode observed_mode_() const;
  bool stays_off_() const;
  bool caused_by_esp_(Panel prev, float prev_setpoint, Ms now);
  bool reading_is_current_(Ms now) const;
  Ms since_last_tick_(Ms now);
  void step_(Ms now);
  void decide_after_start_(Ms now);
  void start_goal_(Mode mode, float setpoint, Ms now, uint8_t tries = 1);
  void finish_goal_(const char *why, Ms now, uint8_t tries = 0);
  bool step_light_(Ms now);
  void press_(Key key, uint32_t ms = 150);
  void press_for_goal_(Key key, Ms now, uint32_t ms = 150);
  bool given_up_() const { return this->saved_.goal_tries == GOAL_GIVEN_UP; }
  void lose_setpoint_(Ms now);
  void keep_setpoint_(Ms now);
  bool adopt_panel_();
  void remember_panel_(Ms now);
  void store_(Ms now, Ms delay);
  bool sync_(Ms now);
  void log_(LogLevel level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

  static constexpr Ms FRESH_MS = 100;  // older than this, a reading does not say what the panel shows

  Host *host_;

  // Configuration
  bool restore_after_power_loss_{true};
  uint32_t temperature_timeout_ms_{600000};
  uint32_t peek_interval_ms_{0};

  // Observed state
  Tracker tracker_;
  Frame frame_;
  bool trace_{false};
  bool fresh_frames_{false};  // frames fed since the last tick
  Ms reading_ms_{0};          // when the last frame was read
  bool missed_{false};        // and some have been lost since then
  Ms settled_ms_{0};          // the last frame that showed the stable state
  Panel panel_{Panel::UNKNOWN};  // the last one known
  bool panel_known_{false};      // it is what the last stable frame shows
  Ms unknown_ms_{0};             // since when it is not
  Ms turned_on_ms_{0};
  Mode last_on_mode_{Mode::HEAT};
  float temperature_{NAN};
  Ms temperature_ms_{0};           // when the panel last showed the temperature
  bool shows_temperature_{false};  // the stable frame shows the temperature
  float setpoint_{NAN};            // manual-mode setpoint, the last one seen on the display
  bool setpoint_shown_{false};     // the display is showing the setpoint right now
  bool relay_{false};
  bool demand_{false};
  uint8_t dot_frames_{0};  // frames in a row with the heat-demand dot
  Ms demand_ms_{0};        // last time the dot was seen on
  std::string display_text_;
  Ms started_ms_{-1};  // first tick
  Ms last_tick_ms_{-1};
  bool no_power_{true};
  Ms power_back_ms_{0};
  bool starting_{false};    // the scan is back: decide whether there is something to restore
  bool power_lost_{false};  // the board has been without mains since the last decision
  bool had_scan_{false};    // since the ESP started
  bool dead_{true};         // while there was no scan, nothing said that the board had mains
  bool goal_cut_{false};    // the goal in progress is from before the scan was lost

  // Pending goal (from Home Assistant or after a power cut)
  bool goal_active_{false};
  Mode goal_mode_{Mode::OFF};
  float goal_setpoint_{NAN};
  Ms goal_ms_{0};           // when it was asked for: what was read or done before does not count
  // How long it has been in progress, added up tick by tick: given up when it is too long. Not a time
  // to compare with the clock, which may jump (since_last_tick_()).
  Ms goal_elapsed_ms_{0};
  uint16_t goal_presses_{0};
  uint8_t goal_frames_{0};  // frames read since the goal was set, up to those of a stable reading
  uint8_t goal_saves_{0};   // times it has been written to the flash before a key press
  bool goal_seen_on_{false};   // the radiator has been on since the goal was set
  bool goal_light_off_{false};  // someone has turned the light off since then
  bool power_pending_{false};  // the ESP has pressed I/O and the panel has not changed yet
  uint8_t on_frames_{0};       // frames in a row that show the radiator on
  Ms on_ms_{0};                // when the last of them was read
  Ms on_since_ms_{0};          // and the first one
  Ms next_action_ms_{0};
  bool key_down_{false};
  Key key_{KEY_OK};
  Ms release_ms_{0};

  Saved saved_;
  Saved written_;       // the last one written to the flash
  bool dirty_{false};   // another one has been handed over since then
  Ms sync_ms_{0};       // when to write it to the flash; 0 = nothing to write

  // Display light. The wanted state (saved_.light) follows the switch and the hand: if someone
  // turns the light on or off on the panel, that becomes the wanted state. After its own
  // presses (a goal, a peek) the ESP puts the light back as wanted.
  bool effect_pending_{false};  // the panel has not changed yet after the last press of the ESP
  bool auto_press_{false};      // the key being pressed was pressed by the ESP itself
  Ms auto_release_ms_{0};       // when the ESP last released a key of its own
  Ms hand_ms_{0};              // when someone last used the panel by hand
  uint8_t light_tries_{0};     // presses without the light changing; gives up at 3
  uint8_t setpoint_tries_{0};  // presses of up to read an unknown setpoint; gives up at 3
  bool peek_active_{false};    // light turned on to read the temperature
  Ms peek_started_ms_{0};
  Ms peek_last_ms_{0};  // when the last peek started (or would have)
};

}  // namespace marsan
