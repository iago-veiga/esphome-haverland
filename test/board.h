// A simulated panel for the tests. It behaves as described in docs/panel-protocol.md: what each
// key does, how long the setpoint stays on the display, what a power cut resets.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>

#include "controller.h"

using namespace marsan;

struct Board {
  bool mains = true, on = false, light = true, manual = true, menu = false, first = false, relay = false;
  bool never_started = false;  // since the last power cut: the first I/O shows Pr:Hd
  bool dead_keys = false;
  float setpoint = 22, room = 18;
  double blank_on = 0;  // seconds without digits after turning on
  int64_t us = 0, setpoint_until = 0, blank_until = 0;
  bool esp[KEY_COUNT] = {}, hand[KEY_COUNT] = {}, was[KEY_COUNT] = {};
  int64_t since[KEY_COUNT] = {}, repeat_at[KEY_COUNT] = {};
  std::function<void()> on_relay_close;

  // The clock of the test has been moved (it starts again with the ESP).
  void move_clock(int64_t by) {
    setpoint_until += by, blank_until += by;
    for (int k = 0; k < KEY_COUNT; k++)
      since[k] += since[k] < INT64_MAX / 4 ? by : 0, repeat_at[k] += by;
  }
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
        first = never_started = false, on = true, manual = false, blank_until = us + (int64_t) (blank_on * 1e6);
      return;
    }
    if (!on) {
      if (k == KEY_POWER)
        (never_started ? first : on) = true, light = true, blank_until = us + (int64_t) (blank_on * 1e6);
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
      if (down && k == KEY_PROG && us - since[k] >= 2000000 && on && !menu && !dead_keys)
        menu = true, since[k] = INT64_MAX / 2;
      was[k] = down;
    }
    // Hysteresis: setpoint ± 0.5 °C. In program mode it always calls for heat here.
    const bool heat = mains && on && !menu && (!manual || room <= setpoint - 0.5f || (relay && room < setpoint + 0.5f));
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
      f.dig[0] = a, f.dig[1] = b, f.dig[2] = c, f.dig[3] |= d;
    };
    if (first) {  // Pr:Hd, blinking as a whole
      if ((us / 500000) % 2 == 0)
        text4(0x73, 0x50, 0x76, 0x5E), f.d5 = D5_COLON;
      return f;
    }
    f.d5 = D5_DOT;
    if (!on)
      return f;
    if (relay && (us / 200000) % 2 == 0)  // the heat dot blinks, also with the light off
      f.dig[3] = D4_HEAT;
    f.status = manual ? ST_MANUAL : ST_COMFORT;
    if (menu) {
      f.status |= ST_PROG;
      text4(0x76, 0x5C, 0x50, 0x77);  // HorA
      return f;
    }
    if (!light || us < blank_until) {
      f.d5 = 0;
      return f;
    }
    const bool sp = manual && us < setpoint_until;
    const int t = (int) std::lround((sp ? setpoint : room) * 10);
    text4(t >= 100 ? SEG[t / 100] : 0, SEG[t / 10 % 10] | SEG_DP, SEG[t % 10], sp ? 0 : 0x61);
    return f;
  }
};
