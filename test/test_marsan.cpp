// Decoder tests on a PC: `make test` from the repository root.
// The frames in test/fixtures come from real captures (captures/) via frames_from_sr.py.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "marsan.h"

using namespace marsan;

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static const PinMap PINS;  // default wiring, the one used to generate the fixtures

struct Run {
  std::vector<std::string> texts;  // text of each stable state, in order
  Frame last;
  uint64_t blink = 0;
  int frames = 0, discarded = 0;
};

static Run play(const std::string &name) {
  Run r;
  std::ifstream in("test/fixtures/" + name + ".txt");
  if (!in) {
    std::printf("  FAIL cannot open test/fixtures/%s.txt\n", name.c_str());
    failures++;
    return r;
  }
  Tracker t;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream s(line);
    uint32_t a[5], b[5];
    for (auto &x : a) s >> std::hex >> x;
    for (auto &x : b) s >> std::hex >> x;
    r.frames++;
    Frame f;
    if (!assemble(PINS, a, b, f)) {
      r.discarded++;
      continue;
    }
    if (t.feed(f)) {
      std::string tx = text(t.stable());
      if (r.texts.empty() || r.texts.back() != tx) r.texts.push_back(tx);
    }
  }
  r.last = t.stable();
  r.blink = t.blinkMask();
  std::printf("  %-22s %3d frames, %d dropped, final: %s\n", name.c_str(), r.frames,
              r.discarded, describe(r.last, r.blink).c_str());
  return r;
}

static void captures() {
  std::printf("Real captures\n");

  // Standby: digits off; in the D5 slot only Y3 (the dot).
  Run r = play("display-standby");
  CHECK(r.discarded == 0);
  CHECK(r.texts == std::vector<std::string>{"    "});
  CHECK(r.last.d5 == D5_DOT);

  // 21.5 → 21.0 after ~4.2 s. Y8 was not captured: no decimal point.
  r = play("display-temp-change");
  CHECK(r.discarded == 0);
  CHECK((r.texts == std::vector<std::string>{"215°", "210°"}));
  CHECK(r.blink == 0);

  r = play("display-temp");
  CHECK((r.texts == std::vector<std::string>{"210°"}));

  // Clock menu entry (this capture settled a = Y1 and d = Y4).
  r = play("display-clock-menu");
  CHECK((r.texts == std::vector<std::string>{"HorA"}));

  // Clock with a blinking colon. Y1 (segment a) was not captured: the "0"s show as "U".
  r = play("display-clock-colon");
  CHECK(r.discarded == 0);
  CHECK(text(r.last) == "UU:UU");
  CHECK(Frame::unpack(r.blink).d5 == 0x02);  // only Y2: the capture lacks Y1

  // Decimal point on the second digit: "1." = b, c and dp.
  r = play("display-decimal-point");
  CHECK(r.last.dig[1] == (SEG_B | SEG_C | SEG_DP));

  // Status LEDs (active low), with D1 only.
  r = play("led-eco");
  CHECK(r.last.status == ST_ECO);
  r = play("led-comfort");
  CHECK(r.last.status == ST_COMFORT);
  r = play("led-manual-2");
  CHECK(r.last.status == 0);

  r = play("led-green");
  CHECK(r.discarded == 0);
  r = play("led-manual");
  CHECK(r.discarded == 0);
}

static void units() {
  std::printf("Synthetic cases\n");
  float t = 0;

  Frame f;
  f.dig[0] = 0x5B;           // 2
  f.dig[1] = 0x06 | SEG_DP;  // 1.
  f.dig[2] = 0x6D;           // 5
  f.dig[3] = 0x61;           // °
  CHECK(text(f) == "21.5°");
  CHECK(temperature(f, t) && std::fabs(t - 21.5f) < 1e-4);

  f.dig[0] = 0x00;           // off
  f.dig[1] = 0x66 | SEG_DP;  // 4.
  f.dig[2] = 0x3F;           // 0
  CHECK(text(f) == " 4.0°");
  CHECK(temperature(f, t) && std::fabs(t - 4.0f) < 1e-4);

  f.dig[3] = 0x76;  // H: no longer a temperature
  CHECK(!temperature(f, t));

  // Setpoint: same without the °.
  f.dig[0] = 0x5B;           // 2
  f.dig[1] = 0x5B | SEG_DP;  // 2.
  f.dig[2] = 0x3F;           // 0
  f.dig[3] = 0x00;
  CHECK(setpoint(f, t) && std::fabs(t - 22.0f) < 1e-4);
  CHECK(!temperature(f, t));
  f.dig[3] = D4_HEAT;  // with the heat-demand dot it is still a setpoint
  CHECK(setpoint(f, t));

  // Blank display: standby keeps the dot, display-off does not.
  Frame z;
  z.d5 = D5_DOT;
  CHECK(blank(z) && describe(z, 0).find("standby") != std::string::npos);
  z.d5 = 0;
  CHECK(describe(z, 0).find("display off") != std::string::npos);

  // Setpoint stepping every 0.5 s between x.5 and x.0 is not a blink (it produced false "8"s).
  Tracker te;
  Frame v5 = f, v0 = f;
  v5.dig[3] = v0.dig[3] = 0;
  v5.dig[2] = 0x6D;  // 5
  v0.dig[2] = 0x3F;  // 0
  for (int i = 0; i < 240; i++) {
    te.feed((i / 40) % 2 ? v0 : v5);
    CHECK(te.blinkMask() == 0);
  }
  CHECK(text(te.stable()) == "22.5 " || text(te.stable()) == "22.0 ");

  // Different readings inside a slot: frame dropped.
  uint32_t a[5] = {0, 0, 0, 0, 0}, b[5] = {0, 0, 0, 0, 0};
  b[SLOT_D3] = 1u << PINS.y[0];
  Frame g;
  CHECK(!assemble(PINS, a, b, g));
  a[SLOT_D3] = b[SLOT_D3];
  CHECK(assemble(PINS, a, b, g) && g.dig[2] == SEG_A);

  // A GPIO outside the panel wiring does not count.
  b[SLOT_D1] = 1u << 21;
  CHECK(assemble(PINS, a, b, g));

  // Custom wiring: Y1 moved to GPIO 21.
  PinMap custom;
  custom.y[0] = 21;
  CHECK(assemble(custom, b, b, g) && g.dig[0] == SEG_A);
  CHECK(custom.inputMask() >> 21 & 1);
  CHECK(!(custom.inputMask() >> 4 & 1));

  // Filter: a 3-frame change does not get through; an 8-frame one does.
  Tracker tr;
  Frame base;
  base.dig[0] = 0x3F;
  for (int i = 0; i < 20; i++) tr.feed(base);
  Frame glitch = base;
  glitch.dig[0] = 0x06;
  for (int i = 0; i < 3; i++) tr.feed(glitch);
  for (int i = 0; i < 20; i++) tr.feed(base);
  CHECK(tr.stable() == base);
  Frame other = base;
  other.dig[0] = 0x5B;
  for (int i = 0; i < 8; i++) tr.feed(other);
  CHECK(tr.stable() == other);

  // Eco LED toggling every 32 frames (0.4 s), as in the frost-protection plan: a blink, not
  // a state.
  Tracker tb;
  Frame on = base, off = base;
  on.status = ST_ECO;
  for (int i = 0; i < 200; i++) tb.feed((i / 32) % 2 ? on : off);
  CHECK(Frame::unpack(tb.blinkMask()).status == ST_ECO);
  CHECK(tb.stable().status == ST_ECO);  // what blinks is reported as lit
  // Stops blinking: back to normal once the window has passed.
  for (int i = 0; i < Tracker::BLINK_FRAMES + 10; i++) tb.feed(off);
  CHECK(tb.blinkMask() == 0);
  CHECK(tb.stable().status == 0);
  // Or it stays lit: at no point is it reported as off.
  Tracker tl;
  for (int i = 0; i < 200; i++) tl.feed((i / 32) % 2 ? on : off);
  for (int i = 0; i < Tracker::BLINK_FRAMES + 10; i++) {
    tl.feed(on);
    CHECK(tl.stable().status == ST_ECO);
  }
  CHECK(tl.blinkMask() == 0);

  // From the clock, with its colon blinking, to the temperature: the texts are not mixed.
  Frame clock, temp;
  clock.dig[0] = clock.dig[1] = 0x5B;  // 22:22
  clock.dig[2] = clock.dig[3] = 0x5B;
  temp.dig[0] = 0x06, temp.dig[1] = 0x7D | SEG_DP, temp.dig[2] = 0x6D, temp.dig[3] = 0x61;  // 16.5°
  Tracker tc;
  for (int i = 0; i < 300; i++) {
    clock.d5 = (i / 40) % 2 ? D5_COLON : 0;
    tc.feed(clock);
  }
  CHECK(text(tc.stable()) == "22:22");
  CHECK(Frame::unpack(tc.blinkMask()).d5 == D5_COLON);
  for (int i = 0; i < 300; i++) {
    tc.feed(temp);
    const std::string t = text(tc.stable());
    CHECK(t == "16.5°" || (i < Tracker::STABLE_FRAMES && t == "22:22"));
  }
  CHECK(tc.blinkMask() == 0);

  // Turned on and off several times in a row: the last state counts, not a blink.
  Tracker to;
  for (int i = 0; i < 6 * 24; i++) to.feed((i / 24) % 2 ? z : temp);  // ends off
  CHECK(to.blinkMask() == 0 && blank(to.stable()));
}

int main() {
  units();
  captures();
  if (failures) {
    std::printf("%d failures\n", failures);
    return 1;
  }
  std::printf("All good\n");
  return 0;
}
