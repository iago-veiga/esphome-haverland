// Decoder for the display/LED panel of the MARSAN-05 controller board (Haverland RC-E).
//
// Plain C++17, no Arduino or ESP-IDF dependency: the same code runs in the ESPHome component,
// in the bench firmware (tools/bench) and on a PC against real logic-analyzer captures
// (test/). The firmware only samples the GPIO input register at ten instants of each scan
// frame and hands the readings to assemble().
//
// How the panel works: docs/panel-protocol.md.
#pragma once
#include <cstdint>
#include <string>

namespace marsan {

// ---- Scan timing ----
// A 12.5 ms frame starts at the rising edge of the D1 line. Five 2.5 ms slots, in this order:
// D1, D5 (LEDs), D4, D3, D2. Every 1.25 ms all lines drop to 0 for ~5 µs (mid-slot and at the
// slot boundary), so each slot is read twice, at +0.625 and +1.875 ms, and a frame is only
// accepted when both readings agree.
constexpr uint32_t FRAME_US = 12500;
constexpr uint32_t SLOT_US = 2500;
constexpr uint32_t SAMPLE_A_US = 625, SAMPLE_B_US = 1875;  // inside each slot
enum Slot { SLOT_D1 = 0, SLOT_D5 = 1, SLOT_D4 = 2, SLOT_D3 = 3, SLOT_D2 = 4 };

// ---- Wiring: which ESP32 GPIO carries each panel line ----
// All inputs must be GPIO 0..31 (they are read in one go from GPIO_IN_REG).
struct PinMap {
  uint8_t y[8] = {4, 5, 6, 7, 15, 16, 17, 18};  // segment bus Y1..Y8 (a..g, dp)
  uint8_t d1 = 8;                               // digit 1 strobe, frame sync
  uint8_t prog = 9, manual = 10, comfort = 11, eco = 12;  // status LEDs, active low
  uint8_t relay = 13;                                     // relay driver, active high

  uint32_t inputMask() const;  // bit mask of every pin above
  uint8_t yByte(uint32_t port) const;
};

// ---- Segments (bit n = Y(n+1)) ----
constexpr uint8_t SEG_A = 0x01, SEG_B = 0x02, SEG_C = 0x04, SEG_D = 0x08, SEG_E = 0x10,
                  SEG_F = 0x20, SEG_G = 0x40, SEG_DP = 0x80;

// D5 slot: what each Y line lights. The clock colon is Y1 + Y2 (always lit together).
// D5_DOT (Y3) is lit whenever the display is active, also in standby, where it is the only
// thing shown; it goes out when the user turns the display off.
constexpr uint8_t D5_COLON = 0x03, D5_DOT = 0x04, D5_P1 = 0x08, D5_P2 = 0x10, D5_P3 = 0x20,
                  D5_WEEKEND = 0x40, D5_WEEKDAYS = 0x80;

// Status LEDs (already inverted: 1 = lit).
constexpr uint8_t ST_PROG = 0x01, ST_MANUAL = 0x02, ST_COMFORT = 0x04, ST_ECO = 0x08;

// Decimal point of the 4th digit: blinks while the board is calling for heat.
constexpr uint8_t D4_HEAT = SEG_DP;

struct Frame {
  uint8_t dig[4] = {0, 0, 0, 0};  // digits left to right (D1, D2, D3, D4)
  uint8_t d5 = 0;                 // LED slot
  uint8_t status = 0;             // ST_*
  bool relay = false;

  uint64_t pack() const;
  static Frame unpack(uint64_t v);
  bool operator==(const Frame &o) const { return pack() == o.pack(); }
  bool operator!=(const Frame &o) const { return pack() != o.pack(); }
};

// Builds a frame from five port readings (index = Slot). Status LEDs and relay are not
// multiplexed; they are taken from the first reading.
Frame assemble(const PinMap &pins, const uint32_t port[5]);
// Same, from the two readings of each slot (a = +0.625 ms, b = +1.875 ms). Returns false if
// they differ on any panel pin (doubtful frame, drop it).
bool assemble(const PinMap &pins, const uint32_t a[5], const uint32_t b[5], Frame &out);

// Character shown by a digit (without the dot). "?" if unknown, " " if off.
const char *glyph(uint8_t seg);

// Display text, e.g. "21.5°", "HorA", "12:30". Includes the colon when lit.
std::string text(const Frame &f);

// Room temperature, if the display is showing it ("21.5°": digit, digit+dot, digit, °).
bool temperature(const Frame &f, float &out);
// Setpoint, if the display is showing it: same as the temperature without the ° ("22.0 ").
bool setpoint(const Frame &f, float &out);
// Blank display: standby (the D5 dot stays lit) or turned off by the user.
bool blank(const Frame &f);

// One readable line with the whole state.
std::string describe(const Frame &f, uint64_t blinkMask);

// Debounce filter: a state is accepted once it repeats for STABLE_FRAMES frames in a row.
// Bits that blink (BLINK_TOGGLES changes within BLINK_FRAMES frames, each state lasting at
// least STABLE_FRAMES so a glitch does not count) are set apart: they do not count for
// stability, are reported as lit and are flagged in blinkMask(). A change of the digits ends
// every blink.
class Tracker {
 public:
  static constexpr int STABLE_FRAMES = 8;    // 100 ms
  static constexpr int BLINK_FRAMES = 200;   // 2.5 s
  static constexpr int BLINK_TOGGLES = 4;    // two on/off cycles
  // Only dots, the D5 slot and the status LEDs may blink. Digit segments may not: a setpoint
  // stepping x.5 → x.0 → x.5 changes at the same pace as a blink and produced false "8"s.
  static uint64_t blinkCandidates();
  static uint64_t digitSegments();

  // Returns true if the stable state or the set of blinking bits changed.
  bool feed(const Frame &f);
  void reset();

  bool valid() const { return valid_; }
  // The last frames are the stable state: nothing is changing right now.
  bool settled() const { return valid_ && count_ == STABLE_FRAMES && cand_ == stable_; }
  Frame stable() const { return Frame::unpack(stable_ | blink_); }
  uint64_t blinkMask() const { return blink_; }

 private:
  uint32_t n_ = 0;
  uint64_t prevRaw_ = 0;
  bool havePrev_ = false;
  uint32_t lastToggle_[64] = {};
  uint32_t hist_[64][BLINK_TOGGLES] = {};  // frame numbers of the last long-lived changes
  uint8_t histIdx_[64] = {};
  uint64_t blink_ = 0;
  uint64_t cand_ = 0;
  int count_ = 0;
  uint64_t stable_ = 0;
  bool valid_ = false;
};

}  // namespace marsan
