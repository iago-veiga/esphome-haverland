#include "marsan.h"

#include <cstdio>

namespace marsan {

uint32_t PinMap::inputMask() const {
  uint32_t m = 0;
  for (uint8_t g : y) m |= 1u << g;
  for (uint8_t g : {d1, prog, manual, comfort, eco, relay}) m |= 1u << g;
  return m;
}

uint8_t PinMap::yByte(uint32_t port) const {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++)
    if (port >> y[i] & 1) v |= 1u << i;
  return v;
}

Frame assemble(const PinMap &pins, const uint32_t port[5]) {
  Frame f;
  f.dig[0] = pins.yByte(port[SLOT_D1]);
  f.dig[1] = pins.yByte(port[SLOT_D2]);
  f.dig[2] = pins.yByte(port[SLOT_D3]);
  f.dig[3] = pins.yByte(port[SLOT_D4]);
  f.d5 = pins.yByte(port[SLOT_D5]);
  uint32_t p = port[SLOT_D1];
  if (!(p >> pins.prog & 1)) f.status |= ST_PROG;
  if (!(p >> pins.manual & 1)) f.status |= ST_MANUAL;
  if (!(p >> pins.comfort & 1)) f.status |= ST_COMFORT;
  if (!(p >> pins.eco & 1)) f.status |= ST_ECO;
  f.relay = p >> pins.relay & 1;
  return f;
}

bool assemble(const PinMap &pins, const uint32_t a[5], const uint32_t b[5], Frame &out) {
  const uint32_t m = pins.inputMask();
  for (int i = 0; i < 5; i++)
    if ((a[i] ^ b[i]) & m) return false;
  out = assemble(pins, b);
  return true;
}

uint64_t Frame::pack() const {
  uint64_t v = 0;
  for (int i = 0; i < 4; i++) v |= uint64_t(dig[i]) << (8 * i);
  v |= uint64_t(d5) << 32;
  v |= uint64_t(status) << 40;
  v |= uint64_t(relay ? 1 : 0) << 48;
  return v;
}

Frame Frame::unpack(uint64_t v) {
  Frame f;
  for (int i = 0; i < 4; i++) f.dig[i] = v >> (8 * i);
  f.d5 = v >> 32;
  f.status = v >> 40;
  f.relay = v >> 48 & 1;
  return f;
}

namespace {
struct Glyph {
  uint8_t seg;
  const char *s;
};
// Usual 7-segment digits and letters. Seen on the real display: digits, A, C, d, E, F, H, L,
// n, o, P, r, t, u and both degree signs. The rest use the standard shapes. An unknown
// pattern shows as "?" (the "I" of the dIA menu entry does) and can be added here; the bench
// firmware prints the raw segment bits.
const Glyph GLYPHS[] = {
    {0x00, " "},
    {0x3F, "0"}, {0x06, "1"}, {0x5B, "2"}, {0x4F, "3"}, {0x66, "4"},
    {0x6D, "5"}, {0x7D, "6"}, {0x07, "7"}, {0x27, "7"}, {0x7F, "8"},
    {0x6F, "9"}, {0x67, "9"},
    {0x77, "A"}, {0x7C, "b"}, {0x39, "C"}, {0x58, "c"}, {0x5E, "d"}, {0x79, "E"},
    {0x71, "F"}, {0x76, "H"}, {0x74, "h"}, {0x30, "I"}, {0x1E, "J"}, {0x38, "L"},
    {0x54, "n"}, {0x5C, "o"}, {0x73, "P"}, {0x50, "r"}, {0x78, "t"}, {0x3E, "U"},
    {0x1C, "u"}, {0x6E, "y"}, {0x40, "-"}, {0x08, "_"},
    {0x61, "°"},  // a, f, g: degree sign after the room temperature ("21.5°")
    {0x63, "º"},  // a, b, f, g: degree sign of the "tº C" / "tº E" menu entries
};
}  // namespace

const char *glyph(uint8_t seg) {
  seg &= 0x7F;
  for (const Glyph &g : GLYPHS)
    if (g.seg == seg) return g.s;
  return "?";
}

std::string text(const Frame &f) {
  std::string s;
  for (int i = 0; i < 4; i++) {
    s += glyph(f.dig[i]);
    if (f.dig[i] & SEG_DP) s += '.';
    // The colon belongs to the clock. A blinking bit is reported as lit until it has been still
    // for a while, so it outlives the clock: not in a number with a decimal point.
    if (i == 1 && (f.d5 & D5_COLON) && !(f.dig[i] & SEG_DP)) s += ':';
  }
  return s;
}

namespace {
// "dd.d" on the first three digits (the first one may be off).
bool number3(const Frame &f, float &out) {
  auto digit = [](uint8_t seg) -> int {
    const char *g = glyph(seg);
    return (g[0] >= '0' && g[0] <= '9' && g[1] == 0) ? g[0] - '0' : -1;
  };
  if (!(f.dig[1] & SEG_DP)) return false;  // decimal point on the second digit
  int tens = (f.dig[0] & 0x7F) == 0 ? 0 : digit(f.dig[0]);
  int units = digit(f.dig[1]);
  int tenths = digit(f.dig[2]);
  if (tens < 0 || units < 0 || tenths < 0) return false;
  out = tens * 10 + units + tenths / 10.0f;
  return true;
}
}  // namespace

bool temperature(const Frame &f, float &out) {
  return (f.dig[3] & 0x7F) == 0x61 && number3(f, out);  // last digit = °
}

bool setpoint(const Frame &f, float &out) {
  return (f.dig[3] & 0x7F) == 0 && number3(f, out);  // last digit off
}

bool blank(const Frame &f) {
  for (uint8_t d : f.dig)
    if (d & 0x7F) return false;
  return true;
}

uint64_t Tracker::blinkCandidates() {
  Frame m;
  for (auto &d : m.dig) d = SEG_DP;
  m.d5 = 0xFF;
  m.status = ST_PROG | ST_MANUAL | ST_COMFORT | ST_ECO;
  return m.pack();
}

uint64_t Tracker::digitSegments() {
  Frame m;
  for (auto &d : m.dig) d = 0x7F;
  return m.pack();
}

std::string describe(const Frame &f, uint64_t blinkMask) {
  char buf[256];
  std::string t = text(f);
  float temp;
  std::string out = "display \"" + t + "\"";
  if (temperature(f, temp)) {
    snprintf(buf, sizeof buf, "  temp=%.1f", temp);
    out += buf;
  } else if (setpoint(f, temp)) {
    snprintf(buf, sizeof buf, "  setpoint=%.1f", temp);
    out += buf;
  } else if (blank(f)) {
    out += (f.d5 & D5_DOT) ? "  [standby]" : "  [display off]";
  }
  out += "  LED:";
  struct {
    uint8_t bit;
    const char *name;
  } st[] = {{ST_COMFORT, "comfort"}, {ST_ECO, "eco"}, {ST_MANUAL, "manual"}, {ST_PROG, "PROG"}};
  bool any = false;
  for (auto &e : st)
    if (f.status & e.bit) out += std::string(" ") + e.name, any = true;
  struct {
    uint8_t bit;
    const char *name;
  } d5[] = {{D5_P1, "P1"}, {D5_P2, "P2"}, {D5_P3, "P3"}, {D5_WEEKDAYS, "Mon-Fri"},
            {D5_WEEKEND, "Sat-Sun"}, {D5_DOT, "dot"}};
  for (auto &e : d5)
    if (f.d5 & e.bit) out += std::string(" ") + e.name, any = true;
  if (!any) out += " -";
  if (f.dig[3] & D4_HEAT) out += "  heat-demand";
  out += f.relay ? "  relay=ON" : "  relay=off";
  if (blinkMask) {
    Frame b = Frame::unpack(blinkMask);
    out += "  blinking:";
    for (int i = 0; i < 4; i++)
      for (int s = 0; s < 8; s++)
        if (b.dig[i] >> s & 1 && !(i == 3 && s == 7)) {
          snprintf(buf, sizeof buf, " D%d.%c", i + 1, s == 7 ? 'p' : 'a' + s);
          out += buf;
        }
    if (b.dig[3] & D4_HEAT) out += " heat-demand";
    if (b.d5 & D5_COLON) out += " colon";
    for (auto &e : d5)
      if (b.d5 & e.bit) out += std::string(" ") + e.name;
    for (auto &e : st)
      if (b.status & e.bit) out += std::string(" ") + e.name;
    if (b.relay) out += " relay";
  }
  return out;
}

void Tracker::reset() { *this = Tracker(); }

bool Tracker::feed(const Frame &f) {
  uint64_t raw = f.pack();
  n_++;
  bool changed = false;

  // Blinking: record the changes of each bit whose previous state lasted at least
  // STABLE_FRAMES; the bit blinks if the last BLINK_TOGGLES of them fall inside the window.
  if (havePrev_) {
    uint64_t diff = raw ^ prevRaw_;
    while (diff) {
      int b = __builtin_ctzll(diff);
      diff &= diff - 1;
      uint32_t run = n_ - lastToggle_[b];
      lastToggle_[b] = n_;
      if (run >= uint32_t(STABLE_FRAMES)) {
        hist_[b][histIdx_[b]] = n_;
        histIdx_[b] = (histIdx_[b] + 1) % BLINK_TOGGLES;
      }
    }
  }
  prevRaw_ = raw;
  havePrev_ = true;
  uint64_t blink = 0;
  for (int b = 0; b < 64; b++) {
    uint32_t oldest = hist_[b][histIdx_[b]];  // the oldest one kept
    if (oldest && n_ - oldest <= uint32_t(BLINK_FRAMES)) blink |= 1ull << b;
  }
  blink &= blinkCandidates();
  if (blink != blink_) {
    stable_ |= blink_ & ~blink & raw;  // no longer blinking: it stays as it is now
    blink_ = blink;
    stable_ &= ~blink_;
    changed = valid_;
  }

  uint64_t masked = raw & ~blink_;
  if (masked == cand_) {
    if (count_ < STABLE_FRAMES) count_++;
  } else {
    cand_ = masked;
    count_ = 1;
  }
  if (count_ == STABLE_FRAMES && (!valid_ || cand_ != stable_)) {
    // A blink is a dot or an LED going on and off under the same digits. If the digits change,
    // so does everything else (the clock, the menu, on and off): start counting again.
    if (valid_ && ((cand_ ^ stable_) & digitSegments())) {
      for (auto &h : hist_)
        for (uint32_t &n : h) n = 0;
      cand_ |= raw & blink_;
      blink_ = 0;
    }
    stable_ = cand_;
    valid_ = true;
    changed = true;
  }
  return changed;
}

}  // namespace marsan
