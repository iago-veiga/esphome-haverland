// Bench firmware: reads the MARSAN-05 panel and prints it over USB, and presses keys on
// command. Used to check the harness step by step before installing ESPHome (README.md).
//
// Core 1: sampling loop. Waits for the rising edge of D1 and reads GPIO_IN_REG twice in each
// of the five slots of the frame (marsan.h). Measures the period to the next edge and, if it
// is 12.5 ms, hands the frame to core 0.
// Core 0: decodes (marsan), filters and prints a line every time something changes.
//
// Commands over the serial port, always as a line ">x" (see processTask): r raw frame,
// v verbose, s statistics, g GPIOs that are high, t optocoupler self-test; keys K, U, D, L, M,
// P, I (lowercase = 2 s), 1..9 short press length, 0 = next short press lasts 30 s.

#include <Arduino.h>
#include <atomic>
#include <string>

#include "marsan.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

using namespace marsan;

// Same wiring as hardware/README.md (and the ESPHome component defaults).
static const PinMap PINS;

struct Raw {
  uint32_t a[5], b[5];
  uint32_t periodUs;
};

static QueueHandle_t queue;
static std::atomic<bool> scanning{false};
static std::atomic<uint32_t> nBadPeriod{0}, nQueueFull{0};

static inline uint32_t readPort() { return REG_READ(GPIO_IN_REG); }

static void captureTask(void *) {
  const uint32_t mhz = getCpuFrequencyMhz();
  const uint32_t d1 = 1u << PINS.d1;
  const uint32_t timeout = 50000 * mhz;  // 50 ms without an edge = no scan
  uint32_t prev = readPort();
  uint32_t lastRise = 0;
  bool pending = false;
  Raw r;

  for (;;) {
    // Rising edge of D1.
    uint32_t start = ESP.getCycleCount(), v;
    for (;;) {
      v = readPort();
      if ((v & d1) && !(prev & d1)) break;
      prev = v;
      if (ESP.getCycleCount() - start > timeout) {
        scanning = false;
        pending = false;
        start = ESP.getCycleCount();
      }
    }
    const uint32_t rise = ESP.getCycleCount();
    prev = v;

    // The previous frame counts if it lasted as long as it should.
    if (pending) {
      r.periodUs = (rise - lastRise) / mhz;
      if (r.periodUs > FRAME_US - 500 && r.periodUs < FRAME_US + 500) {
        if (xQueueSend(queue, &r, 0) != pdTRUE) nQueueFull++;
      } else {
        nBadPeriod++;
      }
      pending = false;
    }
    scanning = true;
    lastRise = rise;

    // Two readings per slot, away from the instants where the lines drop to 0.
    for (int s = 0; s < 5; s++) {
      const uint32_t ta = (s * SLOT_US + SAMPLE_A_US) * mhz;
      const uint32_t tb = (s * SLOT_US + SAMPLE_B_US) * mhz;
      while (ESP.getCycleCount() - rise < ta) {
      }
      r.a[s] = readPort();
      while (ESP.getCycleCount() - rise < tb) {
      }
      r.b[s] = readPort();
    }
    prev = r.b[4];
    pending = true;
  }
}

static void printFrame(const char *tag, const Frame &f, uint64_t blink) {
  Serial.printf("[%9.2f s] %s%s\n", millis() / 1000.0, tag, describe(f, blink).c_str());
}

static void printRaw(const Frame &f) {
  Serial.printf("  raw: D1=%02x D2=%02x D3=%02x D4=%02x D5=%02x status=%x relay=%d\n", f.dig[0],
                f.dig[1], f.dig[2], f.dig[3], f.d5, f.status, f.relay);
}

// ---- Keys: one PC817 per key, LED driven from the GPIO through 1 kΩ to ground ----
// Uppercase = short press (pressMs), lowercase = long (2 s, e.g. PROG to open the menu).
struct Key {
  char cmd;
  uint8_t gpio;
  const char *name;
};
static const Key KEYS[] = {{'K', 1, "OK"},    {'U', 2, "up"},     {'P', 42, "PROG"},
                           {'D', 41, "down"},  {'M', 40, "manual"}, {'L', 39, "left"},
                           {'I', 21, "power"}};
static uint32_t pressMs = 150;

// After a short press, lists unfiltered what the display showed during the press and the next
// 400 ms, as "text×frames" (one frame = 12.5 ms). Shows how many frames the board needed to
// see the key (e.g. OK shows the clock only while held).
static void reportAround(uint32_t ms) {
  std::string out;
  std::string prev;
  int run = 0;
  uint32_t end = millis() + 400;
  Raw r;
  while ((int32_t)(end - millis()) > 0) {
    if (xQueueReceive(queue, &r, pdMS_TO_TICKS(20)) != pdTRUE) continue;
    Frame f;
    std::string t = assemble(PINS, r.a, r.b, f) ? "\"" + text(f) + "\"" : "(doubtful)";
    if (t == prev) {
      run++;
      continue;
    }
    if (run) out += prev + "x" + std::to_string(run) + " ";
    prev = t;
    run = 1;
  }
  if (run) out += prev + "x" + std::to_string(run);
  Serial.printf("  frames (%lu ms pressed + 400 ms): %s\n", (unsigned long)ms, out.c_str());
}

static bool handleKey(int c) {
  for (const Key &k : KEYS) {
    bool lng = c == k.cmd + ('a' - 'A');
    if (c != k.cmd && !lng) continue;
    uint32_t ms = lng ? 2000 : pressMs;
    Serial.printf("[%9.2f s] pressing %s (GPIO %u) %lu ms\n", millis() / 1000.0, k.name, k.gpio,
                  (unsigned long)ms);
    xQueueReset(queue);
    digitalWrite(k.gpio, HIGH);
    vTaskDelay(pdMS_TO_TICKS(ms));  // the queue holds 64 frames (0.8 s); long presses lose
    digitalWrite(k.gpio, LOW);      // frames, which is fine: the filter catches up
    if (ms <= 500) reportAround(ms);
    return true;
  }
  if (c == 't') {
    // Optocoupler self-test without touching anything: each output briefly becomes an input
    // with the internal pull-up (~45 kΩ to 3.3 V). With the opto LED connected (1 kΩ + LED to
    // ground) the pin sits at ~1 V; if the circuit is open (opto rotated, bad joint, wire) at
    // ~3.3 V. GPIO 1 and 2 have an ADC and report the voltage; the rest only 0/1 (at ~1 V the
    // logic level is doubtful: compare with the keys that work).
    Serial.println("optocoupler self-test (internal pull-up, ~1 V = LED connected, ~3.3 V = open):");
    for (const Key &k : KEYS) {
      pinMode(k.gpio, INPUT_PULLUP);
      delay(20);
      int dig = digitalRead(k.gpio);
      int mv = -1;
      if (k.gpio <= 20) {
        analogReadMilliVolts(k.gpio);       // attaches the pin to the ADC (may drop the pull-up)
        gpio_pullup_en((gpio_num_t)k.gpio);  // so put it back
        delay(20);
        mv = analogReadMilliVolts(k.gpio);
      }
      if (mv >= 0)
        Serial.printf("  %-7s GPIO %2u: %4d mV (logic %d)\n", k.name, k.gpio, mv, dig);
      else
        Serial.printf("  %-7s GPIO %2u: logic %d\n", k.name, k.gpio, dig);
      digitalWrite(k.gpio, LOW);
      pinMode(k.gpio, OUTPUT);
    }
    return true;
  }
  if (c == '0') {  // measuring mode: the next short press lasts 30 s
    pressMs = 30000;
    Serial.println("short press: 30 s (measuring mode; >3 to go back to 150 ms)");
    return true;
  }
  if (c >= '1' && c <= '9') {
    pressMs = (c - '0') * 50;
    Serial.printf("short press: %lu ms\n", (unsigned long)pressMs);
    return true;
  }
  return false;
}

static void processTask(void *) {
  Tracker tracker;
  Frame last, lastIdle;
  bool haveLast = false, wasScanning = false, haveIdle = false, verbose = false;
  uint32_t nOk = 0, nMismatch = 0, periodSum = 0, periodN = 0;
  uint32_t lastStats = millis();
  constexpr uint8_t ALL_LEDS = ST_PROG | ST_MANUAL | ST_COMFORT | ST_ECO;

  Serial.printf("MARSAN-05 bench reader ready. Waiting for the display scan (D1 on GPIO %u).\n",
                PINS.d1);
  Serial.println("Commands: '>' + one letter + Enter. >r raw frame, >v verbose, >s stats,");
  Serial.println(">g high GPIOs, >t opto self-test. Keys: >K OK, >U up, >D down, >L left,");
  Serial.println(">M manual, >P PROG, >I power (lowercase = 2 s); >1..>9 short press length");
  Serial.println("in 50 ms steps.");

  for (;;) {
    Raw r;
    bool got = xQueueReceive(queue, &r, pdMS_TO_TICKS(200)) == pdTRUE;

    if (got) {
      if (!wasScanning) {
        Serial.printf("[%9.2f s] scan detected\n", millis() / 1000.0);
        tracker.reset();
        wasScanning = true;
        haveIdle = false;
      }
      Frame f;
      if (!assemble(PINS, r.a, r.b, f)) {
        nMismatch++;
      } else {
        nOk++;
        last = f;
        haveLast = true;
        periodSum += r.periodUs;
        periodN++;
        if (tracker.feed(f)) {
          printFrame("", tracker.stable(), tracker.blinkMask());
          if (verbose) printRaw(f);
        }
      }
    } else if (!scanning) {
      // No scan (board without mains): the status LEDs and the relay are not multiplexed and
      // can be read directly.
      if (wasScanning) {
        Serial.printf("[%9.2f s] no display scan\n", millis() / 1000.0);
        wasScanning = false;
      }
      uint32_t p[5];
      for (auto &x : p) x = readPort();
      Frame f = assemble(PINS, p);
      for (auto &d : f.dig) d = 0;
      f.d5 = 0;
      if (!haveIdle || f != lastIdle) {
        // The four status LEDs are active low: with the board unpowered or the harness loose,
        // the divider pulls them to 0 V and they would all look lit.
        if (f.status == ALL_LEDS && !f.relay)
          Serial.printf("[%9.2f s] no scan and all 4 LEDs at 0 V: board unpowered or harness "
                        "disconnected\n", millis() / 1000.0);
        else
          printFrame("(no scan) ", f, 0);
        lastIdle = f;
        haveIdle = true;
      }
    }

    // Commands: only lines starting with '>' plus one letter (">K" + Enter). The ESP never
    // prints such a line, so neither the port echo nor ModemManager probing the port can fire
    // a key.
    static char line[8];
    static int lineLen = 0;
    while (Serial.available()) {
      int ch = Serial.read();
      if (ch != '\n' && ch != '\r') {
        if (lineLen < (int)sizeof(line)) line[lineLen] = ch;
        lineLen++;
        continue;
      }
      bool ok = lineLen == 2 && line[0] == '>';
      int c = ok ? line[1] : 0;
      if (lineLen > 0 && !ok && lineLen <= (int)sizeof(line) && line[0] == '>')
        Serial.println("invalid command: one letter after '>', e.g. >K");
      lineLen = 0;
      if (!ok) continue;
      if (handleKey(c)) {
      } else if (c == 'v') {
        verbose = !verbose;
        Serial.printf("verbose mode %s\n", verbose ? "on" : "off");
      } else if (c == 'r') {
        if (haveLast) {
          printFrame("now (unfiltered): ", last, 0);
          printRaw(last);
        } else {
          Serial.println("no frame yet");
        }
      } else if (c == 's') {
        lastStats = 0;
      } else if (c == 'g') {
        // All GPIO 1..21 as they are (1 = high), to find a wire on the wrong row.
        uint32_t p = readPort();
        Serial.print("GPIO high:");
        for (int g = 1; g <= 21; g++)
          if (g != 19 && g != 20 && (p >> g & 1)) Serial.printf(" %d", g);
        Serial.println();
      }
    }

    if (millis() - lastStats > 10000) {
      lastStats = millis();
      Serial.printf("[%9.2f s] good frames %lu, mismatched readings %lu, bad period %lu, "
                    "queue full %lu, mean period %.1f us\n",
                    millis() / 1000.0, (unsigned long)nOk, (unsigned long)nMismatch,
                    (unsigned long)nBadPeriod.load(), (unsigned long)nQueueFull.load(),
                    periodN ? double(periodSum) / periodN : 0.0);
      periodSum = periodN = 0;
      // Current state, in case the monitor was opened after the last change.
      if (wasScanning && tracker.valid())
        printFrame("state: ", tracker.stable(), tracker.blinkMask());
      else if (!wasScanning && haveIdle)
        lastIdle.status == ALL_LEDS && !lastIdle.relay
            ? (void)Serial.println("state: board unpowered or harness disconnected")
            : printFrame("state (no scan): ", lastIdle, 0);
    }
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t m = PINS.inputMask();
  for (uint8_t g = 0; g < 32; g++)
    if (m >> g & 1) pinMode(g, INPUT);  // the harness divider already has 10 kΩ to ground
  for (uint8_t g = 1; g <= 21; g++)  // the rest with pull-down, for the 'g' command
    if (!(m >> g & 1) && g != 3 && g != 19 && g != 20) pinMode(g, INPUT_PULLDOWN);
  for (const Key &k : KEYS) {  // outputs to the optocouplers, low (key released)
    digitalWrite(k.gpio, LOW);
    pinMode(k.gpio, OUTPUT);
  }
  delay(1500);  // time to open the serial monitor
  queue = xQueueCreate(64, sizeof(Raw));
  disableCore1WDT();  // the sampling loop never yields core 1
  xTaskCreatePinnedToCore(processTask, "process", 8192, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(captureTask, "sample", 4096, nullptr, configMAX_PRIORITIES - 2,
                          nullptr, 1);
  vTaskDelete(nullptr);  // the Arduino loop is not needed
}

void loop() {}
