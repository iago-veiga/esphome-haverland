# Checking another radiator

How the MARSAN-05 was worked out, as a recipe for other Haverland (or Marsan-made) radiators.
If your board turns out to be a MARSAN-05, you only need [hardware/README.md](../hardware/README.md).
If it is different, the same steps tell you whether this approach works and what would have to
change in the decoder.

> [!WARNING]
> Measure only on the **low-voltage side** of the board (after its transformer), and power the
> board only through its own transformer. Never clip a probe to the relay, the faston terminals
> or the mains terminal block. A logic analyzer's ground is usually your PC's ground: the board's
> low-voltage ground was measured to be isolated from mains on the MARSAN-05, check yours with
> the radiator unplugged before connecting anything.

## 1. Identify the board

- Model and power from the radiator's label (e.g. `RC8E`, 1000 W) and the year of its manual.
- Take the control board out and photograph **both sides**, in focus, with the markings
  readable: board name (e.g. `MARSAN-05`), MCU, the chips next to the display, the transformer
  label and the connectors.
- Compare with the [MARSAN-05 photos](panel-protocol.md#photos). Same board name, same chips
  (74HCT541 + ULN2003A + MC908JL3E) and same connectors: it is very likely compatible. Try the
  bench firmware (step 4) before building everything.

## 2. Find the power and the grounds

- Find the transformer, the regulator (a 7805 on the MARSAN-05) and the 5 V rail.
- With the radiator unplugged, check with the multimeter that the board's ground is **not**
  connected to any mains terminal. If it is (some boards use a capacitive dropper instead of a
  transformer), stop: the low-voltage side is at mains potential and this design does not
  apply.
- Measure the unregulated rail and mark any pins above 5 V so you never wire them (on the
  MARSAN-05, U3 pins 9 and 11 at ~16 V).

## 3. Understand the display scan

A 4-digit LED display with a few LEDs is almost always multiplexed: a segment bus shared by all
digits, and one strobe per digit, scanned fast.

- Find the **segment driver** (a buffer like the 74HCT541 or the MCU pins directly) and the
  **digit strobes** (a ULN2003A or transistors). The resistors between the driver and the display
  are good test points.
- Capture them with a logic analyzer: a cheap 8-channel fx2lafw clone with
  [sigrok/PulseView](https://sigrok.org) is enough (200 kHz or more). Keep captures short; long
  ones with the board on mains tended to drop out.
- With the strobes find the **frame length**, the **slot order** and which line marks the
  frame start. On the MARSAN-05: 12.5 ms, five slots of 2.5 ms, D1 D5 D4 D3 D2, frame starts at
  the rising edge of D1.
- Look for **glitches** (short drops of every line) and pick sampling instants away from them.
- Map the **segments** with displays you know: a temperature like `21.5°`, the clock, a menu
  word like `HorA`. Change one thing at a time and capture again.
- Check whether some slot carries **LEDs** instead of a digit (the D5 slot here).
- Find the **status LEDs** that are not multiplexed and their logic level, and the **relay drive**.

Save the captures with the real channel names in a text file: the names stored in the capture
file get out of date as you move probes.

## 4. Read it with the ESP

With the dividers wired (4.7 kΩ in series, 10 kΩ to ground, one per line), the bench firmware
in [tools/bench](../tools/bench) prints every stable state of the panel. If the scan is the same
as the MARSAN-05's, you will see sensible text right away. If not, it still prints the raw
segment bytes per slot (`>v`, `>r`), which is enough to work out the mapping.

## 5. Find the keys

- Follow the membrane connector. With the membrane unplugged, find which pair of pins each key
  connects (multimeter in continuity, key pressed). A pressed key measured ~200 Ω here.
- Keys are usually a matrix on the digit strobes (the scan) and one or two return lines with a
  pull-up in the MCU.
- An optocoupler (PC817) across the key, collector to the return line and emitter to the strobe,
  presses it electrically. Check the low level the MCU sees with the opto closed: the
  MARSAN-05 reads it reliably.

## 6. Learn the behaviour

From the panel, write down: how to turn it on and off, how the setpoint changes (does the
first press only show it?), its range and step, how long the setpoint stays on screen, how to
reach the menu, what happens after a power cut, and anything that blinks. The diagnostic
actions (`haverland.press_key`, `haverland.set_trace`) let you do this from Home Assistant once
the reading works. [panel-protocol.md](panel-protocol.md) is the MARSAN-05 version of these notes.

## 7. Turn it into support

- **Same scan, different wiring:** nothing to code, set `pins:`.
- **Same scan, different glyphs or menu:** add the glyphs to `marsan.cpp` and adapt the state
  logic in `haverland.cpp`.
- **Different scan:** the decoder needs a new board profile (frame length, slot order, sample
  points). Open an issue with photos, captures and notes: the decoder is plain C++ tested on a
  PC, so it can be developed from captures before touching the radiator.

To add a capture as a test: put the `.sr` file in [captures/](../captures), add a line with its
channels to [test/captures.txt](../test/captures.txt), run `make fixtures` and write the checks
in [test/test_marsan.cpp](../test/test_marsan.cpp). `make test` runs them.
