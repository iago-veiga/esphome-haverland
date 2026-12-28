# How the MARSAN-05 panel works

Everything here was measured on a Haverland RC8E (RC-E series, 2007 manual) with a MARSAN-05
board, using a logic analyzer and then the ESP32 itself. The decoder in
[components/haverland/marsan.h](../components/haverland/marsan.h) implements it, and
[test/](../test) checks it against the captures in [captures/](../captures).

![MARSAN-05, component side](img/board-component-side.jpg)

## Board

| Part | What it is |
|---|---|
| U4 | MCU, Freescale/NXP MC908JL3E |
| U2 | 74HCT541, segment bus driver (always enabled) |
| U3 | ULN2003A: digit strobes D1–D4 (inputs 1–4), LED slot D5 (input 5), relay (input 6). Input 7 unused. |
| U1 | 7805, 5 V rail |
| Transformer | DB3001-24, 230 V → 11.3 VAC, 100 mA; bridge rectifier, ~16 V unregulated rail on C3 (relay coil, ULN2003A common) |
| JP4 | Keypad membrane connector |
| JP5 | 10 kΩ NTC (room temperature) |
| JP6 | MCU header: 1 VDD, 2 VSS (ground), 3 IRQ1, 4 RST, 5 PTB3, 6 PTB2, 7 PTD1, 8 PTB0 |

The low-voltage side is isolated from mains by the transformer: the board's ground is not
connected to any of the three faston terminals (measured). **Pins 9 and 11 of U3 sit at ~16 V**;
nothing here uses them. The transformer gives 100 mA, which is not enough to power an ESP32.

The MCU senses mains through pin 19 (PTD1); the board will not start from DC on C3, only from
its transformer.

## Display scan

One **frame lasts 12.5 ms (80 Hz)** and has **five slots of 2.5 ms**, in this order:
**D1, D5, D4, D3, D2**. D1–D4 are the four digits, left to right D1 → D4. D5 is a slot of
LEDs. A frame starts at the **rising edge of D1** (U3 pin 1).

The eight segment lines Y1–Y8 (the pads of R8–R15 on the U2 side) are active high:

| Line | Digit slots D1–D4 | D5 slot |
|---|---|---|
| Y1 (R8) | a | clock colon (always together with Y2) |
| Y2 (R9) | b | clock colon |
| Y3 (R10) | c | "display active" dot: the only thing lit in standby; off when the user turns the display off |
| Y4 (R11) | d | P1 (program period 1) |
| Y5 (R12) | e | P2 |
| Y6 (R13) | f | P3 |
| Y7 (R14) | g | Sat–Sun |
| Y8 (R15) | decimal point. **On D4 it blinks while the board calls for heat.** | Mon–Fri |

**Glitches.** Every 1.25 ms (mid-slot and at each slot boundary) all lines drop to 0 for about
5 µs. Sampling exactly mid-slot hits them. The firmware reads each slot twice, at +0.625 ms
and +1.875 ms, and drops the frame if the two readings differ or if the frame did not last
12–13 ms.

**Pauses.** Inside the programming menu the scan sometimes stops for ~64 ms (probably an
EEPROM write). With no mains, there is no scan at all; the firmware calls 300 ms without a D1
edge "no mains".

## Status LEDs and relay

Not multiplexed, read directly:

| LED | Where | Logic |
|---|---|---|
| PROG (programming menu) | R16, MCU side (PTA2) | active **low** |
| Manual (hand) | R17, MCU side (PTA3) | active low |
| Comfort (sun) | R18, MCU side (PTA4) | active low |
| Eco (moon) | R19, MCU side (PTA5) | active low |
| Relay drive | U3 pin 6 | active high, 5 V |

Relay hysteresis: setpoint ± 0.5 °C.

## Keys

A matrix scanned with the digits. Each key joins a digit line (JP4-1…4, through diodes D4/D5
towards the ULN2003A) with a return line (JP4-5 = K0 = PTA0, JP4-6 = K1 = PTA1, both with a
pull-up in the MCU). JP4 pin 1 is on the left, seen from the component side; JP4-7 is unused.

|  | K0 (JP4-5) | K1 (JP4-6) |
|---|---|---|
| D1 (JP4-1) | OK | ▲ up |
| D2 (JP4-2) | PROG | ▼ down |
| D3 (JP4-3) | ✋ manual | ◀ left |
| D4 (JP4-4) | I/O (power) | — |

A pressed membrane key measures about 200 Ω. An optocoupler (PC817) across the two pins works
the same way. The MCU recognises a key within one frame; the component presses for 150 ms and
waits 600 ms before the next key.

## Display texts

The decoder turns segments into text. The room temperature ends with a degree sign made of
segments a, f, g: `21.5°`. The setpoint looks the same without it: `22.0 `.

| Text | Meaning |
|---|---|
| ` .` (only the D5 dot) | Standby |
| `21.5°` | Room temperature (normal display in manual and program modes) |
| `22.0 ` | Setpoint, shown for ~3 s after ▲/▼ |
| `Pr:Hd` (blinking) | First start after mains returns; OK turns the radiator on |
| `HorA`, `dIA`, `tº:C`, `tº:E`, `PLAn` | Programming menu entries |

## Behaviour (as measured)

- **Standby ↔ on:** I/O. After mains returns the board is in standby; the first I/O shows
  `Pr:Hd` and OK starts it in program mode (later I/O presses go straight back to the last
  mode). The board does **not** remember being on across a power cut.
- **Manual mode** (✋ LED): ✋ from program mode. The first ▲ or ▼ only shows the setpoint;
  each further press changes it by 0.5 °C, applied and saved without OK. The display goes back
  to the temperature ~2.7 s after the last press. Holding a key repeats. Range 5–32 °C.
- **Program mode** (sun or moon LED): uses the weekly plan, the comfort (sun) and eco (moon)
  temperatures. ▲/▼ do nothing. Leaving the programming menu always ends in program mode.
- **◀** turns the display light off; the D5 dot goes out too, but the D4 heat dot keeps
  blinking while heating. ▲, ▼ or ◀ turn it back on. Not available in the frost-protection
  plan.
- **No keypad lock** on this board: the only protection is that the menu needs PROG held for
  ~2 s (the manual says 1.5 s). The ▲+▼ "Loc" lock in later manuals does not exist here.
- **While the menu is open the relay stays open** (no heating).
- **Power cut:** comes back in standby, the manual setpoint is lost. The
  board in use has come back at 23 °C and, another day, at about 16 °C (worked out from the steps).
  The clock survives cuts of up to ~20 minutes (manual; probably a supercapacitor); after a
  longer cut, or soon after installation, it restarts at 00:00 Monday. Plans and comfort/eco
  temperatures are always kept.

## Programming menu

PROG held ~2 s opens it at `HorA`. **▲ cycles the entries:** `HorA` → `PLAn` → `tº:E` (moon
LED) → `tº:C` (sun LED) → `dIA` → `HorA`. **OK enters** an entry and, inside, confirms and
moves on through the whole menu in the opposite order:

`HorA` → hours (blinking) → minutes (blinking) → `dIA` → `dd:Lu` (day) → `tº:C` → comfort
value → `tº:E` → eco value → `PLAn` → plan.

- **Comfort / eco temperature:** OK shows the value (with the dot LED); ▲/▼ change it by
  0.5 °C; OK saves it.
- **Plan:** OK shows the current one; ▲ cycles `PL:01` → `02` → `03` → `04` → `AH`
  (frost protection, 6 °C) → `FS` (shows as `F5`: S and 5 look the same) → `CF` (custom).
  PROG confirms and leaves.
- **Clock:** `hh:mm` with the hours blinking, then the minutes; then the day of the week.
- **PROG** leaves the menu from anywhere, in program mode.

The component does not use the menu yet (setting the clock from SNTP, comfort/eco temperatures
and the plan are possible future features).

## Photos

| | |
|---|---|
| ![Solder side](img/board-solder-side.jpg) | ![MCU](img/board-mcu.jpg) |
| ![U2, U3, U4](img/board-u2-u3-u4.jpg) | ![JP4 and D4/D5](img/board-jp4.jpg) |
| ![Display and LEDs](img/board-display-leds.jpg) | ![Relay, faston, JP4](img/board-relay-faston.jpg) |
| ![JP5 and NTC](img/board-jp5-ntc.jpg) | ![Transformer label](img/board-transformer-label.jpg) |
