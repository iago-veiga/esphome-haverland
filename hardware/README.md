# Hardware

What you add to the radiator: an ESP32-S3 DevKitC-1 on a perfboard with 14 voltage dividers
and 7 optocouplers, wired to test pads of the original MARSAN-05 board, plus a small 5 V
mains supply. Nothing on the original board is cut or removed, and the original keypad keeps
working.

> [!WARNING]
> Work with the radiator **unplugged**. The relay, the faston terminals and the mains
> terminal block carry 230 V. Read [Safety](../README.md#safety) first.

## Parts

**ESP board (perfboard, at least 42 × 28 holes, 8 × 12 cm):**

| Qty | Part | Notes |
|---|---|---|
| 1 | ESP32-S3 DevKitC-1 (or clone) | Any flash/PSRAM size. Check the pin labels of yours: some clones order them differently. |
| 2 | 22-pin female headers | Socket for the DevKit, so it can come out for flashing. |
| 14 | 4.7 kΩ resistor | Divider, in series (5 V → 3.4 V). |
| 14 | 10 kΩ resistor | Divider, to ground. |
| 7 | PC817 optocoupler | One per key. |
| 8 | 1 kΩ resistor | 7 for the optocoupler LEDs, **1 for the GPIO0 pull-up** (see below). |
| — | Male pin headers, ribbon cable or thin wire | ~21 wires to the original board. |

**Power supply (separate 5 × 7 cm perfboard in a plastic box):**

| Qty | Part | Notes |
|---|---|---|
| 1 | HLK-PM01 | 230 VAC → 5 V, 600 mA. A Mean Well IRM-03-5 is a better-specified alternative. |
| 1 | Slow fuse T 500 mA, 250 V, wire leads | In series with the live wire. |
| 1 | Varistor 275 VAC, 5 mm pitch (e.g. S07K275) | After the fuse, between live and neutral. |
| 1 | Electrolytic capacitor 470 µF, ≥ 10 V, 105 °C | On the 5 V output. **Mind the polarity.** |
| 2 | 2-pole screw terminals, 5.08 mm | Mains in, 5 V out. |
| — | Plastic box, nylon M3 spacers, double-insulated mains wire with ferrules | |

## Connections to the MARSAN-05

All signal points are on the low-voltage side. Levels are 5 V. Photos of the board are in
[docs/panel-protocol.md](../docs/panel-protocol.md#photos).

| Signal | Point on the board | Logic | ESP32-S3 GPIO (default) |
|---|---|---|---|
| Y1–Y8 (segments a–g, dp) | Pad of R8…R15 on the U2 side | active high | 4, 5, 6, 7, 15, 16, 17, 18 |
| D1 (frame sync) | U3 pin 1 | active high | 8 |
| PROG, manual, comfort, eco LEDs | Pad of R16, R17, R18, R19 on the MCU side | active **low** | 9, 10, 11, 12 |
| Relay | U3 pin 6 | active high | 13 |
| Ground | JP6 pin 2 | — | GND |

**Never wire U3 pins 9 or 11 (~16 V).**

Each reading line goes through a divider on the perfboard: **4.7 kΩ in series, 10 kΩ from the
GPIO to ground**. The 14 resistors of 10 kΩ share one ground line, joined once to JP6-2. The
resistors live on the perfboard, never hanging from the original board.

Keys: each optocoupler goes across one key of the matrix, in parallel with the membrane:

| Key | JP4 pins | GPIO (to the opto LED) |
|---|---|---|
| OK | 1 and 5 | 1 |
| ▲ up | 1 and 6 | 2 |
| PROG | 2 and 5 | 42 |
| ▼ down | 2 and 6 | 41 |
| ✋ manual | 3 and 5 | 40 |
| ◀ left | 3 and 6 | 39 |
| I/O power | 4 and 5 | 21 |

JP4 pin 1 is on the left seen from the component side. For each PC817: pin 1 (the dot) to the
GPIO through 1 kΩ, pin 2 to the ESP ground, **pin 4 (collector) to the return line** (JP4-5 or
JP4-6) and **pin 3 (emitter) to the digit line** (JP4-1…4). The board already has the diodes
D4/D5 in the digit lines, as for the membrane. While the ESP boots, its GPIOs are not driven and
no key is pressed.

The GPIO choice avoids strapping pins (0, 3, 45, 46), the native USB (19, 20), the flash and
PSRAM (26–37), UART0 (43, 44) and the RGB LED (38 or 48 depending on the DevKit version). On the
DevKitC-1 all the inputs end up on header J1 (in signal order) and all the keys on header J3,
so each channel is a straight line on the perfboard. Different wiring is fine: set it with
`pins:` in the ESPHome config.

### GPIO0 pull-up (required on the tested DevKit)

Solder a **1 kΩ resistor between GPIO0 and 3V3**. Without it, the tested DevKit (a clone with a
CH343 USB-UART) booted into download mode after every power cut longer than ~10 s: GPIO0 rose
too slowly and read as 0 when the chip sampled it. It only came back with the RST button. A
capacitor on EN does **not** fix this. With the 1 kΩ pull-up it boots every time. The BOOT
button keeps working.

How to check whether a stuck ESP is in download mode: connect the "UART" USB port and run
`esptool --before no-reset --after no-reset read-mem 0x60004038`. If it answers, it is in the
ROM loader; bit 3 is GPIO0 as sampled at boot.

### If the ESP restarts when the relay closes

On the tested radiator the ESP restarts in about one in six relay closings, with
`interrupt watchdog` or `task watchdog` as the reason and both cores idle, never `brownout`. The
board keeps running. It points to interference from the relay contact; how it gets in is not known
yet, and none of the following has been tried. From least to most work, with the radiator
**unplugged**, one change at a time so that you know which one helped:

1. Check that the 470 µF capacitor of the [power supply](#parts) is fitted, with the right polarity.
2. Next to the DevKit, between its 5V and GND pins: a 100 nF ceramic capacitor and an electrolytic
   one (100–470 µF, ≥ 10 V, mind the polarity), with short leads.
3. Keep the harness, the ESP board and the 5 V wires away from the relay, the grey wire to the
   element and the mains wires. Where they have to cross, at a right angle.
4. A clip-on ferrite on the harness, at the ESP end, and another one on the 5 V wires.
5. If there are `Noise on the D1 line` warnings, 1 nF from GPIO8 to ground, on the perfboard.

To tell whether it has worked, count the restarts and the relay closings over several days: with one
in six, 20 closings without a restart are about 3 % likely by chance alone.

### Perfboard plans

Hole-by-hole plans with schematics of one reading channel and one key, the full wire list, and
the power supply board, assembly order and checks. They are in Spanish for now (translations
welcome); the drawings speak for themselves:

- [plans/harness-perfboard.es.html](plans/harness-perfboard.es.html): ESP board. The GPIO0
  pull-up is not drawn in this plan: add it.
- [plans/psu-perfboard.es.html](plans/psu-perfboard.es.html): power supply board.

![ESP perfboard plan](img/harness-perfboard.png)

![Power supply perfboard plan](img/psu-perfboard.png)

## Power supply

The board's transformer gives 100 mA, most of it already used by the relay and the display:
it cannot power an ESP32 (100 mA average, 300–500 mA Wi-Fi peaks). The ESP needs its own
**isolated** 5 V.

The ESP's ground is joined to the board's ground (JP6-2), so the panel the user touches now
also relies on the insulation of this supply. That is why it matters most for safety:

- Take mains from the radiator's terminal block, on the two terminals where the plug cable
  arrives (brown and blue), **before** the relay. Not from the grey wire: that is the relay
  output to the heating element.
- Fuse in the live wire, then the varistor across live and neutral, then the module.
- On the perfboard, remove the copper pads between live and neutral and under the module
  (between mains and 5 V): a loose pad in between shortens the insulation distance.
- Mount it low in the radiator, away from the heating elements; the module case must stay
  under 60 °C. Plastic box, nylon spacers, cables tied away from the element.
- Do not connect the 5 V ground to the chassis or to earth.

Before connecting it to the ESP: with the multimeter, mains in to mains in **open**, each mains
terminal to each 5 V terminal **open**. Then, inside its box and alone, 4.9–5.2 V on the
output.

## Bring-up

Go step by step, with the ESP on USB and the radiator unplugged while soldering. The bench
firmware in [tools/bench](../tools/bench) prints what the ESP reads and presses keys on
command.

1. **Reading.** Solder the dividers and the reading wires. Check each divider (≈10 kΩ to
   ground at the GPIO end, ≈4.7 kΩ more to the harness pin). Flash the bench firmware, plug the
   radiator in and compare its output with the panel: standby, temperature, manual and program
   LEDs, the `HorA` menu. The relay line must follow the relay click.
2. **Keys.** Solder the optocouplers. Run the opto self-test (`>t`): about 1 V on a connected
   LED, 3.3 V if the circuit is open. Press each key from the console (`>K`, `>U`, `>P`, `>D`,
   `>M`, `>L`, `>I`) and check the panel reacts. If reading works but no key does, check the
   JP4 wires first.
3. **ESPHome.** Flash the example config over USB once, then use OTA. Check the entities in
   Home Assistant and change mode and setpoint from there.
4. **Power supply.** Build and test the HLK board on its own. Remove the USB cable (never
   power the DevKit from USB and from the 5V pin at the same time) and feed the 5V pin.
5. **Power cut test.** Unplug the radiator for at least 15 s and plug it back: the ESP should
   join Wi-Fi in ~10 s and put the radiator back in its last mode. Repeat a few times.
6. **Install.** Fix the perfboards insulated from the chassis (the radiator is class I and its
   chassis is earthed), with the DevKit antenna towards the plastic cover. Tie the signal wires
   so they cannot touch the relay, the faston terminals or the element; a dab of hot glue or
   silicone on the solder joints on the original board stops them from breaking loose.
