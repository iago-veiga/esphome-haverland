# esphome-haverland

**ESPHome support for Haverland RC-E electric radiators, keeping the original controller board.**

An ESP32-S3 sits next to the radiator's own board (MARSAN-05). It **reads** the display, the
status LEDs and the relay, and **presses the keys** through optocouplers. The factory thermostat
and safety cut-out keep doing their job; Home Assistant gets a normal `climate` entity, and the
panel buttons still work by hand.

*[Leer en castellano](README_es.md)*

> [!WARNING]
> This means opening a mains-powered appliance and adding a mains power supply inside it.
> Only do it if you know how to work safely with 230 V, with the radiator **unplugged**.
> It voids the warranty, and you do it at your own risk. See [Safety](#safety).

## What you get

| Entity | Notes |
|---|---|
| `climate` | Modes **off** / **heat** (manual) / **auto** (the radiator's own weekly program). Setpoint 5–32 °C in 0.5 °C steps (manual mode). Changing only the setpoint does not turn the radiator on: it is kept for when it is, from Home Assistant or at the panel (see below). In program mode it switches to manual. Action *heating* while the relay is closed or the board calls for heat; otherwise *idle*. |
| Temperature | Room temperature from the board's own sensor, 0.5 °C resolution, **only while the display shows it**. With the radiator or its display light off it becomes *unknown* after `temperature_timeout`; the `climate` entity can use another room sensor meanwhile (`room_temperature_sensor`). |
| Power | Estimated: relay closed × rated power (1000 W on an RC8E). Good enough for the Energy dashboard. Published only when the relay changes: integrate it with `total_daily_energy` (or `integration`) using `method: left`, as in the example. |
| Heating | The relay. |
| Heat demand | The board's "calling for heat" dot (diagnostic). The dot blinks while heating; the sensor stays on through the blink and goes off 1 s after the dot does. |
| Display | What the display shows, e.g. `21.5°`, `HorA` (diagnostic). |
| Panel state | `off`, `manual`, `program (comfort)`, `program (eco)`, `programming menu`, `display off`, `first start (Pr:Hd)`, `no mains`. |
| Display light | Switch: turns the display light on or off (the ◀ key). It also follows the panel: turning the light off or on by hand changes the switch. After its own key presses (a change from Home Assistant, a peek) the ESP puts the light back as it was. |
| Read temperature with the light off | Switch: with the light off, turn it on for a moment every `temperature_peek_interval` to read the room temperature, then off again. Without a reading (after the ESP starts) the first peek comes after 10 s, then one a minute until it reads. Off by default. |

Every change is made the way a person would make it: one key press at a time, checking the
display before the next one. If someone uses the panel meanwhile, the ESP adapts to what it
sees.

After a power cut the original board always comes back **off** and forgets the manual
setpoint. The ESP puts back the last mode and setpoint (whether set from Home Assistant or on
the panel). If the radiator was off, it stays off, and the setpoint waits: when someone turns it on
at the panel in manual mode and does not press ▲ or ▼ in the next 15 s, the ESP puts back the last
one instead of leaving the factory one. All this can be disabled with
`restore_after_power_loss: false`.

A setpoint asked for from Home Assistant while the radiator is off waits in the same way, with or
without power cuts.

When only the ESP restarts (an update, a crash), the board keeps running: the ESP restores
nothing and leaves the panel as it is, also if it is off. If the restart cut a change from Home
Assistant short, it takes it up again (three attempts at most). It no longer knows the manual
setpoint, though. It shows the last saved one and, as soon as the display is lit in manual mode,
presses ▲ once (the first press only shows the setpoint) to read the real one.

Whoever uses the panel wins over the ESP. If someone turns the radiator off while a change from
Home Assistant is on its way, or while the ESP is starting, it stays off; and what is changed by
hand is what a power cut brings back (once saved: 1 s at most, or 3 s for the setpoint and the
light). The same goes for changing the setpoint the other way, or turning the light off. The ESP
presses no key while it cannot read the panel (except for the `haverland.press_key` action, which
is for diagnostics).

## Compatibility

| Radiator | Controller board | Status |
|---|---|---|
| Haverland RC8E (RC-E series, 2007 manual) | MARSAN-05, MCU MC908JL3E | ✅ Working, in daily use |
| Other RC-E sizes (RC4E … RC12E) | Probably MARSAN-05 | Should work: same panel. Set `heater_power`. |
| Other Haverland models | ? | Not tested. See [docs/reverse-engineering-guide.md](docs/reverse-engineering-guide.md) |

If your board is different, the guide explains how to check it with the same tools. Reports,
captures and photos are very welcome (open an issue).

## How it works

```
            230 V ──┬──────────────────────────► radiator (relay on the original board)
                    │
              HLK-PM01 (5 V, isolated)
                    │
   ┌─── ESP32-S3 DevKitC-1 ───┐      14 × divider (4.7 k / 10 k)     ┌─ MARSAN-05 ──────┐
   │ reads 8 segment lines,   │◄─────────────────────────────────────│ display scan,    │
   │ D1 sync, 4 LEDs, relay   │                                      │ LEDs, relay      │
   │                          │      7 × PC817 optocoupler           │                  │
   │ presses 7 keys           │─────────────────────────────────────►│ key matrix (JP4) │
   └──────────────────────────┘                                      └──────────────────┘
```

The display is multiplexed: a 12.5 ms frame in five 2.5 ms slots (four digits and one slot
of LEDs). An interrupt on the first digit line starts each frame and a hardware timer samples
the 14 lines twice per slot; a debounce filter turns frames into stable states. Details in
[docs/panel-protocol.md](docs/panel-protocol.md).

## Hardware

Parts, wiring, perfboard layout, power supply and bring-up steps:
**[hardware/README.md](hardware/README.md)**. In short: an ESP32-S3 DevKitC-1, 14 voltage
dividers, 7 PC817 optocouplers, an HLK-PM01 with fuse and varistor, and about 20 wires soldered
to test pads of the original board. Nothing on the original board is cut or removed.

## Installation

Add the component to your ESPHome config:

```yaml
external_components:
  - source: github://iago-veiga/esphome-haverland@v0.4.0
    components: [haverland]

esp32:
  board: esp32-s3-devkitc-1
  variant: esp32s3
  framework:
    type: esp-idf

logger:
  hardware_uart: UART0

wifi:
  # ...
  power_save_mode: none   # required, see Troubleshooting

climate:
  - platform: haverland
    id: radiator
    name: Radiator
    heater_power: 1000
    temperature:
      name: Temperature
    power:
      name: Power
    relay:
      name: Heating
    panel_state:
      name: Panel state
```

With the radiator off the panel shows no temperature. To keep a current temperature in Home
Assistant, give the climate entity a room sensor:

```yaml
sensor:
  - platform: homeassistant
    id: room_temperature
    entity_id: sensor.bedroom_temperature

climate:
  - platform: haverland
    # ...
    room_temperature_sensor: room_temperature
```

A complete config, with Wi-Fi, API, energy and diagnostics, is in
[examples/haverland-rce.yaml](examples/haverland-rce.yaml).

### Options

| Option | Default | |
|---|---|---|
| `heater_power` | `1000` | Power in W with the relay closed. Rated: RC4E 500, RC6E 750, RC8E 1000, RC10E 1250, RC12E 1500. The real one depends on the voltage (an RC8E draws about 1130 W at 245 V). |
| `restore_after_power_loss` | `true` | Put back the last mode and setpoint when mains returns. |
| `temperature_timeout` | `10min` | The panel only shows the room temperature while the radiator and its display light are on. After this long without a reading it becomes unknown instead of going stale. `0s` keeps the last value. |
| `room_temperature_sensor` | — | Id of another temperature sensor (for example `platform: homeassistant` importing a room sensor) for the `climate` entity's current temperature. |
| `room_temperature_mode` | `fallback` | `fallback`: use it only while the panel reading is unknown (the radiator regulates on its own sensor, so that one is shown while on). `always`: always use it. |
| `pins` | see below | Only if your wiring differs from [hardware/README.md](hardware/README.md). |
| `temperature_peek_interval` | `5min` | How often the peek runs (minimum 1 min, and at least 1 min shorter than `temperature_timeout`). |
| `temperature`, `power`, `relay`, `heat_demand`, `display`, `panel_state` | — | Optional sensors (standard ESPHome sensor options). |
| `display_light`, `temperature_peek` | — | Optional switches (standard ESPHome switch options). Their state is saved on the ESP. |

`pins` (GPIO numbers): `segments` (Y1–Y8, default `[4, 5, 6, 7, 15, 16, 17, 18]`), `d1` (8),
`led_prog` (9), `led_manual` (10), `led_comfort` (11), `led_eco` (12), `relay` (13), `key_ok`
(1), `key_up` (2), `key_prog` (42), `key_down` (41), `key_manual` (40), `key_left` (39),
`key_power` (21). Inputs must be GPIO 1, 2, 4–18 or 21 (they are read in one go from the
GPIO input register); keys may also use 38–42, 47 and 48. Strapping, USB, UART0 and
flash/PSRAM pins are rejected.

### Diagnostic actions

```yaml
- haverland.press_key:      # press one key: ok, up, prog, down, manual, left, power
    id: radiator
    key: left
    duration: 150ms         # optional, 50 ms – 10 s
- haverland.set_trace:      # log every decoded panel frame
    id: radiator
    enabled: true
```

The example config exposes both as Home Assistant actions, handy to explore the menus from
*Developer tools*.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| The ESP reboots every few minutes; the log shows `Interrupt wdt timeout` with `pm_sleep` / `phy_close_rf` in the backtrace | Wi-Fi power saving, on by default on the ESP32. Set `power_save_mode: none` under `wifi:`. |
| After a power cut of more than ~10 s the ESP does not come back until RST is pressed | It boots into download mode: GPIO0 rises too slowly. Add the 1 kΩ pull-up from GPIO0 to 3V3 ([hardware](hardware/README.md#gpio0-pull-up-required-on-the-tested-devkit)). |
| `Noise on the D1 line` warnings | Spurious edges on the frame sync wire. A few are harmless (they are ignored, and a burst mutes the interrupt for 100 ms). Many of them: check the D1 wire and keep it away from the relay, the faston terminals and the power supply. |
| `The board was running without display scan` | D1 went silent for a while, but the radiator had mains: the D1 wire makes bad contact. What the panel shows afterwards is taken as it is; nothing is restored. |
| Reading works but no key does, or keys fail only with the cover closed | A key wire (the JP4 strip or the optocouplers' ground) loses contact. Check it with the cover in place but not screwed down. |
| A goal ends with `Could not reach the goal (… presses …)` | The panel did not get there in 90 s or 100 key presses. The requested state is kept, and restored after the next power cut, unless someone changes the panel. |
| `The clock went from … to … s` | The time read by the ESP has jumped (or something held up the main loop for over 4 s). The change in progress goes on. If it comes when the relay closes, it is interference: see [hardware](hardware/README.md#if-the-esp-restarts-when-the-relay-closes). |
| `Goal given up: the ESP restarted 3 times on the way` | Each attempt to reach the goal ended in a restart of the ESP. If they come when the relay closes, it is interference: see [hardware](hardware/README.md#if-the-esp-restarts-when-the-relay-closes). |
| The energy does not match your meter | `heater_power` is the rated power at 230 V. The real one goes with the square of the voltage: measure it (or read the step on the house meter when the relay closes) and set that. |

## Safety

- The ESP32 and the panel side of the board are **low voltage, isolated from mains** by the
  board's transformer. The ESP's ground is joined to the board's ground, so the panel the user
  touches now also relies on the insulation of the power supply you add. Use a proper module
  (HLK-PM01 or better) with a fuse, keep mains and 5 V apart on the perfboard, and insulate it.
- Never probe or wire anything on the mains side (relay contacts, faston terminals) or the
  ~16 V pins 9 and 11 of U3.
- Do all the soldering and measuring with the radiator unplugged. Use the bench firmware with
  the ESP on USB before closing anything up.
- The radiator has a thermal cut-out; this project does not touch it. If it trips, the relay
  may say *heating* while nothing heats.

## Repository

| Path | Contents |
|---|---|
| [components/haverland](components/haverland) | The ESPHome component. `marsan.*` is the panel decoder and `controller.*` decides which key to press; both are plain C++ with no ESP dependency. |
| [examples](examples) | Example ESPHome config. |
| [hardware](hardware) | Wiring, parts, perfboard plans, power supply, bring-up. |
| [docs](docs) | How the panel works, and how to investigate other boards. |
| [tools/bench](tools/bench) | Bench firmware (PlatformIO) to check the harness step by step. |
| [tools/api](tools/api) | Small Python scripts to drive the radiator through the ESPHome API. |
| [captures](captures) · [test](test) | Real logic-analyzer captures, decoder tests built from them, and controller and component tests against a simulated panel (`make test`). |

## License and trademarks

Code (components, tools, tests) under the [MIT License](LICENSE). Documentation, hardware
plans and photos under [CC BY-SA 4.0](LICENSE-docs).

This is an independent project, not affiliated with or endorsed by Haverland or Marsan
Industrial. Product names are used only to describe compatibility. Their manuals are not
included here; you can find them on the manufacturer's website.
