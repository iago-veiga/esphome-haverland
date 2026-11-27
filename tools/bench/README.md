# Bench firmware

Reads the MARSAN-05 panel and prints every change over USB, and presses keys from the serial
console. Use it to check the harness before installing ESPHome (see the bring-up in
[hardware/README.md](../../hardware/README.md#bring-up)). It uses the same decoder as the ESPHome
component ([components/haverland/marsan.h](../../components/haverland/marsan.h)) and the
default wiring.

## Build and flash

[PlatformIO](https://platformio.org):

```sh
cd tools/bench
pio run -t upload      # ESP on the native USB port
pio device monitor     # or any serial terminal at 115200
```

The ESP32-S3 native USB only prints when the terminal sets DTR (PlatformIO's monitor does). If
it does not show up after flashing, it may be stuck in the ROM loader: press RST, or run
`esptool --after watchdog-reset chip-id`.

## Output

One line per stable state, for example:

```
[   12.34 s] display "21.5°"  temp=21.5  LED: manual dot  heat-demand  relay=ON  blinking: heat-demand
```

Every 10 s it prints statistics (good frames, mismatched readings, frames with a wrong
period). Mismatches or wrong periods all the time point to a loose wire or a wrong divider.
With no scan it reads the LEDs and the relay directly; all four LEDs at 0 V means the board is
unpowered or the harness is disconnected.

## Commands

Send a line with `>` and one letter, then Enter (so that echo or ModemManager probing the port
cannot fire a key):

| Command | |
|---|---|
| `>r` | Current frame, unfiltered, with raw segment bytes |
| `>v` | Verbose: raw bytes with every change |
| `>s` | Statistics now |
| `>g` | Which GPIO 1–21 are high (to find a wire on the wrong row) |
| `>t` | Optocoupler self-test: ~1 V = LED connected, ~3.3 V = open circuit |
| `>K` `>U` `>P` `>D` `>M` `>L` `>I` | Press OK, up, PROG, down, manual, left, power. Lowercase = hold 2 s (`>p` opens the menu). |
| `>1` … `>9` | Short press length, in 50 ms steps (default 150 ms) |
| `>0` | The next short press lasts 30 s (to measure with the multimeter) |

After a short press it lists what the display showed during the press and the next 400 ms.
