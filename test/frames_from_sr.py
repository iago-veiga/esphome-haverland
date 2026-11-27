#!/usr/bin/env python3
"""Turn a sigrok capture (.sr) into frames as the ESP32 would read them.

Samples at the same instants as the firmware (marsan.h, SAMPLE_A_US and SAMPLE_B_US) after
each rising edge of D1 and prints, per frame, the ten GPIO_IN_REG readings (two per slot:
first the five at +0.625 ms, then the five at +1.875 ms) using the default pin map. Signals
missing from the capture stay idle: segments and relay at 0, status LEDs at 1 (they are
active low, so 1 = off).

Usage: frames_from_sr.py capture.sr CHANNELS > frames.txt
CHANNELS: the signal on each analyzer channel, comma separated, e.g. "D1,Y1,Y2,Y3,Y4,Y5,Y6,Y7".
"-" leaves a channel unused. See test/captures.txt.
"""
import re
import sys
import zipfile

# Default PinMap (components/haverland/marsan.h).
GPIO = {f"Y{i + 1}": g for i, g in enumerate([4, 5, 6, 7, 15, 16, 17, 18])}
GPIO.update(D1=8, PROG=9, MANUAL=10, COMFORT=11, ECO=12, RELAY=13)
ACTIVE_LOW = ("PROG", "MANUAL", "COMFORT", "ECO")
SLOT_US = 2500
SAMPLE_A_US, SAMPLE_B_US = 625, 1875
FRAME_US = 12500


def load(path):
    z = zipfile.ZipFile(path)
    meta = z.read("metadata").decode()
    m = re.search(r"samplerate=(\d+) (\w*)Hz", meta)
    rate = int(m.group(1)) * {"": 1, "k": 1000, "M": 1000000}[m.group(2)]
    parts = [n for n in z.namelist() if re.fullmatch(r"logic-1-\d+", n)]
    parts.sort(key=lambda n: int(n.rsplit("-", 1)[1]))
    if not parts:
        parts = ["logic-1"]
    return b"".join(z.read(n) for n in parts), rate


def main():
    path, chans = sys.argv[1], sys.argv[2].split(",")
    data, rate = load(path)
    signals = {name: i for i, name in enumerate(chans) if name != "-"}
    if "D1" not in signals:
        sys.exit("the D1 channel is needed to sync")
    d1 = 1 << signals["D1"]
    idle = sum(1 << GPIO[s] for s in ACTIVE_LOW if s not in signals)

    def port(sample):
        v = idle
        for name, ch in signals.items():
            if sample >> ch & 1:
                v |= 1 << GPIO[name]
        return v

    rises = [i for i in range(1, len(data)) if data[i] & d1 and not data[i - 1] & d1]
    print(f"# {path} rate={rate} channels={sys.argv[2]}")
    for a, b in zip(rises, rises[1:]):
        period_us = (b - a) * 1e6 / rate
        if abs(period_us - FRAME_US) > 500:
            continue  # broken frame, the firmware drops it too
        words = [port(data[a + round((s * SLOT_US + off) * rate / 1e6)])
                 for off in (SAMPLE_A_US, SAMPLE_B_US) for s in range(5)]
        print(" ".join(f"{w:08x}" for w in words))


if __name__ == "__main__":
    main()
