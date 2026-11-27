#!/usr/bin/env python3
"""Read (and optionally change) the radiator through the ESPHome native API, like Home Assistant.

Usage:
  status.py HOST                      print every entity
  status.py HOST off|heat|auto [SETPOINT|-] [WAIT_S]
                                      send a climate command, wait (default 15 s), print

The API encryption key comes from $ESPHOME_API_KEY or from --secrets FILE (key
`api_encryption_key`). Needs `pip install aioesphomeapi pyyaml`, or run it inside the ESPHome
docker image, which already has both.
"""
import argparse
import asyncio
import os

from aioesphomeapi import APIClient, ClimateMode

MODES = {"off": ClimateMode.OFF, "heat": ClimateMode.HEAT, "auto": ClimateMode.AUTO}


def api_key(secrets):
    if secrets:
        import yaml

        return yaml.safe_load(open(secrets))["api_encryption_key"]
    key = os.environ.get("ESPHOME_API_KEY")
    if not key:
        raise SystemExit("set ESPHOME_API_KEY or pass --secrets secrets.yaml")
    return key


async def main(args):
    client = APIClient(args.host, 6053, None, noise_psk=api_key(args.secrets))
    await client.connect(login=True)
    entities, _ = await client.list_entities_services()
    names = {e.key: e.name for e in entities}
    climate_key = next(e.key for e in entities if type(e).__name__ == "ClimateInfo")
    states = {}
    client.subscribe_states(lambda s: states.__setitem__(s.key, s))
    await asyncio.sleep(2)
    if args.mode:
        kw = {"mode": MODES[args.mode]}
        if args.setpoint not in (None, "-"):
            kw["target_temperature"] = float(args.setpoint)
        client.climate_command(climate_key, **kw)
        print("sent:", args.mode, args.setpoint or "")
        await asyncio.sleep(args.wait)
    for key, s in states.items():
        fields = ("state", "mode", "action", "current_temperature", "target_temperature")
        print(f"{names.get(key, key):20s}", {f: getattr(s, f) for f in fields if hasattr(s, f)})
    await client.disconnect()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("host")
    p.add_argument("mode", nargs="?", choices=MODES)
    p.add_argument("setpoint", nargs="?")
    p.add_argument("wait", nargs="?", type=float, default=15)
    p.add_argument("--secrets", help="ESPHome secrets.yaml with api_encryption_key")
    asyncio.run(main(p.parse_args()))
