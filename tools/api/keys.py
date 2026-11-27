#!/usr/bin/env python3
"""Press keys through the diagnostic API actions of examples/haverland-rce.yaml.

Usage: keys.py HOST STEP [STEP...]
Steps:  KEY[:ms]   press a key (ok, up, prog, down, manual, left, power), 150 ms by default,
                   then wait 1.2 s
        wait:S     wait S seconds
        trace=1    log every decoded panel frame (trace=0 to stop)
Example (open the menu and walk it): keys.py radiator.local trace=1 prog:2100 wait:2 up up ok

Watch the result in the logs (`esphome logs`). The API key comes from $ESPHOME_API_KEY or
--secrets FILE, as in status.py.
"""
import argparse
import asyncio

from aioesphomeapi import APIClient

from status import api_key


async def main(args):
    client = APIClient(args.host, 6053, None, noise_psk=api_key(args.secrets))
    await client.connect(login=True)
    _, services = await client.list_entities_services()
    svc = {s.name: s for s in services}
    for step in args.steps:
        if step.startswith("trace="):
            await client.execute_service(svc["trace_panel"], {"enabled": step.endswith("1")})
            await asyncio.sleep(0.3)
        elif step.startswith("wait:"):
            await asyncio.sleep(float(step[5:]))
        else:
            key, _, ms = step.partition(":")
            ms = int(ms) if ms else 150
            await client.execute_service(svc["press_key"], {"key": key, "ms": ms})
            await asyncio.sleep(ms / 1000 + 1.2)
        print("done:", step, flush=True)
    await client.disconnect()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("host")
    p.add_argument("steps", nargs="+")
    p.add_argument("--secrets", help="ESPHome secrets.yaml with api_encryption_key")
    asyncio.run(main(p.parse_args()))
