# API scripts

Small helpers to drive the radiator through the ESPHome native API from a terminal, the same
way Home Assistant does. Useful to test changes and to explore the panel.

```sh
pip install aioesphomeapi pyyaml
export ESPHOME_API_KEY='…'               # or pass --secrets path/to/secrets.yaml

./status.py radiator.local               # every entity
./status.py radiator.local heat 21.5     # manual mode at 21.5 °C, wait 15 s, print
./status.py radiator.local auto          # program mode
./status.py radiator.local off

./keys.py radiator.local trace=1 left wait:3 up    # display off, then on again
./keys.py radiator.local prog:2100 wait:2 up up    # open the menu and move through it
```

`keys.py` needs the `press_key` and `trace_panel` API actions of
[examples/haverland-rce.yaml](../../examples/haverland-rce.yaml). Follow what happens with
`esphome logs your-config.yaml`.

Without Python on the host, run them inside the ESPHome image, which has both libraries:

```sh
docker run --rm --network host -e ESPHOME_API_KEY -v "$PWD":/work -w /work \
  --entrypoint python3 ghcr.io/esphome/esphome tools/api/status.py radiator.local
```
