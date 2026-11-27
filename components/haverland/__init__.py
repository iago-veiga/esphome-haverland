"""Haverland RC-E electric radiators (MARSAN-05 controller board) with an ESP32-S3 on top.

The ESP32 reads the original panel (display, LEDs, relay) and presses its keys through
optocouplers; the factory thermostat keeps doing its job. Hardware: hardware/README.md.
"""

import esphome.codegen as cg

CODEOWNERS = ["@iago-veiga"]

haverland_ns = cg.esphome_ns.namespace("haverland")
