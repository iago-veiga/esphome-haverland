from esphome import automation
import esphome.codegen as cg
from esphome.components import binary_sensor, climate, sensor, switch, text_sensor
from esphome.components.esp32 import VARIANT_ESP32S3, only_on_variant

try:  # ESPHome 2025.x and later trim unused ESP-IDF components
    from esphome.components.esp32 import include_builtin_idf_component
except ImportError:  # older ESPHome builds every component
    include_builtin_idf_component = None
import esphome.config_validation as cv
from esphome.const import (
    CONF_DURATION,
    CONF_ID,
    CONF_KEY,
    CONF_POWER,
    CONF_TEMPERATURE,
    DEVICE_CLASS_HEAT,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
    UNIT_WATT,
)

from . import haverland_ns

AUTO_LOAD = ["sensor", "binary_sensor", "switch", "text_sensor"]
DEPENDENCIES = ["esp32"]

HaverlandClimate = haverland_ns.class_("HaverlandClimate", climate.Climate, cg.Component)
HaverlandSwitch = haverland_ns.class_("HaverlandSwitch", switch.Switch)
SwitchKind = HaverlandSwitch.enum("Kind")

CONF_HEATER_POWER = "heater_power"
CONF_RESTORE_AFTER_POWER_LOSS = "restore_after_power_loss"
CONF_RELAY = "relay"
CONF_HEAT_DEMAND = "heat_demand"
CONF_DISPLAY = "display"
CONF_PANEL_STATE = "panel_state"
CONF_PINS = "pins"
CONF_TEMPERATURE_TIMEOUT = "temperature_timeout"
CONF_ROOM_TEMPERATURE_SENSOR = "room_temperature_sensor"
CONF_ROOM_TEMPERATURE_MODE = "room_temperature_mode"
CONF_ENABLED = "enabled"
CONF_DISPLAY_LIGHT = "display_light"
CONF_TEMPERATURE_PEEK = "temperature_peek"
CONF_TEMPERATURE_PEEK_INTERVAL = "temperature_peek_interval"

# Panel inputs are read in one go from GPIO_IN_REG, so they must be GPIO 0-31. On the
# ESP32-S3, 0 and 3 are strapping pins, 19/20 are the native USB and 26-32 belong to the
# flash/PSRAM.
INPUT_PINS = [1, 2, *range(4, 19), 21]
# Key outputs: the above plus 38-42 and 47/48 (43/44 are the UART0 log, 45/46 strapping,
# 33-37 the octal PSRAM of the N8R8/N16R8 modules).
OUTPUT_PINS = [*INPUT_PINS, 38, 39, 40, 41, 42, 47, 48]

INPUTS = {  # option: default GPIO, in the order of set_input_pins()
    "d1": 8,
    "led_prog": 9,
    "led_manual": 10,
    "led_comfort": 11,
    "led_eco": 12,
    "relay": 13,
}
KEYS = {  # option: (key name for haverland.press_key, default GPIO)
    "key_ok": ("ok", 1),
    "key_up": ("up", 2),
    "key_prog": ("prog", 42),
    "key_down": ("down", 41),
    "key_manual": ("manual", 40),
    "key_left": ("left", 39),
    "key_power": ("power", 21),
}
DEFAULT_SEGMENTS = [4, 5, 6, 7, 15, 16, 17, 18]


def _input_pin(value):
    return cv.one_of(*INPUT_PINS, int=True)(value)


def _output_pin(value):
    return cv.one_of(*OUTPUT_PINS, int=True)(value)


def _peek_interval(config):
    # The peek must come before the reading is dropped, with time to spare for the peek itself.
    timeout = config[CONF_TEMPERATURE_TIMEOUT].total_milliseconds
    interval = config[CONF_TEMPERATURE_PEEK_INTERVAL].total_milliseconds
    if CONF_TEMPERATURE_PEEK in config and timeout != 0 and interval + 60000 > timeout:
        raise cv.Invalid(
            f"'{CONF_TEMPERATURE_PEEK_INTERVAL}' must be at least 1 min shorter than "
            f"'{CONF_TEMPERATURE_TIMEOUT}'"
        )
    return config


def _unique_pins(config):
    used = list(config["segments"]) + [config[k] for k in INPUTS] + [config[k] for k in KEYS]
    dupes = sorted({p for p in used if used.count(p) > 1})
    if dupes:
        raise cv.Invalid(f"GPIO used twice in 'pins': {dupes}")
    return config


PINS_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Optional("segments", default=DEFAULT_SEGMENTS): cv.All(
                cv.ensure_list(_input_pin), cv.Length(min=8, max=8)
            ),
            **{cv.Optional(k, default=d): _input_pin for k, d in INPUTS.items()},
            **{cv.Optional(k, default=d): _output_pin for k, (_, d) in KEYS.items()},
        }
    ),
    _unique_pins,
)

CONFIG_SCHEMA = cv.All(
    climate.climate_schema(HaverlandClimate)
    .extend(
        {
            # Rated power: with the relay closed the radiator draws this (RC8E = 1000 W).
            cv.Optional(CONF_HEATER_POWER, default=1000): cv.positive_float,
            # After a power cut the board comes back in standby: put back the last state.
            cv.Optional(CONF_RESTORE_AFTER_POWER_LOSS, default=True): cv.boolean,
            cv.Optional(CONF_PINS, default={}): PINS_SCHEMA,
            # The panel shows the room temperature only while the radiator is on.
            cv.Optional(CONF_TEMPERATURE_TIMEOUT, default="10min"): cv.positive_time_period_milliseconds,
            # Another room sensor for the climate entity (e.g. platform: homeassistant).
            cv.Optional(CONF_ROOM_TEMPERATURE_SENSOR): cv.use_id(sensor.Sensor),
            cv.Optional(CONF_ROOM_TEMPERATURE_MODE, default="fallback"): cv.one_of(
                "fallback", "always", lower=True
            ),
            cv.Optional(CONF_TEMPERATURE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CELSIUS,
                accuracy_decimals=1,
                device_class=DEVICE_CLASS_TEMPERATURE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_POWER): sensor.sensor_schema(
                unit_of_measurement=UNIT_WATT,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_POWER,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_RELAY): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_HEAT,
            ),
            cv.Optional(CONF_HEAT_DEMAND): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_HEAT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_DISPLAY): text_sensor.text_sensor_schema(
                icon="mdi:numeric",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_PANEL_STATE): text_sensor.text_sensor_schema(
                icon="mdi:radiator",
            ),
            # The display light (left key). Saved on the ESP; also follows the panel by hand.
            cv.Optional(CONF_DISPLAY_LIGHT): switch.switch_schema(
                HaverlandSwitch,
                icon="mdi:monitor-shimmer",
                entity_category=ENTITY_CATEGORY_CONFIG,
                default_restore_mode="DISABLED",
            ),
            # With the light off, turn it on for a moment every so often to read the temperature.
            cv.Optional(CONF_TEMPERATURE_PEEK): switch.switch_schema(
                HaverlandSwitch,
                icon="mdi:thermometer-check",
                entity_category=ENTITY_CATEGORY_CONFIG,
                default_restore_mode="DISABLED",
            ),
            cv.Optional(CONF_TEMPERATURE_PEEK_INTERVAL, default="5min"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(minutes=1)),
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    _peek_interval,
    only_on_variant(supported=[VARIANT_ESP32S3]),
)


async def to_code(config):
    # The key presses are timed with a gptimer (driver/gptimer.h). ESP-IDF 6
    # (ESPHome 2026.12) leaves esp_driver_gptimer out unless a component asks.
    if include_builtin_idf_component is not None:
        include_builtin_idf_component("esp_driver_gptimer")

    var = await climate.new_climate(config)
    await cg.register_component(var, config)

    cg.add(var.set_heater_power(config[CONF_HEATER_POWER]))
    cg.add(var.set_restore_after_power_loss(config[CONF_RESTORE_AFTER_POWER_LOSS]))

    cg.add(var.set_temperature_timeout(config[CONF_TEMPERATURE_TIMEOUT]))
    if CONF_ROOM_TEMPERATURE_SENSOR in config:
        room = await cg.get_variable(config[CONF_ROOM_TEMPERATURE_SENSOR])
        cg.add(var.set_room_temperature_sensor(room, config[CONF_ROOM_TEMPERATURE_MODE] == "always"))

    pins = config[CONF_PINS]
    for i, gpio in enumerate(pins["segments"]):
        cg.add(var.set_segment_pin(i, gpio))
    cg.add(var.set_input_pins(*(pins[k] for k in INPUTS)))
    for i, k in enumerate(KEYS):
        cg.add(var.set_key_pin(i, pins[k]))

    if conf := config.get(CONF_TEMPERATURE):
        cg.add(var.set_temperature_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_POWER):
        cg.add(var.set_power_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_RELAY):
        cg.add(var.set_relay_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_HEAT_DEMAND):
        cg.add(var.set_heat_demand_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_DISPLAY):
        cg.add(var.set_display_sensor(await text_sensor.new_text_sensor(conf)))
    if conf := config.get(CONF_PANEL_STATE):
        cg.add(var.set_panel_state_sensor(await text_sensor.new_text_sensor(conf)))
    if conf := config.get(CONF_DISPLAY_LIGHT):
        sw = await switch.new_switch(conf)
        cg.add(sw.set_parent(var, SwitchKind.LIGHT))
        cg.add(var.set_display_light_switch(sw))
    if conf := config.get(CONF_TEMPERATURE_PEEK):
        sw = await switch.new_switch(conf)
        cg.add(sw.set_parent(var, SwitchKind.PEEK))
        cg.add(var.set_temperature_peek_switch(sw))
        cg.add(var.set_temperature_peek_interval(config[CONF_TEMPERATURE_PEEK_INTERVAL]))


# Diagnostic actions: press a key by hand, and log every panel frame.
automation.register_apply_action(
    "haverland.press_key",
    cv.Schema(
        {
            cv.Required(CONF_ID): cv.use_id(HaverlandClimate),
            cv.Required(CONF_KEY): cv.templatable(
                cv.one_of(*(name for name, _ in KEYS.values()), lower=True)
            ),
            cv.Optional(CONF_DURATION, default="150ms"): cv.templatable(
                cv.All(
                    cv.positive_time_period_milliseconds,
                    cv.Range(min=cv.TimePeriod(milliseconds=50), max=cv.TimePeriod(seconds=10)),
                )
            ),
        }
    ),
    automation.ApplyCall(
        "press_key({}, {})", ((CONF_KEY, cg.std_string), (CONF_DURATION, cg.uint32))
    ),
)

automation.register_apply_action(
    "haverland.set_trace",
    cv.Schema(
        {
            cv.Required(CONF_ID): cv.use_id(HaverlandClimate),
            cv.Required(CONF_ENABLED): cv.templatable(cv.boolean),
        }
    ),
    automation.ApplyField(CONF_ENABLED, "set_trace", cg.bool_),
)
