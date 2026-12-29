"""Leaperkim (Veteran) and Nosfet wheels.

The component owns the BLE link and creates its own entities from ENTITIES below. In YAML every
entity key accepts the usual options of its platform (name, icon, filters, ...) or `false` to leave
the entity out.
"""

import esphome.codegen as cg
from esphome.components import ble_client, button, number, switch, time
from esphome.components.euc_core import (
    ENTITY_PLATFORMS,
    Entity,
    create_slot_entities,
    entity_schema,
    expand_entities,
    sensor_entity,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEVICE_ID,
    CONF_ID,
    CONF_TIME_ID,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_BATTERY_CHARGING,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_SPEED,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_KILOMETER,
    UNIT_KILOMETER_PER_HOUR,
    UNIT_PERCENT,
    UNIT_SECOND,
    UNIT_VOLT,
    UNIT_WATT,
)

AUTO_LOAD = ["euc_core", *ENTITY_PLATFORMS]
DEPENDENCIES = ["ble_client"]
MULTI_CONF = True

euc_leaperkim_ns = cg.esphome_ns.namespace("euc_leaperkim")
EucLeaperkim = euc_leaperkim_ns.class_(
    "EucLeaperkim", ble_client.BLEClientNode, cg.PollingComponent
)

# The charge limit is sent relative to a base that depends on the model (121 V on 30S, 145 V on
# 36S wheels), and each model accepts its own part of the 12 V above it. The entity range covers
# every supported model; the component rejects values outside the range of the connected wheel.
CHARGE_LIMIT_MIN = 121.0
CHARGE_LIMIT_MAX = 157.0


DIAGNOSTIC = {"entity_category": ENTITY_CATEGORY_DIAGNOSTIC}

# Keys are YAML keys and, with the sub-device, form the Home Assistant unique ids: public API.
ENTITIES = {
    "voltage": sensor_entity("Voltage", "SENSOR_VOLTAGE", UNIT_VOLT, DEVICE_CLASS_VOLTAGE, 2),
    "battery": sensor_entity("Battery", "SENSOR_BATTERY", UNIT_PERCENT, DEVICE_CLASS_BATTERY, 0),
    "speed": sensor_entity(
        "Speed", "SENSOR_SPEED", UNIT_KILOMETER_PER_HOUR, DEVICE_CLASS_SPEED, 1
    ),
    "trip_distance": sensor_entity(
        "Trip distance",
        "SENSOR_TRIP_DISTANCE",
        UNIT_KILOMETER,
        DEVICE_CLASS_DISTANCE,
        2,
        icon="mdi:map-marker-path",
    ),
    "total_distance": sensor_entity(
        "Total distance",
        "SENSOR_TOTAL_DISTANCE",
        UNIT_KILOMETER,
        DEVICE_CLASS_DISTANCE,
        1,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        icon="mdi:map-marker-distance",
    ),
    "phase_current": sensor_entity(
        "Phase current", "SENSOR_PHASE_CURRENT", UNIT_AMPERE, DEVICE_CLASS_CURRENT, 1
    ),
    "pwm": sensor_entity("PWM", "SENSOR_PWM", UNIT_PERCENT, None, 1, icon="mdi:sine-wave"),
    "power": sensor_entity("Power", "SENSOR_POWER", UNIT_WATT, DEVICE_CLASS_POWER, 0),
    "left_pack_current": sensor_entity(
        "Left pack current",
        "SENSOR_LEFT_PACK_CURRENT",
        UNIT_AMPERE,
        DEVICE_CLASS_CURRENT,
        2,
    ),
    "right_pack_current": sensor_entity(
        "Right pack current",
        "SENSOR_RIGHT_PACK_CURRENT",
        UNIT_AMPERE,
        DEVICE_CLASS_CURRENT,
        2,
    ),
    "temperature": sensor_entity(
        "Temperature", "SENSOR_TEMPERATURE", UNIT_CELSIUS, DEVICE_CLASS_TEMPERATURE, 1
    ),
    "controller_temperature": sensor_entity(
        "Controller temperature",
        "SENSOR_CONTROLLER_TEMPERATURE",
        UNIT_CELSIUS,
        DEVICE_CLASS_TEMPERATURE,
        1,
    ),
    "left_pack_temperature": sensor_entity(
        "Left pack temperature",
        "SENSOR_LEFT_PACK_TEMPERATURE",
        UNIT_CELSIUS,
        DEVICE_CLASS_TEMPERATURE,
        1,
    ),
    "right_pack_temperature": sensor_entity(
        "Right pack temperature",
        "SENSOR_RIGHT_PACK_TEMPERATURE",
        UNIT_CELSIUS,
        DEVICE_CLASS_TEMPERATURE,
        1,
    ),
    "cell_voltage_min": sensor_entity(
        "Cell voltage min",
        "SENSOR_CELL_VOLTAGE_MIN",
        UNIT_VOLT,
        DEVICE_CLASS_VOLTAGE,
        3,
        **DIAGNOSTIC,
    ),
    "cell_voltage_max": sensor_entity(
        "Cell voltage max",
        "SENSOR_CELL_VOLTAGE_MAX",
        UNIT_VOLT,
        DEVICE_CLASS_VOLTAGE,
        3,
        **DIAGNOSTIC,
    ),
    "cell_voltage_delta": sensor_entity(
        "Cell voltage delta",
        "SENSOR_CELL_VOLTAGE_DELTA",
        UNIT_VOLT,
        DEVICE_CLASS_VOLTAGE,
        3,
        **DIAGNOSTIC,
    ),
    "auto_off": sensor_entity(
        "Auto-off timer",
        "SENSOR_AUTO_OFF",
        UNIT_SECOND,
        DEVICE_CLASS_DURATION,
        0,
        **DIAGNOSTIC,
    ),
    "connected": Entity(
        "binary_sensor",
        "Connected",
        "BINARY_SENSOR_CONNECTED",
        {"device_class": DEVICE_CLASS_CONNECTIVITY, **DIAGNOSTIC},
    ),
    "charging": Entity(
        "binary_sensor",
        "Charging",
        "BINARY_SENSOR_CHARGING",
        {"device_class": DEVICE_CLASS_BATTERY_CHARGING},
    ),
    "model": Entity(
        "text_sensor", "Model", "TEXT_SENSOR_MODEL", {"icon": "mdi:unicycle", **DIAGNOSTIC}
    ),
    "firmware_version": Entity(
        "text_sensor",
        "Firmware version",
        "TEXT_SENSOR_FIRMWARE_VERSION",
        {"icon": "mdi:chip", **DIAGNOSTIC},
    ),
    # Nothing is sent at boot: the switch follows the state reported by the wheel.
    "headlight": Entity(
        "switch",
        "Headlight",
        options={"icon": "mdi:car-light-high", "default_restore_mode": "DISABLED"},
    ),
    "max_charge_voltage": Entity(
        "number",
        "Max charge voltage",
        options={
            "unit_of_measurement": UNIT_VOLT,
            "device_class": DEVICE_CLASS_VOLTAGE,
            "entity_category": ENTITY_CATEGORY_CONFIG,
            "icon": "mdi:battery-charging-high",
        },
    ),
    "reset_trip": Entity(
        "button",
        "Reset trip",
        options={"icon": "mdi:counter", "entity_category": ENTITY_CATEGORY_CONFIG},
    ),
    "beep": Entity("button", "Beep", options={"icon": "mdi:bullhorn"}),
    # Heard on Aero only.
    "chant": Entity("button", "Football chant", options={"icon": "mdi:soccer"}, default=False),
}

CONFIG_SCHEMA = cv.All(
    expand_entities(ENTITIES),
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(EucLeaperkim),
            cv.Optional(CONF_DEVICE_ID): cv.sub_device_id,
            # Sets the wheel's clock from this time source once after each connection.
            cv.Optional(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
            **entity_schema(ENTITIES),
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.polling_component_schema("1s")),
)


async def to_code(config):
    var = await ble_client.new_ble_node_component(config)
    parent = config[CONF_ID]
    if CONF_TIME_ID in config:
        cg.add(var.set_time(await cg.get_variable(config[CONF_TIME_ID])))

    await create_slot_entities(
        config,
        ENTITIES,
        euc_leaperkim_ns,
        {
            "sensor": var.set_sensor,
            "binary_sensor": var.set_binary_sensor,
            "text_sensor": var.set_text_sensor,
        },
    )

    switches = switch.sub_switches(config, parent=parent)
    await switches(
        "headlight",
        var.set_headlight_switch,
        apply="set_headlight(state)",
        publish="on_success",
    )
    numbers = number.sub_numbers(config, parent=parent)
    await numbers(
        "max_charge_voltage",
        var.set_max_charge_voltage_number,
        min_value=CHARGE_LIMIT_MIN,
        max_value=CHARGE_LIMIT_MAX,
        step=0.1,
        apply="set_max_charge_voltage(value)",
    )
    buttons = button.sub_buttons(config, parent=parent)
    await buttons("reset_trip", None, apply="reset_trip()")
    await buttons("beep", None, apply="beep()")
    await buttons("chant", None, apply="chant()")
