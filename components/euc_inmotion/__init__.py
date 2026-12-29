"""Inmotion V11 (Inmotion V2 protocol).

The component owns the BLE link and creates its own entities from ENTITIES below. In YAML every
entity key accepts the usual options of its platform (name, icon, filters, ...) or `false` to leave
the entity out. The headlight switch and the beep button are known only from other apps' code and
exist only when asked for (`headlight: {}`, `beep: {}`).
"""

import esphome.codegen as cg
from esphome.components import ble_client, button, switch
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
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_BATTERY_CHARGING,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_SPEED,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_KILOMETER,
    UNIT_KILOMETER_PER_HOUR,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
)

AUTO_LOAD = ["euc_core", *ENTITY_PLATFORMS]
DEPENDENCIES = ["ble_client"]
MULTI_CONF = True

euc_inmotion_ns = cg.esphome_ns.namespace("euc_inmotion")
EucInmotion = euc_inmotion_ns.class_(
    "EucInmotion", ble_client.BLEClientNode, cg.PollingComponent
)

DIAGNOSTIC = {"entity_category": ENTITY_CATEGORY_DIAGNOSTIC}

# Keys are YAML keys and, with the sub-device, form the Home Assistant unique ids: public API.
ENTITIES = {
    "voltage": sensor_entity("Voltage", "SENSOR_VOLTAGE", UNIT_VOLT, DEVICE_CLASS_VOLTAGE, 2),
    "current": sensor_entity("Current", "SENSOR_CURRENT", UNIT_AMPERE, DEVICE_CLASS_CURRENT, 2),
    "battery": sensor_entity("Battery", "SENSOR_BATTERY", UNIT_PERCENT, DEVICE_CLASS_BATTERY, 0),
    "speed": sensor_entity(
        "Speed", "SENSOR_SPEED", UNIT_KILOMETER_PER_HOUR, DEVICE_CLASS_SPEED, 1
    ),
    "power": sensor_entity("Power", "SENSOR_POWER", UNIT_WATT, DEVICE_CLASS_POWER, 0),
    "total_distance": sensor_entity(
        "Total distance",
        "SENSOR_TOTAL_DISTANCE",
        UNIT_KILOMETER,
        DEVICE_CLASS_DISTANCE,
        1,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        icon="mdi:map-marker-distance",
    ),
    "mosfet_temperature": sensor_entity(
        "MOSFET temperature",
        "SENSOR_MOSFET_TEMPERATURE",
        UNIT_CELSIUS,
        DEVICE_CLASS_TEMPERATURE,
        0,
    ),
    "board_temperature": sensor_entity(
        "Board temperature",
        "SENSOR_BOARD_TEMPERATURE",
        UNIT_CELSIUS,
        DEVICE_CLASS_TEMPERATURE,
        0,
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
    "firmware_version": Entity(
        "text_sensor",
        "Firmware version",
        "TEXT_SENSOR_FIRMWARE_VERSION",
        {"icon": "mdi:chip", **DIAGNOSTIC},
    ),
    # Experimental: the commands are not verified on a real wheel, and the wheel reports no
    # trustworthy headlight state, so the switch shows what was last sent.
    "headlight": Entity(
        "switch",
        "Headlight",
        options={"icon": "mdi:car-light-high", "default_restore_mode": "DISABLED"},
        default=False,
    ),
    "beep": Entity("button", "Beep", options={"icon": "mdi:bullhorn"}, default=False),
}

CONFIG_SCHEMA = cv.All(
    expand_entities(ENTITIES),
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(EucInmotion),
            cv.Optional(CONF_DEVICE_ID): cv.sub_device_id,
            **entity_schema(ENTITIES),
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.polling_component_schema("1s")),
)


async def to_code(config):
    var = await ble_client.new_ble_node_component(config)
    parent = config[CONF_ID]

    await create_slot_entities(
        config,
        ENTITIES,
        euc_inmotion_ns,
        {
            "sensor": var.set_sensor,
            "binary_sensor": var.set_binary_sensor,
            "text_sensor": var.set_text_sensor,
        },
    )
    switches = switch.sub_switches(config, parent=parent)
    await switches(
        "headlight", None, apply="set_headlight(state)", publish="on_success"
    )
    buttons = button.sub_buttons(config, parent=parent)
    await buttons("beep", None, apply="beep()")
