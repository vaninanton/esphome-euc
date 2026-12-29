"""Fodsports FX7 headsets: battery level, presence and signal strength.

All headsets share one BLE client; the hub connects to one headset at a time. In YAML every entity
key of a headset accepts the usual options of its platform (name, icon, filters, ...) or `false`
to leave the entity out.
"""

import esphome.codegen as cg
from esphome.components import binary_sensor, ble_client, esp32_ble_tracker, sensor
from esphome.components.euc_core import (
    ENTITY_PLATFORMS,
    Entity,
    entity_schema,
    expand_entities,
    sensor_entity,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEVICE_ID,
    CONF_ID,
    CONF_MAC_ADDRESS,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_PRESENCE,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    UNIT_DECIBEL_MILLIWATT,
    UNIT_PERCENT,
)

AUTO_LOAD = ["euc_core", *ENTITY_PLATFORMS]
DEPENDENCIES = ["ble_client", "esp32_ble_tracker"]

CONF_HEADSETS = "headsets"

fodsports_fx7_ns = cg.esphome_ns.namespace("fodsports_fx7")
FodsportsFx7 = fodsports_fx7_ns.class_(
    "FodsportsFx7",
    ble_client.BLEClientNode,
    esp32_ble_tracker.ESPBTDeviceListener,
    cg.PollingComponent,
)
Fx7Headset = fodsports_fx7_ns.class_("Fx7Headset")

# Keys are YAML keys and, with the sub-device, form the Home Assistant unique ids: public API.
ENTITIES = {
    "battery": sensor_entity("Battery", "", UNIT_PERCENT, DEVICE_CLASS_BATTERY, 0),
    "rssi": sensor_entity(
        "Signal",
        "",
        UNIT_DECIBEL_MILLIWATT,
        DEVICE_CLASS_SIGNAL_STRENGTH,
        0,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    "present": Entity(
        "binary_sensor", "Present", options={"device_class": DEVICE_CLASS_PRESENCE}
    ),
}

HEADSET_SCHEMA = cv.All(
    expand_entities(ENTITIES),
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Fx7Headset),
            cv.Required(CONF_MAC_ADDRESS): cv.mac_address,
            cv.Optional(CONF_DEVICE_ID): cv.sub_device_id,
            **entity_schema(ENTITIES),
        }
    ),
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(FodsportsFx7),
            cv.Required(CONF_HEADSETS): cv.All(
                cv.ensure_list(HEADSET_SCHEMA), cv.Length(min=1)
            ),
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(esp32_ble_tracker.ESP_BLE_DEVICE_SCHEMA)
    .extend(cv.polling_component_schema("1s"))
)


async def to_code(config):
    var = await ble_client.new_ble_node_component(config)
    await esp32_ble_tracker.register_ble_device(var, config)
    for conf in config[CONF_HEADSETS]:
        headset = cg.new_Pvariable(conf[CONF_ID], conf[CONF_MAC_ADDRESS].as_hex)
        sensors = sensor.sub_sensors(conf)
        await sensors("battery", headset.set_battery_sensor)
        await sensors("rssi", headset.set_rssi_sensor)
        await binary_sensor.sub_binary_sensors(conf)(
            "present", headset.set_present_binary_sensor
        )
        cg.add(var.add_headset(headset))
