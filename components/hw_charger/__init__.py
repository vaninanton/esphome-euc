"""GULI HW Smart Charger.

The component owns the BLE link and creates its own entities from ENTITIES below. In YAML every
entity key accepts the usual options of its platform (name, icon, filters, ...) or `false` to leave
the entity out.
"""

import hashlib

import esphome.codegen as cg
from esphome.components import (
    binary_sensor,
    ble_client,
    button,
    number,
    switch,
    text_sensor,
)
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
    CONF_MAX_CURRENT,
    CONF_MAX_VOLTAGE,
    CONF_PASSWORD,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_ENERGY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
    UNIT_WATT_HOURS,
)

AUTO_LOAD = ["euc_core", *ENTITY_PLATFORMS]
DEPENDENCIES = ["ble_client"]
MULTI_CONF = True

hw_charger_ns = cg.esphome_ns.namespace("hw_charger")
HwCharger = hw_charger_ns.class_(
    "HwCharger", ble_client.BLEClientNode, cg.PollingComponent
)

# Lowest setpoints offered in the UI; the upper ends come from max_voltage / max_current.
MIN_VOLTAGE = 50.0
MIN_CURRENT = 0.5
# Auto-stop threshold; keep in step with hw_charger.cpp.
MIN_SHUTDOWN_CURRENT = 0.1
MAX_SHUTDOWN_CURRENT = 5.0

DIAGNOSTIC = {"entity_category": ENTITY_CATEGORY_DIAGNOSTIC}
CONFIG = {"entity_category": ENTITY_CATEGORY_CONFIG}

# Keys are YAML keys and, with the sub-device, form the Home Assistant unique ids: public API.
ENTITIES = {
    "output_voltage": sensor_entity(
        "Output voltage", "SENSOR_OUTPUT_VOLTAGE", UNIT_VOLT, DEVICE_CLASS_VOLTAGE, 2
    ),
    "output_current": sensor_entity(
        "Output current", "SENSOR_OUTPUT_CURRENT", UNIT_AMPERE, DEVICE_CLASS_CURRENT, 2
    ),
    "output_power": sensor_entity(
        "Output power", "SENSOR_OUTPUT_POWER", UNIT_WATT, DEVICE_CLASS_POWER, 0
    ),
    "input_voltage": sensor_entity(
        "Input voltage", "SENSOR_INPUT_VOLTAGE", UNIT_VOLT, DEVICE_CLASS_VOLTAGE, 1
    ),
    "input_current": sensor_entity(
        "Input current", "SENSOR_INPUT_CURRENT", UNIT_AMPERE, DEVICE_CLASS_CURRENT, 2
    ),
    "input_power": sensor_entity(
        "Input power", "SENSOR_INPUT_POWER", UNIT_WATT, DEVICE_CLASS_POWER, 0
    ),
    "temperature": sensor_entity(
        "Temperature", "SENSOR_TEMPERATURE", UNIT_CELSIUS, DEVICE_CLASS_TEMPERATURE, 1
    ),
    "temperature_2": sensor_entity(
        "Temperature 2", "SENSOR_TEMPERATURE_2", UNIT_CELSIUS, DEVICE_CLASS_TEMPERATURE, 1
    ),
    "efficiency": sensor_entity(
        "Efficiency", "SENSOR_EFFICIENCY", UNIT_PERCENT, None, 1, icon="mdi:percent"
    ),
    "charged_capacity": sensor_entity(
        "Charged capacity",
        "SENSOR_CHARGED_CAPACITY",
        "Ah",
        None,
        2,
        icon="mdi:battery-plus",
        state_class=STATE_CLASS_TOTAL_INCREASING,
    ),
    "charged_energy": sensor_entity(
        "Charged energy",
        "SENSOR_CHARGED_ENERGY",
        UNIT_WATT_HOURS,
        DEVICE_CLASS_ENERGY,
        1,
        state_class=STATE_CLASS_TOTAL_INCREASING,
    ),
    "connected": Entity(
        "binary_sensor",
        "Connected",
        options={"device_class": DEVICE_CLASS_CONNECTIVITY, **DIAGNOSTIC},
    ),
    "firmware_version": Entity(
        "text_sensor", "Firmware version", options={"icon": "mdi:chip", **DIAGNOSTIC}
    ),
    "hardware_version": Entity(
        "text_sensor",
        "Hardware version",
        options={"icon": "mdi:expansion-card", **DIAGNOSTIC},
    ),
    # Nothing is sent at boot: the switches follow the state reported by the charger.
    "output": Entity(
        "switch",
        "Output",
        options={"icon": "mdi:power-plug", "default_restore_mode": "DISABLED"},
    ),
    "auto_stop": Entity(
        "switch",
        "Auto-stop",
        options={
            "icon": "mdi:battery-check",
            "default_restore_mode": "DISABLED",
            **CONFIG,
        },
    ),
    "target_voltage": Entity(
        "number",
        "Target voltage",
        options={
            "unit_of_measurement": UNIT_VOLT,
            "device_class": DEVICE_CLASS_VOLTAGE,
            **CONFIG,
        },
    ),
    "target_current": Entity(
        "number",
        "Target current",
        options={
            "unit_of_measurement": UNIT_AMPERE,
            "device_class": DEVICE_CLASS_CURRENT,
            **CONFIG,
        },
    ),
    "shutdown_current": Entity(
        "number",
        "Shutdown current",
        options={
            "unit_of_measurement": UNIT_AMPERE,
            "device_class": DEVICE_CLASS_CURRENT,
            "icon": "mdi:current-dc",
            **CONFIG,
        },
    ),
    "reset_counters": Entity(
        "button", "Reset counters", options={"icon": "mdi:counter", **CONFIG}
    ),
}

CONFIG_SCHEMA = cv.All(
    expand_entities(ENTITIES),
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(HwCharger),
            cv.Optional(CONF_DEVICE_ID): cv.sub_device_id,
            # Limits of the battery being charged. The charger's own limits say nothing about
            # the battery, so there are no defaults.
            cv.Required(CONF_MAX_VOLTAGE): cv.float_range(min=MIN_VOLTAGE, max=300.0),
            cv.Required(CONF_MAX_CURRENT): cv.float_range(min=MIN_CURRENT, max=100.0),
            cv.Optional(CONF_PASSWORD): cv.sensitive(cv.string_strict),
            **entity_schema(ENTITIES),
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.polling_component_schema("1s")),
)


async def to_code(config):
    var = await ble_client.new_ble_node_component(config)
    parent = config[CONF_ID]
    cg.add(var.set_limits(config[CONF_MAX_VOLTAGE], config[CONF_MAX_CURRENT]))
    if config.get(CONF_PASSWORD):
        # The charger compares hashes, so only the hash goes into the firmware.
        digest = hashlib.md5(config[CONF_PASSWORD].encode()).hexdigest().upper()
        cg.add(var.set_password_hash(digest))

    await create_slot_entities(config, ENTITIES, hw_charger_ns, {"sensor": var.set_sensor})
    await binary_sensor.sub_binary_sensors(config)(
        "connected", var.set_connected_binary_sensor
    )
    texts = text_sensor.sub_text_sensors(config)
    await texts("firmware_version", var.set_firmware_version_text_sensor)
    await texts("hardware_version", var.set_hardware_version_text_sensor)

    switches = switch.sub_switches(config, parent=parent)
    await switches(
        "output", var.set_output_switch, apply="set_output(state)", publish="on_success"
    )
    await switches(
        "auto_stop",
        var.set_auto_stop_switch,
        apply="set_auto_stop(state)",
        publish="on_success",
    )
    numbers = number.sub_numbers(config, parent=parent)
    await numbers(
        "target_voltage",
        var.set_voltage_number,
        min_value=MIN_VOLTAGE,
        max_value=config[CONF_MAX_VOLTAGE],
        step=0.1,
        apply="set_voltage(value)",
    )
    await numbers(
        "target_current",
        var.set_current_number,
        min_value=MIN_CURRENT,
        max_value=config[CONF_MAX_CURRENT],
        step=0.5,
        apply="set_current(value)",
    )
    await numbers(
        "shutdown_current",
        var.set_shutdown_current_number,
        min_value=MIN_SHUTDOWN_CURRENT,
        max_value=MAX_SHUTDOWN_CURRENT,
        step=0.1,
        apply="set_shutdown_current(value)",
    )
    buttons = button.sub_buttons(config, parent=parent)
    await buttons("reset_counters", None, apply="clear_counters()")
