"""Shared build-time checks and Bluetooth limits for the esphome-euc components.

Loaded automatically by every device component; it has no options of its own.
"""

from dataclasses import dataclass, field

from esphome.components import (
    binary_sensor,
    button,
    number,
    sensor,
    switch,
    text_sensor,
)
from esphome.components.esp32 import add_idf_sdkconfig_option, get_esp32_variant
from esphome.components.esp32.const import (
    VARIANT_ESP32C2,
    VARIANT_ESP32C3,
    VARIANT_ESP32C5,
    VARIANT_ESP32C6,
    VARIANT_ESP32C61,
    VARIANT_ESP32H2,
    VARIANT_ESP32S3,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEVICE_ID,
    CONF_MAX_CONNECTIONS,
    CONF_NAME,
    STATE_CLASS_MEASUREMENT,
)
from esphome.core import CORE
import esphome.final_validate as fv

DEPENDENCIES = ["esp32", "ble_client"]

CONFIG_SCHEMA = cv.Schema({})

# Bluedroid registers one GATT application per client and has room for six of them next to
# the ones ESPHome itself uses.
MAX_BLE_CLIENTS = 6

# The controller's own connection limit is a separate option on these chips, and ESPHome only
# sets the one of the original ESP32.
NIMBLE_CONTROLLER_VARIANTS = (
    VARIANT_ESP32C2,
    VARIANT_ESP32C5,
    VARIANT_ESP32C6,
    VARIANT_ESP32C61,
    VARIANT_ESP32H2,
)
MAX_ACT_VARIANTS = (VARIANT_ESP32C3, VARIANT_ESP32S3)
MAX_ACT_LIMIT = 10

_KEY_MAX_CONNECTIONS = "euc_core_max_connections"

ENTITY_PLATFORMS = [
    "binary_sensor",
    "button",
    "number",
    "sensor",
    "switch",
    "text_sensor",
]


@dataclass(frozen=True)
class Entity:
    """One entity of a device component.

    `slot` is the C++ enumerator of a read-only entity; entities that act on the device have
    none and are wired by hand in the component's to_code.
    """

    platform: str
    name: str
    slot: str = ""
    options: dict = field(default_factory=dict)
    # False: the entity is created only when the user's YAML asks for it. Used for commands
    # that have not been verified on real hardware.
    default: bool = True


def sensor_entity(name, slot, unit, device_class, decimals, **options):
    return Entity(
        "sensor",
        name,
        slot,
        {
            "unit_of_measurement": unit,
            "device_class": device_class,
            "accuracy_decimals": decimals,
            "state_class": STATE_CLASS_MEASUREMENT,
            **options,
        },
    )


_SCHEMAS = {
    "sensor": lambda options: sensor.sensor_schema(**options),
    "binary_sensor": lambda options: binary_sensor.binary_sensor_schema(**options),
    "text_sensor": lambda options: text_sensor.text_sensor_schema(**options),
    "switch": lambda options: switch.switch_schema(switch.ApplySwitch, **options),
    "number": lambda options: number.number_schema(number.ApplyNumber, **options),
    "button": lambda options: button.button_schema(button.ApplyButton, **options),
}


def entity_schema(entities):
    """Schema entries for a registry: one optional key per entity."""
    return {
        cv.Optional(key): _SCHEMAS[entity.platform](
            {k: v for k, v in entity.options.items() if v is not None}
        )
        for key, entity in entities.items()
    }


# Component option: id of a web_server sorting group. Every entity of the device is put into it,
# in registry order. An empty value means no group, so that a package can pass it through.
CONF_WEB_SERVER_SORTING_GROUP_ID = "web_server_sorting_group_id"


def expand_entities(entities):
    """Validator: fills in every entity that is not set to `false`: default name, sub-device
    and web_server sorting group."""

    def validator(config):
        config = dict(config)
        group = config.pop(CONF_WEB_SERVER_SORTING_GROUP_ID, None)
        for weight, (key, entity) in enumerate(entities.items(), start=1):
            value = config.get(key, {} if entity.default else False)
            if value is False:
                config.pop(key, None)
                continue
            if value is True or value is None:
                value = {}
            if not isinstance(value, dict):
                raise cv.Invalid("Expected entity options or false", path=[key])
            value = {CONF_NAME: entity.name, **value}
            if CONF_DEVICE_ID in config:
                value.setdefault(CONF_DEVICE_ID, config[CONF_DEVICE_ID])
            if group:
                value.setdefault(
                    "web_server", {"sorting_group_id": group, "sorting_weight": weight}
                )
            config[key] = value
        return config

    return validator


async def create_slot_entities(config, entities, namespace, setters):
    """Create the read-only entities; `setters` maps a platform to the hub's slot setter."""
    creators = {
        "sensor": sensor.sub_sensors(config),
        "binary_sensor": binary_sensor.sub_binary_sensors(config),
        "text_sensor": text_sensor.sub_text_sensors(config),
    }
    for key, entity in entities.items():
        if not entity.slot:
            continue
        slot = getattr(namespace, entity.slot)
        setter = setters[entity.platform]
        await creators[entity.platform](
            key, lambda obj, slot=slot, setter=setter: setter(slot, obj)
        )


def _final_validate(config):
    full = fv.full_config.get()
    clients = len(full.get("ble_client", []))
    if clients > MAX_BLE_CLIENTS:
        raise cv.Invalid(
            f"{clients} Bluetooth devices are configured, but one ESP32 can hold at most "
            f"{MAX_BLE_CLIENTS} connections. Move some devices to a second ESP32."
        )
    max_connections = full.get("esp32_ble", {}).get(CONF_MAX_CONNECTIONS, 3)
    if clients > max_connections:
        raise cv.Invalid(
            f"{clients} Bluetooth devices are configured, but only {max_connections} connections "
            f"are enabled. Add to your configuration:\n\n"
            f"esp32_ble:\n  max_connections: {clients}\n"
        )
    CORE.data[_KEY_MAX_CONNECTIONS] = max_connections
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    max_connections = CORE.data[_KEY_MAX_CONNECTIONS]
    variant = get_esp32_variant()
    if variant in NIMBLE_CONTROLLER_VARIANTS:
        add_idf_sdkconfig_option("CONFIG_BT_LE_MAX_CONNECTIONS", max_connections)
    elif variant in MAX_ACT_VARIANTS:
        # Counts connections plus scanning and advertising.
        add_idf_sdkconfig_option(
            "CONFIG_BT_CTRL_BLE_MAX_ACT", min(max_connections + 2, MAX_ACT_LIMIT)
        )
