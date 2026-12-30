import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    DEVICE_CLASS_SIGNAL_STRENGTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_DECIBEL_MILLIWATT,
)

from . import CONF_CUBO_ROOM_ID, CuboRoom

DEPENDENCIES = ["cubo_room"]

CONF_RSSI = "rssi"
CONF_ROOM_BEACON = "room_beacon"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_CUBO_ROOM_ID): cv.use_id(CuboRoom),
        # Señal filtrada de la baliza más fuerte de la habitación actual.
        cv.Optional(CONF_RSSI): sensor.sensor_schema(
            unit_of_measurement=UNIT_DECIBEL_MILLIWATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        # Minor de la baliza `auto_ibeacon` de la habitación actual; vacío si la habitación no es
        # de una de esas balizas (no se oye ninguna, o ganó una aprendida por MAC).
        cv.Optional(CONF_ROOM_BEACON): sensor.sensor_schema(
            accuracy_decimals=0,
            icon="mdi:map-marker-radius",
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_CUBO_ROOM_ID])
    if CONF_RSSI in config:
        sens = await sensor.new_sensor(config[CONF_RSSI])
        cg.add(hub.set_rssi_sensor(sens))
    if CONF_ROOM_BEACON in config:
        sens = await sensor.new_sensor(config[CONF_ROOM_BEACON])
        cg.add(hub.set_room_beacon_sensor(sens))
