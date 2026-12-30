import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_BATTERY_LEVEL,
    CONF_BATTERY_VOLTAGE,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
    UNIT_MILLIAMP,
    UNIT_PERCENT,
    UNIT_VOLT,
)

from . import CONF_BQ25896_ID, BQ25896

DEPENDENCIES = ["bq25896"]

CONF_SYSTEM_VOLTAGE = "system_voltage"
CONF_VBUS_VOLTAGE = "vbus_voltage"
CONF_CHARGE_CURRENT = "charge_current"
CONF_TS_TEMPERATURE = "ts_temperature"
CONF_TS_PULLUP = "pullup"
CONF_TS_PARALLEL = "parallel"
CONF_NTC_R25 = "ntc_r25"
CONF_NTC_BETA = "ntc_beta"

VOLT_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_VOLT,
    device_class=DEVICE_CLASS_VOLTAGE,
    accuracy_decimals=2,
    state_class=STATE_CLASS_MEASUREMENT,
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_BQ25896_ID): cv.use_id(BQ25896),
        cv.Optional(CONF_BATTERY_VOLTAGE): VOLT_SCHEMA,
        cv.Optional(CONF_SYSTEM_VOLTAGE): VOLT_SCHEMA,
        cv.Optional(CONF_VBUS_VOLTAGE): VOLT_SCHEMA,
        cv.Optional(CONF_CHARGE_CURRENT): sensor.sensor_schema(
            unit_of_measurement=UNIT_MILLIAMP,
            device_class=DEVICE_CLASS_CURRENT,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # Temperatura de la NTC del pin TS, calculada del porcentaje TS/REGN que mide el ADC.
        # Divisor: REGN - pullup - TS - (parallel || NTC) - GND. Valores de TI para una NTC de 10 kΩ.
        cv.Optional(CONF_TS_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            device_class=DEVICE_CLASS_TEMPERATURE,
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
        ).extend(
            {
                cv.Optional(CONF_TS_PULLUP, default=5230): cv.positive_float,
                cv.Optional(CONF_TS_PARALLEL, default=30100): cv.positive_float,
                cv.Optional(CONF_NTC_R25, default=10000): cv.positive_float,
                cv.Optional(CONF_NTC_BETA, default=3380): cv.positive_float,
            }
        ),
        cv.Optional(CONF_BATTERY_LEVEL): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            device_class=DEVICE_CLASS_BATTERY,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_BQ25896_ID])
    for key, setter in (
        (CONF_BATTERY_VOLTAGE, hub.set_battery_voltage_sensor),
        (CONF_SYSTEM_VOLTAGE, hub.set_system_voltage_sensor),
        (CONF_VBUS_VOLTAGE, hub.set_vbus_voltage_sensor),
        (CONF_CHARGE_CURRENT, hub.set_charge_current_sensor),
        (CONF_BATTERY_LEVEL, hub.set_battery_level_sensor),
    ):
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(setter(sens))
    if CONF_TS_TEMPERATURE in config:
        conf = config[CONF_TS_TEMPERATURE]
        sens = await sensor.new_sensor(conf)
        cg.add(
            hub.set_ts_temperature_sensor(
                sens, conf[CONF_TS_PULLUP], conf[CONF_TS_PARALLEL], conf[CONF_NTC_R25], conf[CONF_NTC_BETA]
            )
        )
