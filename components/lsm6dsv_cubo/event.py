import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import event

from . import CONF_LSM6DSV_CUBO_ID, LSM6DSVCubo, lsm6dsv_cubo_ns

DEPENDENCIES = ["lsm6dsv_cubo"]

GestureEvent = lsm6dsv_cubo_ns.class_("GestureEvent", event.Event)

# Tipos de evento que el hub puede disparar. Los deslizamientos ya salen vistos desde la persona:
# adelante, atrás, izquierda y derecha son los mismos con cualquier cara y cualquier giro.
GESTURE_TYPES = [
    "rotate_cw",
    "rotate_ccw",
    "slide_forward",
    "slide_back",
    "slide_left",
    "slide_right",
    "tap",
    "face_changed",  # firmware viejo: sin la cara; HA tenía que esperar el sensor Face Number
    "shake",
    # Cara que quedó arriba, en el mismo evento: HA no espera al sensor (que llega agrupado, después).
    "face_x_plus",
    "face_x_minus",
    "face_y_plus",
    "face_y_minus",
    "face_z_plus",
    "face_z_minus",
]

CONFIG_SCHEMA = event.event_schema(GestureEvent, icon="mdi:gesture").extend(
    {cv.GenerateID(CONF_LSM6DSV_CUBO_ID): cv.use_id(LSM6DSVCubo)}
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_LSM6DSV_CUBO_ID])
    var = await event.new_event(config, event_types=GESTURE_TYPES)
    cg.add(hub.set_gesture_event(var))
