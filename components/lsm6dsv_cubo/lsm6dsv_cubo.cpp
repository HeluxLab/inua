#include "lsm6dsv_cubo.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include "esp_attr.h"

#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

#ifdef USE_ESP32
#include "esp_sleep.h"
#endif

#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif

#ifdef USE_CUBO_ULP
#include "cubo_ulp.h"
#endif

namespace esphome {
namespace lsm6dsv_cubo {

static const char *const TAG = "lsm6dsv_cubo";

// ---- registros de usuario (AN5763 / hoja de datos) ----
static const uint8_t REG_FUNC_CFG_ACCESS = 0x01;  // bit 7: acceso a la página de funciones embebidas
static const uint8_t REG_FIFO_CTRL3 = 0x09;       // BDR_GY[7:4] BDR_XL[3:0]
static const uint8_t REG_FIFO_CTRL4 = 0x0A;       // FIFO_MODE[2:0]
static const uint8_t REG_WHO_AM_I = 0x0F;
static const uint8_t REG_CTRL1 = 0x10;  // OP_MODE_XL[6:4] ODR_XL[3:0]
static const uint8_t REG_CTRL2 = 0x11;  // OP_MODE_G[6:4]  ODR_G[3:0]
static const uint8_t REG_CTRL3 = 0x12;  // BOOT BDU - - - IF_INC - SW_RESET
static const uint8_t REG_CTRL4 = 0x13;  // DRDY_MASK bit 3
static const uint8_t REG_CTRL6 = 0x15;  // FS_G[3:0]
static const uint8_t REG_CTRL8 = 0x17;  // FS_XL[1:0]
static const uint8_t REG_CTRL9 = 0x18;  // XL_FASTSETTL_MODE bit 5
static const uint8_t REG_FIFO_STATUS1 = 0x1B;     // DIFF_FIFO[7:0]; STATUS2 (0x1C) bit 0 = DIFF_FIFO[8]
static const uint8_t REG_OUT_TEMP_L = 0x20;       // 16 bits, 256 LSB/°C, 0 = 25 °C
static const uint8_t REG_OUTX_L_A = 0x28;         // 6 bytes: acelerómetro XYZ
static const uint8_t REG_OUTX_L_G = 0x22;         // 12 bytes: giróscopo XYZ, acelerómetro XYZ
static const uint8_t REG_WAKE_UP_SRC = 0x45;      // leerlo limpia el latch del wake-up
static const uint8_t REG_TAP_SRC = 0x46;          // SINGLE_TAP bit 5, TAP_SIGN bit 3, X/Y/Z_TAP bits 2/1/0; leerlo limpia el latch
static const uint8_t REG_FUNCTIONS_ENABLE = 0x50; // INTERRUPTS_ENABLE bit 7
static const uint8_t REG_INACTIVITY_DUR = 0x54;   // WU_INACT_THS_W[6:4]: peso del umbral; XL_INACT_ODR[3:2]; INACT_DUR[1:0]
static const uint8_t REG_INACTIVITY_THS = 0x55;   // INACT_THS[5:0]
static const uint8_t REG_TAP_CFG0 = 0x56;         // HW_FUNC_MASK_XL_SETTL bit 5, SLOPE_FDS bit 4, TAP_X/Y/Z_EN bits 3/2/1, LIR bit 0
static const uint8_t REG_TAP_CFG1 = 0x57;         // TAP_PRIORITY[7:5] TAP_THS_X[4:0]
static const uint8_t REG_TAP_CFG2 = 0x58;         // TAP_THS_Y[4:0]
static const uint8_t REG_TAP_THS_6D = 0x59;       // TAP_THS_Z[4:0]
static const uint8_t REG_TAP_DUR = 0x5A;          // DUR[7:4] QUIET[3:2] SHOCK[1:0]
static const uint8_t REG_WAKE_UP_THS = 0x5B;      // WK_THS[5:0]
static const uint8_t REG_WAKE_UP_DUR = 0x5C;      // WAKE_DUR[6:5]
static const uint8_t REG_MD1_CFG = 0x5E;          // INT1_SINGLE_TAP bit 6, INT1_WU bit 5
static const uint8_t REG_FIFO_DATA_OUT_TAG = 0x78;  // tag + 6 bytes; la lectura en ráfaga da la vuelta sola
// ---- página de funciones embebidas ----
static const uint8_t EMB_PAGE_SEL = 0x02;        // PAGE_SEL[7:4], bit 0 siempre en 1
static const uint8_t EMB_FUNC_EN_A = 0x04;       // SFLP_GAME_EN bit 1, PEDO_EN bit 3
static const uint8_t EMB_PAGE_ADDRESS = 0x08;
static const uint8_t EMB_PAGE_VALUE = 0x09;
static const uint8_t EMB_PAGE_RW = 0x17;         // PAGE_WRITE bit 6
static const uint8_t EMB_STEP_COUNTER_L = 0x62;  // 16 bits
static const uint8_t EMB_FUNC_FIFO_EN_A = 0x44;  // SFLP_GRAVITY_FIFO_EN bit 4
static const uint8_t EMB_SFLP_ODR = 0x5E;        // 0 1 ODR[5:3] 0 1 1
static const uint8_t EMB_FUNC_INIT_A = 0x66;     // SFLP_GAME_INIT bit 1, STEP_DET_INIT bit 3
static const uint8_t PAGE1_PEDO_DEB_STEPS = 0x84;  // pasos seguidos antes de empezar a contar (10 de fábrica)

static const uint8_t WHO_AM_I_VALUE = 0x70;
static const uint8_t CTRL3_SW_RESET = 0x01;
static const uint8_t CTRL3_IF_INC = 0x04;
static const uint8_t CTRL3_BDU = 0x40;
static const uint8_t ODR_15HZ = 0x03;
static const uint8_t ODR_60HZ = 0x05;
static const uint8_t ODR_480HZ = 0x08;
static const uint8_t OPMODE_HP = 0x00 << 4;
static const uint8_t OPMODE_LP1 = 0x04 << 4;
static const uint8_t FS_G_2000DPS = 0x04;  // 70 mdps/LSB
static const uint8_t FS_XL_4G = 0x01;      // 0,122 mg/LSB
static const uint8_t CTRL8_LPF2_ODR_DIV_20 = 0x02 << 5;  // HP_LPF2_XL_BW = 010: 24 Hz con ODR 480 Hz
static const uint8_t CTRL9_LPF2_XL_EN = 0x08;
static const uint8_t TAP_CFG0_LIR = 0x01;
static const uint8_t TAP_SRC_SINGLE = 0x20;
static const uint8_t TAP_SRC_SIGN = 0x08;
// SHOCK = 3 (50 ms a 480 Hz), QUIET = 1. El dedo es blando: su golpe dura más y pega menos que
// un golpe en la mesa, y con SHOCK = 2 (33 ms, el ejemplo de la AN5763 §5.5.4) se perdía.
static const uint8_t TAP_DUR_SINGLE = 0x07;
static const uint8_t MD1_INT1_SINGLE_TAP = 0x40;
static const float TAP_LSB_MG = 125.0f;      // umbral de toque: 1 LSB = FS_XL / 32
static const uint8_t FIFO_MODE_BYPASS = 0x00;
static const uint8_t FIFO_MODE_CONTINUOUS = 0x06;
static const uint8_t SFLP_ODR_60HZ = 0x43 | (0x02 << 3);
static const uint8_t TAG_GRAVITY = 0x17;
static const uint8_t TAG_GYRO = 0x01;         // giróscopo sin comprimir
static const uint8_t BDR_GY_30HZ = 0x04 << 4;  // FIFO_CTRL3 BDR_GY

static const float G_MS2 = 9.80665f;
static const float ACC_LSB_MS2 = 0.000122f * G_MS2;  // ±4 g
static const float GYR_LSB_DPS = 0.070f;             // ±2000 dps
static const float GRV_LSB_MS2 = G_MS2 / 16384.0f;   // vector gravedad SFLP: ±2 g en 16 bits

// ---- toque: el chip detecta el golpe, el firmware decide si fue un toque ----
static const uint32_t TAP_STILL_BEFORE_MS = 200;     // reposo exigido antes del golpe (apoyar el cubo no es un toque)
static const uint32_t TAP_BURST_MAX_MS = 150;        // lo más que el propio golpe puede llevar moviendo el cubo al leerlo
static const uint32_t TAP_SETTLE_MS = 60;            // reposo exigido después del golpe para confirmarlo
static const uint32_t TAP_CONFIRM_TIMEOUT_MS = 400;  // si no se aquietó en este tiempo, lo estaban levantando o empujando
static const uint32_t TAP_LOCKOUT_MS = 300;          // rebotes después de un toque
static const uint32_t TAP_MOTION_MAX_MS = 200;       // un toque mueve el cubo poco tiempo; un empujón, más
static const uint32_t TAP_PUSH_MOTION_MS = 350;
// Acelerómetro a 480 Hz en la FIFO para separar golpes en la mesa de toques al cubo por la forma del
// golpe (2026-12-13; el filtro por giro y movimiento no los separó con toques suaves). El LPF2 del
// chip queda apagado para que la FIFO tenga la forma real del golpe, y el firmware usa en su lugar
// un pasa-bajos por software de 24 Hz. En false vuelve a la configuración anterior, sin filtro.
static const bool TAP_CAPTURE = true;
static const uint8_t TAG_XL = 0x02;          // acelerómetro sin comprimir en la FIFO (medido: 0x02)
static const uint8_t BDR_XL_480HZ = 0x08;    // FIFO_CTRL3 BDR_XL
// Mesa contra dedo por la forma del golpe a 480 Hz (medido 2026-12-13, 8 golpes a la mesa y 5 toques
// al cubo): el dedo da un pico de 2 ms con rebote del mismo tamaño y mucho horizontal; la mesa llega
// casi vertical, con pulso más ancho y rebote menor.
//   horizontal/vertical: mesa 0,23-0,45, cubo 0,62-1,78
//   rebote/pulso:        mesa 0,29-0,94, cubo 0,95-1,24 (calculado como acá abajo)
// Puntaje = HV/0,55 + rebote/0,8: con este mismo cálculo, mesa hasta 1,59 y cubo desde 2,67. Corte en 2,0.
static const float TAP_SHAPE_MIN_SCORE = 2.0f;
static const uint32_t SHAPE_AFTER_SAMPLES = 30;   // 62 ms después del aviso: el golpe ya está entero      // sin deslizamiento a la vista: un toque firme llega a 310 ms
static const uint32_t TAP_OVER_SLIDE_MS = 120;       // un pulso horizontal que empieza tan cerca del golpe es el golpe
static const uint8_t SLIDE_MIN_PULSE_N = 2;          // muestras de 20 ms de empuje antes del frenado

// ---- en mano: valores iniciales, a ajustar con el log "en mano" / "apoyado" ----
static const float CARRY_LIFT_SPEED = 0.30f;    // m/s verticales: levantarlo pasa de 0,5; un toque da ~0,1
static const float CARRY_LIFT_TAU_S = 0.30f;    // fuga de la integración (sin deriva)
static const float CARRY_TILT_DEG = 12.0f;      // sobre la mesa está derecho; en la mano, casi nunca
static const uint32_t CARRY_TILT_MS = 250;      // inclinado este tiempo = en mano
// Apoyado (2026-12-26): alcanza la misma quietud que anuncia la cara. Antes pedía 600 ms: si se lo usaba
// apenas apoyado, cada intento reiniciaba la cuenta y quedaba sin responder (18 s medidos).
static const uint32_t FACE_QUIET_MS = 200;      // derecho y quieto este tiempo = apoyado, y se anuncia la cara
// Si nunca se queda quieto (lo giran apenas lo apoyan): plano y sin subir ni bajar también es la mesa.
static const float TABLE_TILT_DEG = 5.0f;       // apoyado mide de 1 a 3°
static const float TABLE_LIFT_SPEED = 0.10f;    // m/s verticales
static const uint32_t TABLE_MS = 1000;

// ---- un solo "adelante" (2026-12-26) ----
// La dirección de un empujón se decide en el mundo: el ángulo entre el empujón y "adelante".
//  - Apoyado, girarlo no mueve "adelante". Levantarlo o cambiar de cara en el lugar, tampoco.
//  - Caminando con el cubo en la mano (contador de pasos del chip), "adelante" gira con el cubo,
//    que gira con la persona.
//  - En el dock el cubo entra en una sola posición: ahí el error acumulado vuelve a cero.
// Todo en memoria RTC sin inicializar: sobrevive al deep sleep y a un reinicio.
static RTC_NOINIT_ATTR float s_q[4];           // cuerpo->mundo, z del mundo = arriba; el rumbo cero es cualquiera
static RTC_NOINIT_ATTR float s_fwd;            // rumbo de "adelante" en el mundo (°, horario visto desde arriba)
static RTC_NOINIT_ATTR uint32_t s_fwd_valid;
static RTC_NOINIT_ATTR float s_gbias[3];       // sesgo del giróscopo (dps), aprendido con el cubo quieto
static RTC_NOINIT_ATTR uint32_t s_walks;       // traslados caminando desde el último dock
static RTC_NOINIT_ATTR uint32_t s_orient_magic;  // distinto de ORIENT_MAGIC: arranque en frío
static const uint32_t ORIENT_MAGIC = 0x0A1E1226;
static const float DEG2RAD = 0.01745329252f;
static const uint8_t WALK_DEB_STEPS = 6;         // pasos seguidos que cuentan como caminar
static const float GYRO_MOVING_DPS = 3.0f;       // por debajo no se integra: es ruido o deriva
static const float GYRO_ON_MG = 15.6f;           // dormido: movimiento que prende el giróscopo
static const uint32_t GBIAS_STILL_MS = 500;      // quietud antes de aprender el sesgo
static const float PUSH_LEARN_MAX_DEG = 35.0f;   // un empujón más torcido que esto no corrige "adelante"
// Cuánto corrige cada empujón según lo seguro que sea el rumbo (varianzas en grados al cuadrado): recién
// despertado o después de caminar, el primero corrige mucho y los siguientes cada vez menos.
static const float FWD_VAR_SURE = 25.0f;         // 5°: recién alineado en el dock o dormido sin moverse
static const float FWD_VAR_UNSURE = 225.0f;      // 15°: lo giraron dormido (medido: 22 y 37° de error) o caminó
static const float PUSH_VAR = 64.0f;             // 8°: lo que varía la mano de un empujón a otro
static const float PUSH_LEARN_GAIN = 0.15f;      // cuánto corrige cada empujón
static const uint32_t PICK_WINDOW_MS = 5000;     // levantado antes de esto desde el arranque: venía dormido
static const uint32_t DOCK_SETTLE_MS = 3000;     // en el dock y quieto este tiempo antes de alinear

static float norm180(float d) {
  while (d > 180.0f)
    d -= 360.0f;
  while (d < -180.0f)
    d += 360.0f;
  return d;
}

static const char *const SLIDE_NAMES[4] = {"slide_forward", "slide_right", "slide_back", "slide_left"};

bool LSM6DSVCubo::write_reg_(uint8_t reg, uint8_t val) {
  if (!this->write_byte(reg, val)) {
    ESP_LOGW(TAG, "write 0x%02X <- 0x%02X failed", reg, val);
    return false;
  }
  return true;
}

bool LSM6DSVCubo::read_reg_(uint8_t reg, uint8_t *val) { return this->read_byte(reg, val); }

bool LSM6DSVCubo::write_emb_(uint8_t reg, uint8_t val) {
  bool ok = this->write_reg_(REG_FUNC_CFG_ACCESS, 0x80);
  ok &= this->write_reg_(reg, val);
  ok &= this->write_reg_(REG_FUNC_CFG_ACCESS, 0x00);
  return ok;
}

// Escribe un registro de las páginas avanzadas (hoja de datos, §15: procedimiento de escritura).
bool LSM6DSVCubo::write_page_(uint8_t page, uint8_t reg, uint8_t val) {
  bool ok = this->write_reg_(REG_FUNC_CFG_ACCESS, 0x80);
  ok &= this->write_reg_(EMB_PAGE_RW, 0x40);
  ok &= this->write_reg_(EMB_PAGE_SEL, (uint8_t) ((page << 4) | 0x01));
  ok &= this->write_reg_(EMB_PAGE_ADDRESS, reg);
  ok &= this->write_reg_(EMB_PAGE_VALUE, val);
  ok &= this->write_reg_(EMB_PAGE_SEL, 0x01);
  ok &= this->write_reg_(EMB_PAGE_RW, 0x00);
  ok &= this->write_reg_(REG_FUNC_CFG_ACCESS, 0x00);
  return ok;
}

// Pasos contados por el chip desde que arrancó. Se lee solo al levantar y al apoyar el cubo.
uint16_t LSM6DSVCubo::read_steps_() {
  uint8_t b[2] = {0, 0};
  if (!this->write_reg_(REG_FUNC_CFG_ACCESS, 0x80))
    return 0;
  const bool ok = this->read_bytes(EMB_STEP_COUNTER_L, b, 2);
  this->write_reg_(REG_FUNC_CFG_ACCESS, 0x00);
  return ok ? (uint16_t) ((uint16_t) b[0] | ((uint16_t) b[1] << 8)) : 0;
}

void LSM6DSVCubo::setup() {
  ESP_LOGCONFIG(TAG, "Setting up LSM6DSV16X (cubo)...");
#ifdef USE_ESP32
  auto cause = esp_sleep_get_wakeup_cause();
  this->woke_from_sleep_ =
      (cause == ESP_SLEEP_WAKEUP_EXT0 || cause == ESP_SLEEP_WAKEUP_EXT1 || cause == ESP_SLEEP_WAKEUP_TIMER ||
       cause == ESP_SLEEP_WAKEUP_ULP);
#ifdef USE_CUBO_ULP
  if (cause != ESP_SLEEP_WAKEUP_UNDEFINED)
    ESP_LOGI(TAG, "vigía ULP durante el sueño: %u lecturas, %u sin respuesta, último WAKE_UP_SRC 0x%02X%s",
             (unsigned) cubo_ulp_runs(), (unsigned) cubo_ulp_nacks(), (unsigned) cubo_ulp_last_value(),
             cubo_ulp_woke_us() ? ", despertó por movimiento" : "");
  // El volcado sale recién con la red arriba: lo que se loguea en setup() no llega al syslog.
  this->ulp_dump_pending_ = cubo_ulp_sample_count() > 0;
  this->boot_marks_pending_ = cause != ESP_SLEEP_WAKEUP_UNDEFINED;
  this->mark_setup_ = millis();
#endif
  if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    // Despertar programado: solo re-armar y volver a dormir rápido si nadie toca el cubo.
    this->idle_timeout_ms_ = this->idle_timeout_timer_wake_ms_;
  }
#endif
  // La memoria RTC sin inicializar trae cualquier cosa al enchufar la batería.
  if (s_orient_magic != ORIENT_MAGIC) {
    s_q[0] = 1.0f;
    s_q[1] = s_q[2] = s_q[3] = 0.0f;
    s_gbias[0] = s_gbias[1] = s_gbias[2] = 0.0f;
    s_fwd = 0.0f;
    s_fwd_valid = 0;
    s_walks = 0;
  }
  this->last_motion_ms_ = millis();
  // El chip arranca en 10 ms tras alimentarse; tras deep sleep ya está vivo (quedó armado).
  this->state_ = STATE_INIT;
  this->state_ts_ = millis();
}

bool LSM6DSVCubo::init_full_() {
  // Reset por software: borra la configuración de wake-up que quedó armada y deja INT1 en bajo.
  if (!this->write_reg_(REG_CTRL3, CTRL3_SW_RESET))
    return false;
  delay(20);
  if (!this->write_reg_(REG_CTRL3, CTRL3_BDU | CTRL3_IF_INC))
    return false;
  if (!this->write_reg_(REG_CTRL6, FS_G_2000DPS))
    return false;
  // Con toque: LPF2 a ODR/20 en la salida que lee el firmware (24 Hz a 480 Hz). El detector de
  // toque usa la pendiente entre muestras, que en la cadena de filtros sale antes del LPF2.
  if (!this->write_reg_(REG_CTRL8, this->tap_enabled_() ? (uint8_t) (CTRL8_LPF2_ODR_DIV_20 | FS_XL_4G) : FS_XL_4G))
    return false;
  // Fusión SFLP: gravedad a 60 Hz batcheada en la FIFO (los datos SFLP solo salen por FIFO).
  // Contador de pasos: dice si, con el cubo en la mano, la persona caminó.
  this->write_page_(1, PAGE1_PEDO_DEB_STEPS, WALK_DEB_STEPS);
  this->write_emb_(EMB_FUNC_EN_A, 0x02 | 0x08);
  this->write_emb_(EMB_FUNC_FIFO_EN_A, 0x10);
  this->write_emb_(EMB_SFLP_ODR, SFLP_ODR_60HZ);
  this->write_emb_(EMB_FUNC_INIT_A, 0x02 | 0x08);
  // FIFO continua, sin batchear los sensores crudos (se leen de los registros de salida).
  this->write_reg_(REG_FIFO_CTRL3, TAP_CAPTURE && this->tap_enabled_() ? BDR_XL_480HZ : 0x00);
  this->acc_lp_valid_ = false;
  this->write_reg_(REG_FIFO_CTRL4, FIFO_MODE_BYPASS);
  this->write_reg_(REG_FIFO_CTRL4, FIFO_MODE_CONTINUOUS);
  if (this->tap_enabled_()) {
    // Detector de toque del chip (AN5763 §5.5): un solo toque, el mismo umbral en los tres ejes,
    // latcheado. El latch solo actúa si la señal sale por un pin, por eso va a INT1: despierto
    // nadie mira ese pin y arm_wake() lo deja otra vez solo con el wake-up. El eje se habilita
    // cuando se conoce la cara de arriba (set_tap_axis_).
    this->write_reg_(REG_CTRL9, TAP_CAPTURE ? 0x00 : CTRL9_LPF2_XL_EN);
    this->write_reg_(REG_TAP_CFG0, TAP_CFG0_LIR);
    this->write_tap_ths_();
    this->write_reg_(REG_TAP_DUR, TAP_DUR_SINGLE);
    this->write_reg_(REG_FUNCTIONS_ENABLE, 0x80);  // INTERRUPTS_ENABLE
    this->write_reg_(REG_MD1_CFG, MD1_INT1_SINGLE_TAP);
    this->tap_configured_ = true;
  }
  this->tap_pending_ = false;
  // Giróscopo a 60 Hz, alto rendimiento (la SFLP exige ODR >= al suyo). Acelerómetro a 60 Hz, o a
  // 480 Hz con toque: es el mínimo que recomienda ST y en alto rendimiento consume lo mismo.
  if (!this->write_reg_(REG_CTRL1, OPMODE_HP | (this->tap_enabled_() ? ODR_480HZ : ODR_60HZ)))
    return false;
  if (!this->write_reg_(REG_CTRL2, OPMODE_HP | ODR_60HZ))
    return false;
  this->grv_valid_ = false;
  return true;
}

void LSM6DSVCubo::loop() {
  const uint32_t now = millis();
  this->service_pending_(now);
#ifdef USE_CUBO_ULP
  if (this->boot_marks_pending_) {
#ifdef USE_WIFI
    if (this->mark_wifi_ == 0 && wifi::global_wifi_component != nullptr && wifi::global_wifi_component->is_connected())
      this->mark_wifi_ = now;
#endif
    if (this->mark_api_ == 0 && this->link_ready_())
      this->mark_api_ = now;
    if ((this->mark_api_ != 0 && now - this->mark_api_ > 1000) || now > 20000) {
      this->boot_marks_pending_ = false;
      ESP_LOGI(TAG, "arranque: app %u ms, setup del IMU %u ms, Wi-Fi %u ms, Home Assistant %u ms",
               (unsigned) (cubo_ulp_boot_us() / 1000), (unsigned) this->mark_setup_, (unsigned) this->mark_wifi_,
               (unsigned) this->mark_api_);
      if (this->replayed_)
        ESP_LOGI(TAG, "giro al agarrarlo: %.0f° horario, %u lecturas en movimiento de %u guardadas, %u descartadas",
                 this->replay_yaw_, (unsigned) this->replay_used_, (unsigned) this->replay_total_,
                 (unsigned) this->replay_invalid_);
    }
  }
#endif
  if (this->ulp_dump_pending_) {
    bool net = true;
#ifdef USE_WIFI
    net = wifi::global_wifi_component != nullptr && wifi::global_wifi_component->is_connected();
#endif
    if ((net && now > 1500) || now > 15000) {
      this->ulp_dump_pending_ = false;
      this->dump_ulp_samples_();
    }
  }
  switch (this->state_) {
    case STATE_INIT: {
      if (now - this->state_ts_ < 20)
        break;
      this->state_ts_ = now;
      uint8_t id = 0;
      if (!this->read_reg_(REG_WHO_AM_I, &id) || id != WHO_AM_I_VALUE) {
        if (++this->init_retries_ > 20) {
          ESP_LOGE(TAG, "LSM6DSV16X no responde (WHO_AM_I=0x%02X)", id);
          this->state_ = STATE_FAILED;
          this->mark_failed();
        }
        break;
      }
      if (this->woke_from_sleep_ && !this->replayed_) {
        this->replayed_ = true;
        this->replay_sleep_motion_();
      }
      if (!this->init_full_()) {
        if (++this->init_retries_ > 20) {
          this->state_ = STATE_FAILED;
          this->mark_failed();
        }
        break;
      }
      // El giróscopo tarda 70 ms en arrancar desde apagado; la SFLP necesita unas muestras.
      this->state_ = STATE_SETTLE;
      break;
    }

    case STATE_SETTLE:
      if (now - this->state_ts_ < 120)
        break;
      ESP_LOGI(TAG, "LSM6DSV16X listo (60 Hz + SFLP%s), %s", this->tap_enabled_() ? ", toque a 480 Hz" : "",
               this->woke_from_sleep_ ? "despertar" : "arranque");
      this->state_ = STATE_RUNNING;
      this->last_sample_ms_ = now;
      this->last_motion_ms_ = now;
      this->grv_ts_ = now;  // el aviso de "SFLP sin datos" cuenta desde acá
      this->idle_fired_ = false;
      break;

    case STATE_RUNNING:
      if (!this->idle_fired_ && now - this->last_motion_ms_ >= this->idle_timeout_ms_) {
        this->idle_fired_ = true;
        ESP_LOGD(TAG, "idle: %u ms sin movimiento", (unsigned) this->idle_timeout_ms_);
        this->idle_cb_.call();
      }
      break;

    default:
      break;
  }
}

// Vacía la FIFO y se queda con el último vector gravedad del SFLP.
void LSM6DSVCubo::drain_fifo_() {
  uint8_t st[2];
  if (!this->read_bytes(REG_FIFO_STATUS1, st, 2))
    return;
  uint16_t n = (uint16_t) st[0] | ((uint16_t) (st[1] & 0x01) << 8);
  uint8_t rounds = 0;
  while (n > 0 && rounds++ < (TAP_CAPTURE ? 40 : 4)) {
    const uint8_t k = n > 8 ? 8 : (uint8_t) n;
    uint8_t buf[8 * 7];
    if (!this->read_bytes(REG_FIFO_DATA_OUT_TAG, buf, k * 7))
      return;
    for (uint8_t i = 0; i < k; i++) {
      const uint8_t *w = buf + i * 7;
      if (TAP_CAPTURE && (w[0] >> 3) == TAG_XL) {
        int16_t *dst = this->cap_buf_[this->cap_count_ % 160];
        for (int a = 0; a < 3; a++) {
          dst[a] = (int16_t) ((uint16_t) w[1 + 2 * a] | ((uint16_t) w[2 + 2 * a] << 8));
          const float v = dst[a] * ACC_LSB_MS2;
          // Pasa-bajos de primer orden a 24 Hz con muestras a 480 Hz: 1 - exp(-2*pi*24/480).
          this->acc_lp_[a] = this->acc_lp_valid_ ? this->acc_lp_[a] + 0.27f * (v - this->acc_lp_[a]) : v;
        }
        this->acc_lp_valid_ = true;
        this->cap_count_++;
        continue;
      }
      if ((w[0] >> 3) != TAG_GRAVITY)
        continue;
      for (int a = 0; a < 3; a++) {
        const int16_t raw = (int16_t) ((uint16_t) w[1 + 2 * a] | ((uint16_t) w[2 + 2 * a] << 8));
        this->grv_[a] = raw * GRV_LSB_MS2;
      }
      this->grv_valid_ = true;
      this->grv_ts_ = millis();
    }
    n -= k;
  }
}

// Puntaje de forma del golpe (ver TAP_SHAPE_MIN_SCORE). Ventana: 40 muestras antes del aviso hasta
// 10 después para los picos; base: muestras 60 a 41 antes del aviso. -1 si faltan muestras.
float LSM6DSVCubo::tap_shape_score_(float *hv, float *rebound) {
  const uint32_t det = this->shape_det_count_;
  if (this->cap_count_ < det + 10 || this->cap_count_ - (det - 60) > 160 || det < 60)
    return -1.0f;
  const int v = this->face_ != FACE_UNKNOWN ? this->face_ / 2 : 2;
  const int h0 = (v + 1) % 3, h1 = (v + 2) % 3;
  float bv = 0, bh0 = 0, bh1 = 0;
  for (uint32_t i = det - 60; i < det - 40; i++) {
    const int16_t *s = this->cap_buf_[i % 160];
    bv += s[v];
    bh0 += s[h0];
    bh1 += s[h1];
  }
  bv /= 20.0f;
  bh0 /= 20.0f;
  bh1 /= 20.0f;
  float d[50];
  float vmax = 0, hmax = 0;
  for (int k = 0; k < 50; k++) {
    const int16_t *s = this->cap_buf_[(det - 40 + k) % 160];
    d[k] = s[v] - bv;
    const float a = s[h0] - bh0, b = s[h1] - bh1;
    vmax = std::max(vmax, std::fabs(d[k]));
    hmax = std::max(hmax, std::sqrt(a * a + b * b));
  }
  if (vmax < 1.0f)
    return -1.0f;
  int first = 0;
  while (first < 50 && std::fabs(d[first]) <= 0.25f * vmax)
    first++;
  const float sign = d[first] > 0 ? 1.0f : -1.0f;
  float pos = 0, neg = 0;
  int k = first;
  for (; k < 50 && d[k] * sign > 0; k++)
    pos += std::fabs(d[k]);
  for (; k < 50 && d[k] * sign < 0; k++)
    neg += std::fabs(d[k]);
  *hv = hmax / vmax;
  *rebound = pos > 0 ? neg / pos : 0.0f;
  return *hv / 0.55f + *rebound / 0.8f;
}

void LSM6DSVCubo::update() {
  if (this->state_ != STATE_RUNNING)
    return;
  this->drain_fifo_();
  // La hora se toma después de vaciar la FIFO (2026-12-13): drain_fifo_ marca grv_ts_ con millis(),
  // y con `now` tomado antes, now - grv_ts_ daba negativo (en uint32 unos 4294967295 ms). La
  // gravedad del SFLP se daba por perdida y se usaba el filtro de respaldo, con el aviso "la SFLP
  // no entrega gravedad" en casi cada despertar desde el 2026-12-04.
  const uint32_t now = millis();

  uint8_t buf[12];
  if (!this->read_bytes(REG_OUTX_L_G, buf, sizeof(buf))) {
    if (++this->read_errors_ == 10)
      ESP_LOGW(TAG, "lecturas I2C fallando");
    return;
  }
  this->read_errors_ = 0;

  auto s16 = [&](int i) { return (int16_t) ((uint16_t) buf[i] | ((uint16_t) buf[i + 1] << 8)); };
  float gyr[3], acc[3], lia[3];
  for (int a = 0; a < 3; a++) {
    gyr[a] = s16(2 * a) * GYR_LSB_DPS;        // dps
    acc[a] = s16(6 + 2 * a) * ACC_LSB_MS2;    // m/s², incluye la gravedad
    if (TAP_CAPTURE && this->acc_lp_valid_)
      acc[a] = this->acc_lp_[a];              // LPF2 apagado: el pasa-bajos va por software
  }

  float dt = (now - this->last_sample_ms_) / 1000.0f;
  if (dt <= 0.0f || dt > 0.5f)
    dt = 0.02f;
  this->last_sample_ms_ = now;

  // Sin gravedad del SFLP (arranque o fusión caída): filtro complementario como respaldo. Vista
  // desde el cubo, la gravedad solo cambia cuando el cubo gira: se rota con el giróscopo y se
  // corrige despacio hacia el acelerómetro (tau ~1 s). Un empujón no la arrastra, así el
  // deslizamiento conserva su pulso. (El pasa-bajos rápido de antes se comía el empujón.)
  if (!this->grv_valid_ || now - this->grv_ts_ > 500) {
    if (!this->grv_valid_) {
      for (int a = 0; a < 3; a++)
        this->grv_[a] = acc[a];
      this->grv_valid_ = true;
    } else {
      static const float DEG2RAD = 0.017453293f;
      const float wx = gyr[0] * DEG2RAD, wy = gyr[1] * DEG2RAD, wz = gyr[2] * DEG2RAD;
      const float gx = this->grv_[0], gy = this->grv_[1], gz = this->grv_[2];
      // d(g)/dt = -w x g, en los ejes del cubo
      this->grv_[0] -= (wy * gz - wz * gy) * dt;
      this->grv_[1] -= (wz * gx - wx * gz) * dt;
      this->grv_[2] -= (wx * gy - wy * gx) * dt;
      const float an = std::sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
      const float k = std::fabs(an - G_MS2) < 1.5f ? 0.02f : 0.0f;  // golpes fuertes: no corregir
      for (int a = 0; a < 3; a++)
        this->grv_[a] += k * (acc[a] - this->grv_[a]);
      if (!this->sflp_warned_ && now - this->grv_ts_ > 2000) {
        this->sflp_warned_ = true;
        ESP_LOGW(TAG, "la SFLP no entrega gravedad; usando filtro complementario (giróscopo + acelerómetro)");
      }
    }
  }
  for (int a = 0; a < 3; a++)
    lia[a] = acc[a] - this->grv_[a];
  this->process_sample_(this->grv_, lia, gyr, dt);
  // millis() de nuevo, no el `now` del principio: process_sample_ toma su propia hora después de
  // vaciar la FIFO, y si el golpe acaba de marcar burst_start_ms_ con esa hora, now - burst_start
  // daba negativo, en uint32 unos 4294967292 ms, y el toque se tiraba por "no estaba quieto".
  this->check_tap_(millis());
  if (TAP_CAPTURE && this->shape_pending_ && this->cap_count_ - this->shape_det_count_ >= SHAPE_AFTER_SAMPLES) {
    this->shape_score_ = this->tap_shape_score_(&this->shape_hv_, &this->shape_rebound_);
    this->shape_pending_ = false;
  }

  if (this->temperature_sensor_ != nullptr && now - this->last_temp_ms_ >= 10000) {
    this->last_temp_ms_ = now;
    uint8_t t[2];
    if (this->read_bytes(REG_OUT_TEMP_L, t, 2)) {
      const int16_t raw = (int16_t) ((uint16_t) t[0] | ((uint16_t) t[1] << 8));
      this->temperature_sensor_->publish_state(25.0f + raw / 256.0f);
    }
  }
}

// ¿Hay un Home Assistant conectado y escuchando? Sin API en la configuración se considera que sí.
bool LSM6DSVCubo::link_ready_() const {
#ifdef USE_API
  return api::global_api_server != nullptr && api::global_api_server->is_connected_with_state_subscription();
#else
  return true;
#endif
}

// Un gesto sale enseguida si Home Assistant está conectado. Si no (el cubo se acaba de despertar
// y todavía no enganchó), se guarda y sale apenas conecte, para que el primer giro no se pierda.
// Los pasos de perilla seguidos se compactan: tres a la derecha y uno a la izquierda quedan en dos
// a la derecha. Lo que queda más de PENDING_MAX_AGE_MS sin poder salir se descarta: una luz que
// cambia sola medio minuto después confunde más de lo que ayuda.
void LSM6DSVCubo::fire_gesture_(const char *type) {
  ESP_LOGD(TAG, "gesto: %s", type);
  if (this->gesture_event_ == nullptr)
    return;
  const uint32_t now = millis();
  if (this->pending_n_ == 0 && this->link_ready_()) {
    this->gesture_event_->trigger(type);
    return;
  }
  // Sin conexión el gesto se descarta (2026-12-04): mandarlo segundos después hace
  // que la casa cambie sola. La cola de abajo queda para volver a usarla si hiciera falta.
  if (!this->queue_offline_) {
    ESP_LOGD(TAG, "sin conexión: gesto %s descartado", type);
    return;
  }
  const bool cw = std::strcmp(type, "rotate_cw") == 0;
  const bool ccw = std::strcmp(type, "rotate_ccw") == 0;
  if ((cw || ccw) && this->pending_n_ > 0) {
    PendingGesture &last = this->pending_[this->pending_n_ - 1];
    const bool last_cw = std::strcmp(last.type, "rotate_cw") == 0;
    const bool last_ccw = std::strcmp(last.type, "rotate_ccw") == 0;
    if (last_cw || last_ccw) {
      const int net = (last_cw ? last.count : -last.count) + (cw ? 1 : -1);
      if (net == 0) {
        this->pending_n_--;
      } else {
        last.type = net > 0 ? "rotate_cw" : "rotate_ccw";
        last.count = (uint8_t) (net > 0 ? net : -net);
        last.at = now;
      }
      return;
    }
  }
  if (this->pending_n_ == PENDING_MAX) {  // lleno: se cae el más viejo
    for (uint8_t i = 1; i < PENDING_MAX; i++)
      this->pending_[i - 1] = this->pending_[i];
    this->pending_n_--;
  }
  this->pending_[this->pending_n_++] = {type, 1, now};
}

// Desde loop(): manda lo guardado cuando hay conexión y tira lo que envejeció.
void LSM6DSVCubo::service_pending_(uint32_t now) {
  if (this->pending_n_ == 0)
    return;
  if (this->link_ready_()) {
    uint8_t sent = 0;
    for (uint8_t i = 0; i < this->pending_n_; i++) {
      const PendingGesture &p = this->pending_[i];
      if (now - p.at > PENDING_MAX_AGE_MS)
        continue;
      for (uint8_t k = 0; k < p.count; k++) {
        this->gesture_event_->trigger(p.type);
        sent++;
      }
    }
    ESP_LOGD(TAG, "conectado: %u gestos guardados enviados", sent);
    this->pending_n_ = 0;
    return;
  }
  // Sin conexión: descartar desde el frente los que ya son viejos.
  uint8_t drop = 0;
  while (drop < this->pending_n_ && now - this->pending_[drop].at > PENDING_MAX_AGE_MS)
    drop++;
  if (drop > 0) {
    for (uint8_t i = drop; i < this->pending_n_; i++)
      this->pending_[i - drop] = this->pending_[i];
    this->pending_n_ -= drop;
    ESP_LOGD(TAG, "sin conexión: %u gestos guardados descartados por viejos", drop);
  }
}

void LSM6DSVCubo::publish_face_() {
  if (this->face_text_sensor_ != nullptr)
    this->face_text_sensor_->publish_state(this->get_face_name());
}

// Cambia el nombre de una cara. Se puede llamar con el cubo andando (entidades "Cara 1" a
// "Cara 6"): si es la cara que está arriba, el sensor "Cara arriba" se actualiza en el acto.
void LSM6DSVCubo::set_face_name(uint8_t i, const std::string &name) {
  if (i >= 6 || name.empty() || this->face_names_[i] == name)
    return;
  this->face_names_[i] = name;
  if (i == this->face_)
    this->publish_face_();
}

// Motor de gestos: idéntico al del BNO055 (mismas unidades: m/s², m/s², dps).
void LSM6DSVCubo::process_sample_(const float *grv, const float *lia, const float *gyr, float dt) {
  const uint32_t now = millis();

  // ---- 1. movimiento / inactividad ----
  const float lin = std::sqrt(lia[0] * lia[0] + lia[1] * lia[1] + lia[2] * lia[2]);
  const float rot = std::sqrt(gyr[0] * gyr[0] + gyr[1] * gyr[1] + gyr[2] * gyr[2]);
  const bool moving_now = lin > 0.6f || rot > 3.0f;
  // Rumbo con el giróscopo sin su sesgo. El sesgo se aprende quieto: caminando un minuto, 1 dps de
  // sesgo serían 60° de error. La perilla sigue usando el giróscopo crudo, con su banda muerta.
  if (!moving_now && now - this->last_motion_ms_ > GBIAS_STILL_MS) {
    const float k = dt / 2.0f;
    for (int a = 0; a < 3; a++)
      s_gbias[a] += k * (gyr[a] - s_gbias[a]);
  }
  float gc[3] = {gyr[0] - s_gbias[0], gyr[1] - s_gbias[1], gyr[2] - s_gbias[2]};
  if (this->bridge_pending_) {
    // Hueco entre la última muestra de la FIFO del sueño y la primera de ahora: se completa con el
    // promedio de las dos velocidades.
    this->bridge_pending_ = false;
    const float gap = (now - this->bridge_ms_) / 1000.0f;
    if (gap > 0.0f && gap < 1.0f) {
      const float m[3] = {0.5f * (gc[0] + this->bridge_w_[0]), 0.5f * (gc[1] + this->bridge_w_[1]),
                          0.5f * (gc[2] + this->bridge_w_[2])};
      this->rotate_q_(m, gap);
      const float gn = std::sqrt(grv[0] * grv[0] + grv[1] * grv[1] + grv[2] * grv[2]);
      if (gn > 1.0f)
        this->pick_yaw_ -= (m[0] * grv[0] + m[1] * grv[1] + m[2] * grv[2]) / gn * gap;
    }
  }
  this->update_orientation_(grv, gc, dt, moving_now);
  if (moving_now) {
    this->last_motion_ms_ = now;
    this->idle_fired_ = false;
    if (!this->moving_) {
      this->moving_ = true;
      if (this->motion_binary_sensor_ != nullptr)
        this->motion_binary_sensor_->publish_state(true);
      this->motion_cb_.call();
    }
  } else if (this->moving_ && now - this->last_motion_ms_ > 1000) {
    this->moving_ = false;
    if (this->motion_binary_sensor_ != nullptr)
      this->motion_binary_sensor_->publish_state(false);
  }
  // Rachas de quietud para el toque. Un hueco más corto que TAP_SETTLE_MS entre dos sacudones es
  // el mismo movimiento: el rebote de un golpe no borra el reposo que había antes.
  // Para el toque alcanza con "calmo": una mano apoyada o el temblor de sostenerlo no cuentan.
  const bool restless = lin > 1.2f || rot > 8.0f;
  if (restless) {
    if (this->still_) {
      this->still_ = false;
      const uint32_t len = now - this->still_since_ms_;
      if (len >= TAP_SETTLE_MS) {
        this->still_len_ms_ = len;
        this->burst_start_ms_ = now;
      }
    }
  } else if (!this->still_) {
    this->still_ = true;
    this->still_since_ms_ = now;
  }

  // ---- 1b. en mano (2026-12-05): llevarlo a otro lado no tiene que mover la casa ----
  // Entra si sube o baja rápido (velocidad vertical integrada con fuga, un toque no llega) o si
  // queda inclinado: sobre una mesa el cubo está derecho. Sale apoyado, derecho y quieto.
  int axis = 0;
  for (int a = 1; a < 3; a++)
    if (std::fabs(grv[a]) > std::fabs(grv[axis]))
      axis = a;
  bool on_table = false;
  {
    const float g = std::sqrt(grv[0] * grv[0] + grv[1] * grv[1] + grv[2] * grv[2]);
    const float a_vert = g > 1.0f ? (lia[0] * grv[0] + lia[1] * grv[1] + lia[2] * grv[2]) / g : 0.0f;
    this->lift_speed_ = this->lift_speed_ * std::exp(-dt / CARRY_LIFT_TAU_S) + a_vert * dt;
    const float c = g > 1.0f ? std::fabs(grv[axis]) / g : 1.0f;
    this->tilt_deg_ = std::acos(c > 1.0f ? 1.0f : c) / DEG2RAD;
    if (this->tilt_deg_ > CARRY_TILT_DEG) {
      if (this->tilt_since_ms_ == 0)
        this->tilt_since_ms_ = now;
    } else {
      this->tilt_since_ms_ = 0;
    }
    if (this->tilt_deg_ > TABLE_TILT_DEG || std::fabs(this->lift_speed_) > TABLE_LIFT_SPEED) {
      this->table_since_ms_ = 0;
    } else if (this->table_since_ms_ == 0) {
      this->table_since_ms_ = now;
    }
    on_table = this->table_since_ms_ != 0 && now - this->table_since_ms_ >= TABLE_MS;
    if (on_table && this->carried_ && now - this->last_motion_ms_ < FACE_QUIET_MS) {
      // Plano pero moviéndose: si contó pasos, va caminando con el cubo derecho en la mano.
      const uint16_t steps = this->read_steps_();
      if (steps != this->carry_steps_seen_) {
        this->carry_steps_seen_ = steps;
        this->table_since_ms_ = now;
        on_table = false;
      }
    }
    // Giro horario alrededor de la vertical mientras está en la mano: es el de la persona si camina.
    // pick_yaw_: lo que giró desde que lo agarraron dormido hasta que se dio por levantado.
    if (moving_now && g > 1.0f)
      (this->carried_ ? this->carry_yaw_ : this->pick_yaw_) -= (gc[0] * grv[0] + gc[1] * grv[1] + gc[2] * grv[2]) / g * dt;
    const bool lifted = std::fabs(this->lift_speed_) > CARRY_LIFT_SPEED;
    const bool tilted = this->tilt_since_ms_ != 0 && now - this->tilt_since_ms_ >= CARRY_TILT_MS;
    if (!this->carried_ && (lifted || tilted)) {
      this->carried_ = true;
      // Levantado al despertar: cuenta también el giro de antes, salvo que ya lo hayan usado de perilla.
      this->carry_yaw_ =
          this->replayed_ && now < PICK_WINDOW_MS && this->last_knob_step_ms_ == 0 ? this->pick_yaw_ : 0.0f;
      this->carry_steps0_ = this->read_steps_();
      this->carry_steps_seen_ = this->carry_steps0_;
      this->knob_accum_ = 0.0f;
      this->tap_pending_ = false;
      if (this->slide_state_ == SLIDE_PULSE || this->slide_state_ == SLIDE_CONFIRM)
        this->slide_state_ = SLIDE_IDLE;
      ESP_LOGD(TAG, "en mano: %s (vertical %.2f m/s, inclinado %.0f°)", lifted ? "levantado" : "inclinado",
               this->lift_speed_, this->tilt_deg_);
    } else if (this->carried_ &&
               (on_table || (this->tilt_since_ms_ == 0 && now - this->last_motion_ms_ >= FACE_QUIET_MS))) {
      this->carried_ = false;
      this->lift_speed_ = 0.0f;
      this->end_carry_();
      ESP_LOGD(TAG, "apoyado: gestos habilitados (inclinado %.0f°, %s)", this->tilt_deg_,
               on_table ? "plano hace 1 s" : "quieto");
    }
  }

  // ---- 2. cara arriba: el eje con mayor componente de gravedad ----
  // Cambia solo apoyada: derecha y quieta un momento, o plana aunque la estén girando.
  const bool face_quiet =
      on_table || (this->tilt_deg_ <= CARRY_TILT_DEG && now - this->last_motion_ms_ >= FACE_QUIET_MS);
  uint8_t cand = FACE_UNKNOWN;
  if (std::fabs(grv[axis]) > 7.5f)  // > ~0.76 g: la cara está claramente apoyada
    cand = (uint8_t) (axis * 2 + (grv[axis] > 0 ? 0 : 1));
  if (cand != this->face_candidate_) {
    this->face_candidate_ = cand;
    this->face_candidate_since_ = now;
  } else if (cand != FACE_UNKNOWN && cand != this->face_ && now - this->face_candidate_since_ >= 300 &&
             face_quiet) {
    this->face_ = cand;
    this->face_changed_ms_ = now;
    this->knob_accum_ = 0.0f;
    if (!s_fwd_valid) {
      // Sin dock desde que se prendió: vale el "adelante" de fábrica de la cara apoyada.
      s_fwd = this->face_heading_(cand);
      s_fwd_valid = 1;
    }
    this->slide_state_ = SLIDE_IDLE;
    this->tap_pending_ = false;
    this->set_tap_axis_(cand / 2);
    ESP_LOGD(TAG, "cara: %s", this->get_face_name().c_str());
    this->publish_face_();
    this->face_cb_.call(this->face_, this->get_face_name());
    // La cara va en el evento mismo: el sensor Face Number llega a HA agrupado y después.
    static const char *const FACE_EVENT[6] = {"face_x_plus", "face_x_minus", "face_y_plus",
                                              "face_y_minus", "face_z_plus", "face_z_minus"};
    this->fire_gesture_(FACE_EVENT[cand]);
  }

  // En el dock el cubo entra en una sola posición: su rumbo se conoce y el error vuelve a cero.
  if (this->docked_ && !this->dock_aligned_ && cand != FACE_UNKNOWN && now - this->dock_since_ms_ > DOCK_SETTLE_MS &&
      now - this->last_motion_ms_ > 1000) {
    const float h = norm180(this->face_heading_(cand) + this->dock_forward_);
    ESP_LOGI(TAG, "dock: adelante estaba desviado %.0f° después de %u traslados caminando%s",
             s_fwd_valid ? norm180(s_fwd - h) : 0.0f, (unsigned) s_walks, s_fwd_valid ? "" : " (sin valor previo)");
    s_fwd = h;
    s_fwd_valid = 1;
    this->fwd_var_ = FWD_VAR_SURE;
    s_walks = 0;
    this->dock_aligned_ = true;
  }

  if (this->face_ == FACE_UNKNOWN)
    return;
  // En mano no hay perilla ni deslizamiento; la sacudida sí, que se hace en el aire.
  // Mientras la cara de arriba no sea la anunciada, tampoco: el gesto iría a la cara anterior.
  const bool face_settled = !this->carried_ && cand == this->face_ && now - this->face_changed_ms_ > 500;
  const int up_axis = this->face_ / 2;
  const float up_sign = (this->face_ % 2 == 0) ? 1.0f : -1.0f;

  // ---- 3. perilla: giro alrededor del eje vertical ----
  // w_cw > 0 = horario visto desde arriba (regla de la mano derecha invertida).
  const float w_cw = -gyr[up_axis] * up_sign;
  if (face_settled && now - this->last_slide_ms_ > 300 && std::fabs(w_cw) > this->rotation_deadband_ &&
      std::fabs(w_cw) > 0.7f * rot &&
      !(this->tap_pending_ && now - this->tap_pending_ms_ <= TAP_CONFIRM_TIMEOUT_MS)) {
    this->knob_angle_ += w_cw * dt;
    this->knob_accum_ += w_cw * dt;
    this->last_rotate_ms_ = now;
    while (this->knob_accum_ >= this->step_degrees_) {
      this->knob_accum_ -= this->step_degrees_;
      this->last_knob_step_ms_ = now;
      this->rotate_cb_.call(1);
      this->fire_gesture_("rotate_cw");
      if (this->knob_angle_sensor_ != nullptr)
        this->knob_angle_sensor_->publish_state(this->knob_angle_);
    }
    while (this->knob_accum_ <= -this->step_degrees_) {
      this->knob_accum_ += this->step_degrees_;
      this->last_knob_step_ms_ = now;
      this->rotate_cb_.call(-1);
      this->fire_gesture_("rotate_ccw");
      if (this->knob_angle_sensor_ != nullptr)
        this->knob_angle_sensor_->publish_state(this->knob_angle_);
    }
  } else if (face_settled && std::fabs(w_cw) > this->rotation_deadband_ && std::fabs(w_cw) > 0.7f * rot) {
    // Toque pendiente (2026-12-10): el dedo hace cabecear el cubo y el giróscopo ve un giro corto.
    // Antes eso anulaba el toque sin log, o salía como un paso de perilla. Ahora el giro se guarda
    // aparte: si el toque se confirma se tira, y si el cubo siguió girando, check_tap_ lo devuelve.
    this->knob_held_ += w_cw * dt;
  }

  // ---- 4. deslizamiento: pulso de aceleración lineal en un eje horizontal, seguido
  //         del pulso de frenado de signo contrario ----
  // Lo bloquea un clic de perilla reciente, no cualquier giro: al empujar el cubo con la mano
  // siempre cabecea o gira unos grados, y eso no lo convierte en otra cosa.
  const bool slide_allowed = face_settled && now - this->last_knob_step_ms_ > 300;
  float hx, hy;  // aceleración horizontal en el mundo
  this->to_world_(lia, &hx, &hy);
  if (slide_allowed) {
    if (this->slide_state_ == SLIDE_IDLE) {
      // Un golpe recién marcado por el chip hace temblar los ejes horizontales: no es un empuje.
      const bool tap_just_now = this->tap_pending_ && now - this->tap_pending_ms_ < TAP_OVER_SLIDE_MS;
      if (rot < 150.0f && !tap_just_now) {
        // Fuerza y dirección en el plano de la mesa y en el mundo: así da lo mismo cómo esté girado el
        // cubo. La dirección final es la del empujón entero, no la de la primera muestra.
        const float push = std::sqrt(hx * hx + hy * hy);
        if (push > this->slide_threshold_) {
          this->slide_state_ = SLIDE_PULSE;
          this->slide_imp_[0] = hx * dt;
          this->slide_imp_[1] = hy * dt;
          this->slide_peak_ = push;
          this->slide_vert_peak_ = std::fabs(lia[up_axis]);
          this->slide_pulse_n_ = 1;
          this->slide_start_ms_ = now;
        }
      }
    } else if (this->slide_state_ == SLIDE_PULSE) {
      const float in = std::sqrt(this->slide_imp_[0] * this->slide_imp_[0] + this->slide_imp_[1] * this->slide_imp_[1]);
      const float a = in > 1e-6f ? (hx * this->slide_imp_[0] + hy * this->slide_imp_[1]) / in : 0.0f;
      if (std::fabs(lia[up_axis]) > this->slide_vert_peak_)
        this->slide_vert_peak_ = std::fabs(lia[up_axis]);
      if (a > 0.0f) {
        this->slide_imp_[0] += hx * dt;
        this->slide_imp_[1] += hy * dt;
        if (a > this->slide_peak_)
          this->slide_peak_ = a;
        if (a > 0.5f * this->slide_threshold_ && this->slide_pulse_n_ < 255)
          this->slide_pulse_n_++;
      }
      if (a < -0.5f * this->slide_threshold_) {
        if (this->slide_pulse_n_ < SLIDE_MIN_PULSE_N || this->slide_vert_peak_ > this->slide_peak_) {
          // Un golpe da un pico de una muestra que rebota enseguida, y sobre todo en vertical.
          ESP_LOGD(TAG, "deslizamiento descartado: golpe (pulso %u, horizontal %.1f, vertical %.1f m/s²)",
                   this->slide_pulse_n_, this->slide_peak_, this->slide_vert_peak_);
          this->slide_state_ = SLIDE_IDLE;
        } else {
          // Frenado: candidato. Sale enseguida (80 ms) si el empujón fue suave; si fue fuerte puede ser el
          // primer pico de una sacudida, y espera 250 ms a ver si viene el segundo.
          this->prev_slide_ms_ = this->last_slide_ms_;
          this->last_slide_ms_ = now;
          this->slide_confirm_ms_ = now;
          this->slide_state_ = SLIDE_CONFIRM;
        }
      } else if (now - this->slide_start_ms_ > 600) {
        ESP_LOGD(TAG, "deslizamiento descartado: pico %.1f m/s² sin frenado", this->slide_peak_);
        this->slide_state_ = SLIDE_IDLE;  // empuje continuo o traslado: no es un gesto
      }
    }
  } else if (this->slide_state_ == SLIDE_PULSE) {
    ESP_LOGD(TAG, "deslizamiento descartado: %s",
             this->carried_ ? "en mano" : (face_settled ? "perilla" : "cara sin asentar"));
    this->slide_state_ = SLIDE_IDLE;
  }
  // Si el chip marcó un toque en el mismo movimiento, se espera a ver cuál de los dos fue.
  const uint32_t slide_wait = this->slide_peak_ > 12.0f ? 250 : 80;  // 12 m/s²: umbral de pico de la sacudida
  if (this->slide_state_ == SLIDE_CONFIRM && now - this->slide_confirm_ms_ >= slide_wait && !this->tap_pending_) {
    const float rel = norm180(-std::atan2(this->slide_imp_[1], this->slide_imp_[0]) / DEG2RAD - s_fwd);
    const int quad = (int) std::lround(rel / 90.0f);
    const float off = rel - 90.0f * quad;  // cuánto se apartó del eje que eligió
    const char *name = SLIDE_NAMES[((quad % 4) + 4) % 4];
    ESP_LOGD(TAG, "empujón: %s, a %.0f° de adelante (torcido %.0f°), pico %.1f m/s², %s", name, rel, off,
             this->slide_peak_, this->get_face_name().c_str());
    // Nadie empuja siempre a 90° exactos, pero el promedio sí: corrige de a poco la deriva del rumbo.
    const float gain = std::max(PUSH_LEARN_GAIN, this->fwd_var_ / (this->fwd_var_ + PUSH_VAR));
    if (std::fabs(off) <= PUSH_LEARN_MAX_DEG || this->fwd_var_ > 2.0f * FWD_VAR_SURE) {
      s_fwd = norm180(s_fwd + gain * off);
      this->fwd_var_ *= 1.0f - gain;
    }
    this->last_slide_ms_ = now;
    this->slide_state_ = SLIDE_COOLDOWN;
    this->slide_cb_.call(std::string(name));
    this->fire_gesture_(name);
  }
  if (this->slide_state_ == SLIDE_COOLDOWN && now - this->last_slide_ms_ > 500)
    this->slide_state_ = SLIDE_IDLE;

  // ---- 5. sacudida: al menos dos picos fuertes en menos de 800 ms ----
  // Un solo pico es un empujón seco (deslizamiento) o un golpe; agitar da varios.
  const bool above = lin > 12.0f;
  if (above && !this->shake_above_) {
    if (now - this->shake_first_ms_ < 800 && now - this->shake_first_ms_ > 60 &&
        now - this->last_shake_ms_ > 1500) {
      this->last_shake_ms_ = now;
      this->tap_pending_ = false;
      if (this->slide_state_ == SLIDE_PULSE || this->slide_state_ == SLIDE_CONFIRM) {
        ESP_LOGD(TAG, "deslizamiento descartado: era una sacudida");
        this->slide_state_ = SLIDE_COOLDOWN;
        this->last_slide_ms_ = now;
      }
      this->fire_gesture_("shake");
    } else {
      this->shake_first_ms_ = now;
    }
  }
  this->shake_above_ = above;
}

// ---- 6. toque: golpe suave en la cara de arriba, con el cubo apoyado y quieto ----
// El chip marca el golpe (pendiente entre muestras a 480 Hz sobre el umbral, que vuelve a bajar
// dentro de la ventana de choque) y lo deja latcheado en TAP_SRC. Acá se descarta todo lo que no
// sea un toque: el motor háptico, apoyar o levantar el cubo, y el arranque de un giro o de un
// deslizamiento. El evento sale cuando el cubo volvió a quedar quieto, unos 60 a 150 ms después.
uint8_t LSM6DSVCubo::tap_ths_() const {
  const long ths = std::lround(this->tap_threshold_mg_ / TAP_LSB_MG);
  return (uint8_t) (ths < 1 ? 1 : (ths > 31 ? 31 : ths));
}

// El mismo umbral en los tres ejes; TAP_PRIORITY y los bits del 6D quedan en cero, como al arrancar.
void LSM6DSVCubo::write_tap_ths_() {
  const uint8_t ths = this->tap_ths_();
  this->write_reg_(REG_TAP_CFG1, ths);
  this->write_reg_(REG_TAP_CFG2, ths);
  this->write_reg_(REG_TAP_THS_6D, ths);
}

void LSM6DSVCubo::set_tap_threshold(uint16_t mg) {
  if (this->tap_configured_ && mg == 0)
    return;  // apagar el toque cambia el ODR del acelerómetro: solo desde la configuración
  this->tap_threshold_mg_ = mg;
  if (this->tap_configured_) {
    this->write_tap_ths_();
    ESP_LOGD(TAG, "umbral de toque: %u mg", (unsigned) this->tap_ths_() * 125u);
  }
}

void LSM6DSVCubo::inhibit_tap(uint32_t ms) {
  const uint32_t now = millis();
  const uint32_t elapsed = now - this->tap_inhibit_start_ms_;
  const uint32_t left = elapsed < this->tap_inhibit_len_ms_ ? this->tap_inhibit_len_ms_ - elapsed : 0;
  this->tap_inhibit_start_ms_ = now;
  this->tap_inhibit_len_ms_ = ms > left ? ms : left;
  this->tap_pending_ = false;
}

void LSM6DSVCubo::set_tap_axis_(int axis) {
  if (!this->tap_enabled_())
    return;
  // TAP_X_EN bit 3, TAP_Y_EN bit 2, TAP_Z_EN bit 1: solo el eje que apunta hacia arriba.
  const uint8_t en = (axis >= 0 && axis < 3) ? (uint8_t) (0x08 >> axis) : 0;
  this->write_reg_(REG_TAP_CFG0, TAP_CFG0_LIR | en);
}

// Un deslizamiento sin confirmar cuyo pulso arrancó junto con el golpe compite con el toque: el
// toque gana si el cubo se aquieta enseguida (check_tap_), y si no, sale el deslizamiento.
bool LSM6DSVCubo::slide_competing_(uint32_t now) const {
  if (this->slide_state_ != SLIDE_PULSE && this->slide_state_ != SLIDE_CONFIRM)
    return false;
  return now - this->slide_start_ms_ <= TAP_OVER_SLIDE_MS;
}

// El vigía ULP arranca recién acá, lo último antes de dormir: desde ese momento los pines del bus
// son del ULP, y cualquier lectura I2C de otro componente (al desarmarse) daría timeout.
void LSM6DSVCubo::on_powerdown() {
#ifdef USE_CUBO_ULP
  if (this->state_ != STATE_ARMED || this->ulp_sda_ < 0)
    return;
  const esp_err_t err = cubo_ulp_start(this->ulp_sda_, this->ulp_scl_, this->address_, REG_WAKE_UP_SRC, 0x08,
                                       this->ulp_period_ms_, this->ulp_wake_cpu_ ? 1 : 0);
  if (err != ESP_OK)
    ESP_LOGE(TAG, "vigía ULP no arrancó: %s", esp_err_to_name(err));
#endif
}

// Filtro de Mahony: integra el giróscopo y corrige la inclinación con la gravedad del SFLP. El
// rumbo (giro alrededor de la vertical) sale solo del giróscopo; con el cubo quieto no se integra,
// así la deriva del giróscopo no lo mueve.
void LSM6DSVCubo::update_orientation_(const float *grv, const float *gyr, float dt, bool moving) {
  float *q = s_q;
  float gx = moving ? gyr[0] * DEG2RAD : 0.0f;
  float gy = moving ? gyr[1] * DEG2RAD : 0.0f;
  float gz = moving ? gyr[2] * DEG2RAD : 0.0f;
  const float gn = std::sqrt(grv[0] * grv[0] + grv[1] * grv[1] + grv[2] * grv[2]);
  if (gn > 5.0f && s_orient_magic != ORIENT_MAGIC) {
    // Arranque en frío: la inclinación sale directo de la gravedad; el rumbo inicial es cualquiera.
    const float ax = grv[0] / gn, ay = grv[1] / gn, az = grv[2] / gn;
    if (az > -0.999f) {
      q[0] = 1.0f + az; q[1] = ay; q[2] = -ax; q[3] = 0.0f;
    } else {
      q[0] = 0.0f; q[1] = 1.0f; q[2] = 0.0f; q[3] = 0.0f;
    }
    const float n0 = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    for (int i = 0; i < 4; i++)
      q[i] /= n0;
    s_fwd_valid = 0;
    s_orient_magic = ORIENT_MAGIC;
    return;
  }
  if (gn > 5.0f) {
    const float ax = grv[0] / gn, ay = grv[1] / gn, az = grv[2] / gn;
    // "Arriba" del mundo visto desde el cuerpo, según el cuaternión.
    const float vx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    const float vy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    const float vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
    const float kp = moving ? 1.0f : 4.0f;
    gx += kp * (ay * vz - az * vy);
    gy += kp * (az * vx - ax * vz);
    gz += kp * (ax * vy - ay * vx);
  }
  const float w[3] = {gx / DEG2RAD, gy / DEG2RAD, gz / DEG2RAD};
  this->rotate_q_(w, dt);
}

// Gira la orientación con la velocidad angular w (dps, ejes del cubo) durante dt segundos.
void LSM6DSVCubo::rotate_q_(const float *w, float dt) {
  float *q = s_q;
  const float wn = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  if (wn > 1e-6f) {
    const float half = 0.5f * wn * DEG2RAD * dt;
    const float sn = std::sin(half) / wn, r0 = std::cos(half);
    const float r1 = w[0] * sn, r2 = w[1] * sn, r3 = w[2] * sn;
    const float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    q[0] = q0 * r0 - q1 * r1 - q2 * r2 - q3 * r3;
    q[1] = q0 * r1 + q1 * r0 + q2 * r3 - q3 * r2;
    q[2] = q0 * r2 - q1 * r3 + q2 * r0 + q3 * r1;
    q[3] = q0 * r3 + q1 * r2 - q2 * r1 + q3 * r0;
  }
  const float n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n > 1e-6f && std::isfinite(n)) {
    for (int i = 0; i < 4; i++)
      q[i] /= n;
  } else {
    q[0] = 1.0f;
    q[1] = q[2] = q[3] = 0.0f;
  }
}

// Componentes horizontales, en el mundo, de un vector del cubo.
void LSM6DSVCubo::to_world_(const float *v, float *wx, float *wy) const {
  const float *q = s_q;
  *wx = (1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) * v[0] + 2.0f * (q[1] * q[2] - q[0] * q[3]) * v[1] +
        2.0f * (q[1] * q[3] + q[0] * q[2]) * v[2];
  *wy = 2.0f * (q[1] * q[2] + q[0] * q[3]) * v[0] + (1.0f - 2.0f * (q[1] * q[1] + q[3] * q[3])) * v[1] +
        2.0f * (q[2] * q[3] - q[0] * q[1]) * v[2];
}

// Rumbo (°, horario visto desde arriba, como la perilla) del eje que de fábrica es el "adelante" de
// esa cara: -Y para las caras X y Z, +X para las caras Y. Solo se usa en el dock y sin dock previo.
float LSM6DSVCubo::face_heading_(uint8_t face) const {
  const float v[3] = {face / 2 == 1 ? 1.0f : 0.0f, face / 2 == 1 ? 0.0f : -1.0f, 0.0f};
  float wx, wy;
  this->to_world_(v, &wx, &wy);
  return -std::atan2(wy, wx) / DEG2RAD;
}

// Dejó de estar en la mano. Si caminó, lo que giró el cubo lo giró la persona: "adelante" va con él.
void LSM6DSVCubo::end_carry_() {
  const uint16_t steps = (uint16_t) (this->read_steps_() - this->carry_steps0_);
  if (steps > 0) {
    s_fwd = norm180(s_fwd + this->carry_yaw_);
    this->fwd_var_ = FWD_VAR_UNSURE;
    s_walks++;
  }
  ESP_LOGD(TAG, "en mano: giró %.0f° y %u pasos; adelante %s", this->carry_yaw_, (unsigned) steps,
           steps > 0 ? "viajó con el cubo" : "quedó donde estaba");
  this->carry_yaw_ = 0.0f;
}

void LSM6DSVCubo::set_docked(bool docked) {
  if (docked && !this->docked_) {
    this->dock_since_ms_ = millis();
    this->dock_aligned_ = false;
  }
  this->docked_ = docked;
}

// Al despertar: suma a la orientación lo que el cubo giró desde que lo agarraron. Dormido, el chip
// prende solo el giróscopo al sentir movimiento y guarda sus lecturas a 30 Hz en la FIFO (arm_wake).
void LSM6DSVCubo::replay_sleep_motion_() {
  uint8_t st[2];
  if (s_orient_magic != ORIENT_MAGIC || !this->read_bytes(REG_FIFO_STATUS1, st, 2))
    return;
  uint16_t n = (uint16_t) st[0] | ((uint16_t) (st[1] & 0x01) << 8);
  const uint16_t total = n;
  uint16_t used = 0, invalid = 0;
  uint8_t starting = 0;  // lecturas seguidas perdidas mientras arrancaba el giróscopo
  float yaw = 0.0f;
  float w[3] = {0.0f, 0.0f, 0.0f};
  while (n > 0) {
    const uint8_t k = n > 8 ? 8 : (uint8_t) n;
    uint8_t buf[8 * 7];
    if (!this->read_bytes(REG_FIFO_DATA_OUT_TAG, buf, k * 7))
      break;
    for (uint8_t i = 0; i < k; i++) {
      const uint8_t *p = buf + i * 7;
      if ((p[0] >> 3) != TAG_GYRO)
        continue;
      bool valid = true;
      for (int a = 0; a < 3; a++) {
        const int16_t raw = (int16_t) ((uint16_t) p[1 + 2 * a] | ((uint16_t) p[2 + 2 * a] << 8));
        if (raw >= 0x7FFD)  // DRDY_MASK: muestra tomada mientras el giróscopo arrancaba
          valid = false;
        w[a] = raw * GYR_LSB_DPS - s_gbias[a];
      }
      if (!valid) {
        invalid++;
        if (starting < 10)
          starting++;
        w[0] = w[1] = w[2] = 0.0f;
        continue;
      }
      // El arranque perdido, más media lectura del acelerómetro a 15 Hz que tarda en avisar: el giro
      // venía de cero, así que en ese rato fue en promedio a la mitad de la primera velocidad medida.
      const float dt = (1.0f + (starting > 0 ? 0.5f * (starting + 1) : 0.0f)) / 30.0f;
      starting = 0;
      if (std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) < GYRO_MOVING_DPS)
        continue;
      const float *q = s_q;
      const float ux = 2.0f * (q[1] * q[3] - q[0] * q[2]), uy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
      const float uz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
      yaw -= (w[0] * ux + w[1] * uy + w[2] * uz) * dt;
      this->rotate_q_(w, dt);
      used++;
    }
    n -= k;
  }
  for (int a = 0; a < 3; a++)
    this->bridge_w_[a] = w[a];
  this->bridge_ms_ = millis();
  this->bridge_pending_ = true;
  if (used == 0)
    this->fwd_var_ = FWD_VAR_SURE;  // no se movió dormido: el rumbo sigue como estaba
  this->replay_total_ = total;
  this->replay_used_ = used;
  this->replay_invalid_ = invalid;
  this->replay_yaw_ = yaw;
  this->pick_yaw_ = yaw;
}

bool LSM6DSVCubo::was_still_before_(uint32_t now) const {
  if (this->still_ && now - this->still_since_ms_ >= TAP_STILL_BEFORE_MS)
    return true;  // el golpe ni llegó a verse en las muestras de 50 Hz
  // El golpe movió el cubo hace un instante: vale el reposo que había antes de ese movimiento.
  return now - this->burst_start_ms_ <= TAP_BURST_MAX_MS && this->still_len_ms_ >= TAP_STILL_BEFORE_MS;
}

void LSM6DSVCubo::check_tap_(uint32_t now) {
  if (!this->tap_enabled_())
    return;
  uint8_t src = 0;
  if (this->read_reg_(REG_TAP_SRC, &src) && (src & TAP_SRC_SINGLE) != 0) {
    const int tap_axis = (src & 0x04) ? 0 : ((src & 0x02) ? 1 : ((src & 0x01) ? 2 : -1));
    const char *why = nullptr;
    if (this->carried_) {
      why = "en mano";
    } else if (this->face_ == FACE_UNKNOWN || this->face_candidate_ != this->face_ ||
               now - this->face_changed_ms_ <= 500) {
      why = "la cara no está asentada";
    } else if (tap_axis != this->face_ / 2) {
      why = "no fue en el eje vertical";
    } else if (now - this->tap_inhibit_start_ms_ < this->tap_inhibit_len_ms_) {
      why = "vibró el háptico";
    } else if (now - this->last_tap_ms_ < TAP_LOCKOUT_MS) {
      why = "rebote del toque anterior";
    } else if (now - this->last_rotate_ms_ < 300 || now - this->last_shake_ms_ < 300 ||
               (!this->slide_competing_(now) &&
                (this->slide_state_ != SLIDE_IDLE || now - this->last_slide_ms_ < 300))) {
      why = "giro, deslizamiento o sacudida";
    } else if (!this->was_still_before_(now)) {
      why = "el cubo no estaba quieto";
    }
    if (why != nullptr) {
      ESP_LOGD(TAG, "toque descartado: %s", why);
    } else {
      this->tap_pending_ = true;
      this->tap_pending_ms_ = now;
      this->shape_det_count_ = this->cap_count_;
      this->shape_pending_ = TAP_CAPTURE;
      this->shape_score_ = -1.0f;
      this->knob_held_ = 0.0f;
    }
  }
  if (!this->tap_pending_)
    return;
  if (this->face_candidate_ != this->face_ || now - this->tap_pending_ms_ > TAP_CONFIRM_TIMEOUT_MS) {
    ESP_LOGD(TAG, "toque descartado: el cubo siguió en movimiento (giro guardado %.1f°)", this->knob_held_);
    this->tap_pending_ = false;
    // Lo estaban girando: el giro de estos 400 ms vuelve a la perilla.
    this->knob_angle_ += this->knob_held_;
    this->knob_accum_ += this->knob_held_;
    this->knob_held_ = 0.0f;
  } else if (now - this->tap_pending_ms_ >= TAP_SETTLE_MS && this->still_ &&
             now - this->still_since_ms_ >= TAP_SETTLE_MS) {
    this->tap_pending_ = false;
    const uint32_t moved = this->still_since_ms_ - this->burst_start_ms_;
    // 2026-12-10: un toque firme con el dedo mueve el cubo 200 a 310 ms. Pasados 200 ms es empujón
    // solo si además hay un deslizamiento en curso; sin deslizamiento, recién pasados 350 ms.
    const bool sliding = this->slide_state_ == SLIDE_PULSE || this->slide_state_ == SLIDE_CONFIRM;
    if (this->burst_start_ms_ + TAP_BURST_MAX_MS >= this->tap_pending_ms_ &&
        (moved > TAP_PUSH_MOTION_MS || (sliding && moved > TAP_MOTION_MAX_MS))) {
      ESP_LOGD(TAG, "toque descartado: el cubo se movió %u ms, fue un empujón", (unsigned) moved);
      this->knob_held_ = 0.0f;
      return;  // si había un deslizamiento esperando, sale ahora
    }
    this->knob_held_ = 0.0f;  // el cabeceo del golpe no es un giro de perilla
    if (TAP_CAPTURE) {
      if (this->shape_pending_) {
        this->shape_score_ = this->tap_shape_score_(&this->shape_hv_, &this->shape_rebound_);
        this->shape_pending_ = false;
      }
      if (this->shape_score_ >= 0.0f && this->shape_score_ < TAP_SHAPE_MIN_SCORE) {
        ESP_LOGD(TAG, "toque descartado: golpe en la mesa (puntaje %.2f: horizontal/vertical %.2f, rebote %.2f)",
                 this->shape_score_, this->shape_hv_, this->shape_rebound_);
        return;
      }
      ESP_LOGD(TAG, "toque al cubo: puntaje %.2f (horizontal/vertical %.2f, rebote %.2f)", this->shape_score_,
               this->shape_hv_, this->shape_rebound_);
    }
    if (this->slide_state_ == SLIDE_PULSE || this->slide_state_ == SLIDE_CONFIRM) {
      ESP_LOGD(TAG, "deslizamiento descartado: era un toque");
      if (this->slide_state_ == SLIDE_CONFIRM)
        this->last_slide_ms_ = this->prev_slide_ms_;
      this->slide_state_ = SLIDE_IDLE;
    }
    this->last_tap_ms_ = now;
    this->last_motion_ms_ = now;  // cuenta como actividad: no dormirse justo después de un toque
    this->idle_fired_ = false;
    this->tap_cb_.call();
    this->fire_gesture_("tap");
  }
}

// Medición de despertares (2026-12-24): las lecturas del acelerómetro que hizo el vigía ULP antes
// de despertar, una cada período del vigía (100 ms), la más vieja primero. Para cada una: el vector
// en mg, su módulo, el ángulo respecto de la primera lectura del sueño (cuánto cambió la
// orientación) y si el IMU tenía el wake-up marcado (WU). Sirve para separar golpes en la mesa de
// levantarlo. Es temporal: se saca cuando se elija el filtro.
void LSM6DSVCubo::dump_ulp_samples_() {
#ifdef USE_CUBO_ULP
  static const float MG = 0.122f;  // ±4 g
  int16_t rx, ry, rz;
  if (!cubo_ulp_reference(&rx, &ry, &rz))
    return;
  const float r[3] = {rx * MG, ry * MG, rz * MG};
  const float rn = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
  const auto cause = esp_sleep_get_wakeup_cause();
  const uint32_t n = cubo_ulp_sample_count();
  ESP_LOGI(TAG, "medición despertar: causa %s%s, %u lecturas en el sueño, %u con el giróscopo prendido, %u avisos descartados, referencia %.0f %.0f %.0f mg (%.0f)",
           cause == ESP_SLEEP_WAKEUP_ULP ? "movimiento" : (cause == ESP_SLEEP_WAKEUP_TIMER ? "timer" : "otra"),
           cause != ESP_SLEEP_WAKEUP_ULP ? "" : (cubo_ulp_wake_reason() == 1 ? " (inclinación sostenida)" : " (movimiento confirmado)"),
           (unsigned) cubo_ulp_sample_total(), (unsigned) cubo_ulp_active_count(), (unsigned) cubo_ulp_rejected(),
           r[0], r[1], r[2], rn);
  for (uint32_t i = 0; i < n; i++) {
    int16_t x, y, z;
    uint8_t src;
    if (!cubo_ulp_sample((int) i, &x, &y, &z, &src))
      break;
    const float a[3] = {x * MG, y * MG, z * MG};
    const float an = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float c = (an > 1.0f && rn > 1.0f) ? (a[0] * r[0] + a[1] * r[1] + a[2] * r[2]) / (an * rn) : 1.0f;
    c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
    ESP_LOGI(TAG, "medición despertar: t-%.1fs %6.0f %6.0f %6.0f mg |a| %5.0f ang %5.1f%s",
             (n - 1 - i) * this->ulp_period_ms_ / 1000.0f, a[0], a[1], a[2], an,
             std::acos(c) * 57.29578f, (src & 0x08) ? " WU" : "");
  }
#endif
}

void LSM6DSVCubo::arm_wake() {
  ESP_LOGI(TAG, "armando wake-up para deep sleep (umbral %u mg, %u muestras a 15 Hz)", this->wake_threshold_mg_,
           this->wake_duration_);
  if (this->carried_) {
    this->carried_ = false;
    this->end_carry_();
  }
  // Fusión y FIFO apagadas, giróscopo apagado, acelerómetro apagado para reconfigurarlo.
  this->write_reg_(REG_FIFO_CTRL4, FIFO_MODE_BYPASS);
  this->write_emb_(EMB_FUNC_FIFO_EN_A, 0x00);
  this->write_emb_(EMB_FUNC_EN_A, 0x00);
  this->write_reg_(REG_CTRL2, 0x00);
  this->write_reg_(REG_CTRL1, 0x00);

  // Umbral: peso del LSB según el valor pedido (7,8 / 15,6 / 31,25 mg), máximo 63 LSB.
  uint8_t w = 0;
  float lsb = 7.8125f;
  while (w < 2 && this->wake_threshold_mg_ > 63.0f * lsb) {
    w++;
    lsb *= 2.0f;
  }
  uint8_t ths = (uint8_t) std::lround(this->wake_threshold_mg_ / lsb);
  if (ths < 1)
    ths = 1;
  if (ths > 63)
    ths = 63;
  // Secuencia de la AN5763 §5.? (wake-up con filtro de pendiente y latch), con el
  // enmascarado del asentamiento del filtro para no disparar en la primera muestra.
  this->write_reg_(REG_CTRL8, FS_XL_4G);               // sin LPF2: dormido queda igual que sin toque
  this->write_reg_(REG_CTRL9, 0x20);                   // XL_FASTSETTL_MODE
  // Inactividad: acelerómetro a 15 Hz (XL_INACT_ODR = 01, igual que despierto el chip) y vuelve a
  // actividad con la primera muestra sobre su propio umbral (INACT_DUR = 00). Es más bajo que el del
  // wake-up: girarlo sobre la mesa casi no acelera, y con 80 mg el giróscopo prendía tarde y se perdía
  // parte del giro (2026-12-26). 16 mg son casi 10 veces el ruido (2,3 mg RMS en LPM1, pendiente / 2).
  uint8_t gyro_ths = (uint8_t) std::lround(GYRO_ON_MG / lsb);
  if (gyro_ths < 1)
    gyro_ths = 1;
  this->write_reg_(REG_INACTIVITY_DUR, (uint8_t) ((w << 4) | (0x01 << 2)));
  this->write_reg_(REG_INACTIVITY_THS, gyro_ths);
  this->write_reg_(REG_TAP_CFG0, 0x21);                // HW_FUNC_MASK_XL_SETTL | LIR (pendiente); toque apagado
  this->write_reg_(REG_WAKE_UP_THS, ths);
  this->write_reg_(REG_WAKE_UP_DUR, (uint8_t) (((this->wake_duration_ - 1) & 0x03) << 5));
  this->write_reg_(REG_MD1_CFG, 0x20);                 // wake-up -> INT1
  // Giróscopo automático (2026-12-26): el chip lo apaga a los 16 ciclos sin movimiento (1,07 s) y lo
  // prende solo al sentirlo. El acelerómetro no cambia nunca de modo, así el filtro de despertar ve
  // lo mismo que antes. La FIFO guarda el giro a 30 Hz: 256 lecturas, los últimos 8,5 s con movimiento.
  this->write_reg_(REG_CTRL4, 0x08);                   // DRDY_MASK: marca las muestras del arranque
  this->write_reg_(REG_FIFO_CTRL3, BDR_GY_30HZ);
  this->write_reg_(REG_FIFO_CTRL4, FIFO_MODE_CONTINUOUS);
  this->write_reg_(REG_FUNCTIONS_ENABLE, 0x83);        // INTERRUPTS_ENABLE | INACT_EN = 11 (giróscopo apagado)
  this->write_reg_(REG_CTRL1, OPMODE_LP1 | ODR_15HZ);  // acelerómetro a 15 Hz, ~7 µA
  this->write_reg_(REG_CTRL2, OPMODE_HP | ODR_60HZ);   // solo corre con movimiento
  delay(80);
  this->clear_interrupt();
  this->state_ = STATE_ARMED;
  uint8_t c1 = 0xEE, c2 = 0xEE;
  this->read_reg_(REG_CTRL1, &c1);
  this->read_reg_(REG_CTRL2, &c2);
  ESP_LOGI("sueño", "IMU: CTRL1=0x%02X CTRL2=0x%02X; acelerómetro %s, giróscopo %s", c1, c2,
           c1 == (OPMODE_LP1 | ODR_15HZ) ? "bajo consumo 15 Hz OK" : "NO en bajo consumo",
           c2 == (OPMODE_HP | ODR_60HZ) ? "automático OK" : "MAL CONFIGURADO");
}

void LSM6DSVCubo::clear_interrupt() {
  uint8_t src = 0;
  this->read_reg_(REG_WAKE_UP_SRC, &src);
  this->read_reg_(REG_TAP_SRC, &src);  // un toque latcheado también sostiene INT1
}

void LSM6DSVCubo::dump_config() {
  ESP_LOGCONFIG(TAG, "LSM6DSV16X cubo:");
  LOG_I2C_DEVICE(this);
  ESP_LOGCONFIG(TAG, "  Paso perilla: %.1f°, banda muerta %.1f dps", this->step_degrees_, this->rotation_deadband_);
  ESP_LOGCONFIG(TAG, "  Umbral deslizamiento: %.1f m/s²", this->slide_threshold_);
  ESP_LOGCONFIG(TAG, "  Idle: %u ms (timer wake: %u ms)", (unsigned) this->idle_timeout_ms_,
                (unsigned) this->idle_timeout_timer_wake_ms_);
  ESP_LOGCONFIG(TAG, "  Wake-up: %u mg x %u muestras", this->wake_threshold_mg_, this->wake_duration_);
  if (this->tap_enabled_()) {
    ESP_LOGCONFIG(TAG, "  Toque: umbral %u mg (acelerómetro a 480 Hz)", this->tap_threshold_mg_);
  } else {
    ESP_LOGCONFIG(TAG, "  Toque: deshabilitado");
  }
  if (this->is_failed())
    ESP_LOGE(TAG, "  Fallo de comunicación con el LSM6DSV16X");
}

}  // namespace lsm6dsv_cubo
}  // namespace esphome
