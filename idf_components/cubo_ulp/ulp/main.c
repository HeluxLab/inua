// Programa del ULP RISC-V: una lectura I2C por corrida, a ~50 kHz, por bit-bang en drenador
// abierto (nivel 1 = soltar la línea, 0 = bajarla; los pines están en modo OD con pull-up).
#include <stdint.h>
#include "ulp_riscv.h"
#include "ulp_riscv_utils.h"
#include "ulp_riscv_gpio.h"

volatile uint32_t sda_pin = 8;
volatile uint32_t scl_pin = 9;
volatile uint32_t dev_addr = 0x6A;
volatile uint32_t src_reg = 0x45;
volatile uint32_t src_mask = 0x08;
volatile uint32_t runs = 0;
volatile uint32_t nacks = 0;
volatile uint32_t last_value = 0;
volatile uint32_t woke = 0;
// 0 = solo lee el IMU y nunca despierta al ESP32 (firmware de medición de consumo).
volatile uint32_t wake_enabled = 1;
// Medición de despertares (2026-12-24): además del WAKE_UP_SRC, cada corrida lee el acelerómetro
// (OUTX_L_A..OUTZ_H_A, 0x28..0x2D) y guarda las últimas RING_N lecturas. La primera lectura del sueño
// queda como referencia: así se ve si el cubo cambió de orientación o si fue un golpe en la mesa.
#define RING_N 16
volatile uint32_t acc_reg = 0x28;
volatile uint32_t ring_xy[RING_N];   // x en los 16 bits bajos, y en los altos
volatile uint32_t ring_zs[RING_N];   // z en los 16 bits bajos, WAKE_UP_SRC en los altos
volatile uint32_t ring_pos = 0;      // próxima posición a escribir
volatile uint32_t ring_count = 0;    // lecturas guardadas en este sueño
volatile uint32_t ref_xy = 0;
volatile uint32_t ref_zs = 0;
// Filtro de despertar (2026-12-24, con lo medido el mismo día). La inclinación se mide contra la
// referencia, la primera lectura del sueño. Despierta al ESP32 si:
//  - la inclinación pasa tilt_hi en tilt_runs lecturas seguidas (levantamiento lento, sin aviso), o
//  - después de un aviso de WAKE_UP_SRC, al menos win_need de las win_len lecturas siguientes
//    pasan tilt_lo (un golpe o una vibración vuelven a la posición de antes y se descartan).
// Umbrales en seno al cuadrado en Q12: 3° = 11, 20° = 479.
volatile uint32_t tilt_lo_q12 = 11;
volatile uint32_t tilt_hi_q12 = 479;
volatile uint32_t tilt_runs = 3;
volatile uint32_t win_len = 5;
volatile uint32_t win_need = 3;
volatile uint32_t rejected = 0;      // avisos descartados en este sueño
volatile uint32_t wake_reason = 0;   // 1 = inclinación sostenida, 2 = movimiento confirmado
// Lecturas con el IMU en actividad (WAKE_UP_SRC.SLEEP_STATE, bit 4, en 0): el giróscopo estaba prendido.
volatile uint32_t active_count = 0;
static uint32_t hi_run = 0, win_left = 0, win_hits = 0;

// 1 si el ángulo entre la referencia y a supera el umbral (sin² en Q12).
static int tilted(int32_t rx, int32_t ry, int32_t rz, int32_t ax, int32_t ay, int32_t az, uint32_t s2_q12) {
  rx >>= 2; ry >>= 2; rz >>= 2; ax >>= 2; ay >>= 2; az >>= 2;
  const int64_t dot = (int64_t) rx * ax + (int64_t) ry * ay + (int64_t) rz * az;
  if (dot <= 0)
    return 1;  // 90° o más
  const int64_t cx = (int64_t) ry * az - (int64_t) rz * ay;
  const int64_t cy = (int64_t) rz * ax - (int64_t) rx * az;
  const int64_t cz = (int64_t) rx * ay - (int64_t) ry * ax;
  const int64_t c2 = cx * cx + cy * cy + cz * cz;
  const int64_t r2 = (int64_t) rx * rx + (int64_t) ry * ry + (int64_t) rz * rz;
  const int64_t a2 = (int64_t) ax * ax + (int64_t) ay * ay + (int64_t) az * az;
  return (c2 << 12) > r2 * a2 * (int64_t) s2_q12;
}

#define T() ulp_riscv_delay_cycles(10 * ULP_RISCV_CYCLES_PER_US)

static inline void sda(int v) { ulp_riscv_gpio_output_level((gpio_num_t) sda_pin, v); }
static inline void scl(int v) { ulp_riscv_gpio_output_level((gpio_num_t) scl_pin, v); }
static inline int sda_in(void) { return ulp_riscv_gpio_get_level((gpio_num_t) sda_pin); }

static void i2c_start(void) {
  sda(1); scl(1); T();
  sda(0); T();
  scl(0); T();
}

static void i2c_stop(void) {
  sda(0); T();
  scl(1); T();
  sda(1); T();
}

static int i2c_write(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    sda((b >> i) & 1); T();
    scl(1); T();
    scl(0);
  }
  sda(1); T();
  scl(1); T();
  const int ack = !sda_in();
  scl(0); T();
  return ack;
}

static uint8_t i2c_read_nack(void);

static uint8_t i2c_read_ack(void) {
  uint8_t v = 0;
  sda(1);
  for (int i = 0; i < 8; i++) {
    T();
    scl(1); T();
    v = (uint8_t) ((v << 1) | (sda_in() ? 1 : 0));
    scl(0);
  }
  sda(0); T();  // ACK: siguen más bytes
  scl(1); T();
  scl(0); T();
  sda(1);
  return v;
}

// Lee 6 bytes seguidos desde reg (el IMU tiene IF_INC prendido). 1 si respondió.
static int read6(uint8_t reg, uint8_t *b) {
  int ok = 0;
  i2c_start();
  if (i2c_write((uint8_t) (dev_addr << 1)) && i2c_write(reg)) {
    i2c_start();
    if (i2c_write((uint8_t) ((dev_addr << 1) | 1))) {
      for (int i = 0; i < 5; i++)
        b[i] = i2c_read_ack();
      b[5] = i2c_read_nack();
      ok = 1;
    }
  }
  i2c_stop();
  return ok;
}

static uint8_t i2c_read_nack(void) {
  uint8_t v = 0;
  sda(1);
  for (int i = 0; i < 8; i++) {
    T();
    scl(1); T();
    v = (uint8_t) ((v << 1) | (sda_in() ? 1 : 0));
    scl(0);
  }
  sda(1); T();  // NACK: última lectura
  scl(1); T();
  scl(0); T();
  return v;
}

int main(void) {
  runs++;
  int ok = 0;
  uint8_t v = 0;
  i2c_start();
  if (i2c_write((uint8_t) (dev_addr << 1)) && i2c_write((uint8_t) src_reg)) {
    i2c_start();  // inicio repetido
    if (i2c_write((uint8_t) ((dev_addr << 1) | 1))) {
      v = i2c_read_nack();
      ok = 1;
    }
  }
  i2c_stop();
  if (!ok) {
    nacks++;
    return 0;
  }
  last_value = v;
  uint8_t a[6];
  if (!read6((uint8_t) acc_reg, a))
    return 0;
  const uint32_t xy = (uint32_t) a[0] | ((uint32_t) a[1] << 8) | ((uint32_t) a[2] << 16) | ((uint32_t) a[3] << 24);
  const uint32_t zs = (uint32_t) a[4] | ((uint32_t) a[5] << 8) | ((uint32_t) v << 16);
  if (ring_count == 0) {
    ref_xy = xy;
    ref_zs = zs;
  }
  ring_xy[ring_pos] = xy;
  ring_zs[ring_pos] = zs;
  ring_pos = (ring_pos + 1) % RING_N;
  ring_count++;
  if (!(v & 0x10))
    active_count++;

  const int32_t rx = (int16_t) (ref_xy & 0xFFFF), ry = (int16_t) (ref_xy >> 16), rz = (int16_t) (ref_zs & 0xFFFF);
  const int32_t ax = (int16_t) (xy & 0xFFFF), ay = (int16_t) (xy >> 16), az = (int16_t) (zs & 0xFFFF);
  uint32_t reason = 0;
  hi_run = tilted(rx, ry, rz, ax, ay, az, tilt_hi_q12) ? hi_run + 1 : 0;
  if (hi_run >= tilt_runs)
    reason = 1;
  if (!reason) {
    if (win_left) {
      win_left--;
      if (tilted(rx, ry, rz, ax, ay, az, tilt_lo_q12))
        win_hits++;
      if (win_hits >= win_need)
        reason = 2;
      else if (!win_left)
        rejected++;
    } else if (v & src_mask) {
      win_left = win_len;
      win_hits = 0;
    }
  }
  if (reason && wake_enabled) {
    wake_reason = reason;
    woke = 1;
    ulp_riscv_wakeup_main_processor();
  }
  return 0;
}
