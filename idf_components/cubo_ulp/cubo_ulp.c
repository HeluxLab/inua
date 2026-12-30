#include "cubo_ulp.h"
#include "ulp_cubo_ulp.h"
#include "ulp_riscv.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_sleep.h"
#include "esp_timer.h"

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_cubo_ulp_bin_start");
extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_cubo_ulp_bin_end");

// En memoria RTC: sobrevive al deep sleep y dice si el vigía quedó corriendo.
#define CUBO_ULP_MAGIC 0xC0B0517Eu
static RTC_NOINIT_ATTR uint32_t s_magic;
static RTC_NOINIT_ATTR int32_t s_sda;
static RTC_NOINIT_ATTR int32_t s_scl;
static uint32_t s_runs, s_nacks, s_last;
static int s_woke;
// Medición de despertares: copia de las últimas lecturas del acelerómetro, en orden cronológico.
#define CUBO_ULP_RING_N 16
static uint32_t s_ring_xy[CUBO_ULP_RING_N], s_ring_zs[CUBO_ULP_RING_N];
static uint32_t s_boot_us;  // marca de arranque: esp_timer al correr el constructor
static uint32_t s_ring_n, s_ref_xy, s_ref_zs, s_ring_total, s_reason, s_rejected, s_active;

static void release_pin(int pin) {
  rtc_gpio_pullup_dis((gpio_num_t) pin);
  rtc_gpio_deinit((gpio_num_t) pin);  // vuelve al GPIO digital, para el I2C de ESPHome
}

// Al arrancar, antes que todo: el ULP sigue corriendo después de despertar al ESP32 y usa los
// pines del bus. Se lo frena y se devuelven los pines antes de que ESPHome levante el I2C.
static void __attribute__((constructor)) cubo_ulp_boot(void) {
  s_boot_us = (uint32_t) esp_timer_get_time();
  if (s_magic != CUBO_ULP_MAGIC)
    return;
  s_magic = 0;
  ulp_riscv_timer_stop();
  ulp_riscv_halt();
  s_runs = ulp_runs;
  s_nacks = ulp_nacks;
  s_last = ulp_last_value;
  s_woke = (int) ulp_woke;
  {
    const uint32_t total = ulp_ring_count, pos = ulp_ring_pos;
    const uint32_t n = total < CUBO_ULP_RING_N ? total : CUBO_ULP_RING_N;
    const volatile uint32_t *xy = ulp_ring_xy;
    const volatile uint32_t *zs = ulp_ring_zs;
    for (uint32_t i = 0; i < n; i++) {
      const uint32_t k = (pos + CUBO_ULP_RING_N - n + i) % CUBO_ULP_RING_N;
      s_ring_xy[i] = xy[k];
      s_ring_zs[i] = zs[k];
    }
    s_ring_n = n;
    s_ring_total = total;
    s_ref_xy = ulp_ref_xy;
    s_ref_zs = ulp_ref_zs;
    s_reason = ulp_wake_reason;
    s_rejected = ulp_rejected;
    s_active = ulp_active_count;
  }
  release_pin(s_sda);
  release_pin(s_scl);
}

static void claim_pin(int pin) {
  const gpio_num_t g = (gpio_num_t) pin;
  rtc_gpio_init(g);
  rtc_gpio_set_level(g, 1);  // soltada
  rtc_gpio_set_direction(g, RTC_GPIO_MODE_INPUT_OUTPUT_OD);
  rtc_gpio_pulldown_dis(g);
  rtc_gpio_pullup_en(g);
}

esp_err_t cubo_ulp_start(int sda, int scl, uint8_t addr, uint8_t reg, uint8_t mask, uint32_t period_ms, int wake) {
  esp_err_t err = ulp_riscv_load_binary(ulp_main_bin_start, ulp_main_bin_end - ulp_main_bin_start);
  if (err != ESP_OK)
    return err;
  ulp_sda_pin = (uint32_t) sda;
  ulp_scl_pin = (uint32_t) scl;
  ulp_dev_addr = addr;
  ulp_src_reg = reg;
  ulp_src_mask = mask;
  ulp_runs = 0;
  ulp_nacks = 0;
  ulp_last_value = 0;
  ulp_woke = 0;
  ulp_wake_enabled = wake ? 1 : 0;
  claim_pin(sda);
  claim_pin(scl);
  s_sda = sda;
  s_scl = scl;
  s_magic = CUBO_ULP_MAGIC;
  err = ulp_set_wakeup_period(0, period_ms * 1000u);
  if (err != ESP_OK)
    return err;
  err = esp_sleep_enable_ulp_wakeup();
  if (err != ESP_OK)
    return err;
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);  // pull-ups y pines RTC
  return ulp_riscv_run();
}

uint32_t cubo_ulp_runs(void) { return s_runs; }
uint32_t cubo_ulp_nacks(void) { return s_nacks; }
uint32_t cubo_ulp_last_value(void) { return s_last; }
int cubo_ulp_woke_us(void) { return s_woke; }

static void unpack(uint32_t xy, uint32_t zs, int16_t *x, int16_t *y, int16_t *z, uint8_t *src) {
  *x = (int16_t) (xy & 0xFFFF);
  *y = (int16_t) (xy >> 16);
  *z = (int16_t) (zs & 0xFFFF);
  *src = (uint8_t) ((zs >> 16) & 0xFF);
}

int cubo_ulp_sample(int i, int16_t *x, int16_t *y, int16_t *z, uint8_t *src) {
  if (i < 0 || (uint32_t) i >= s_ring_n)
    return 0;
  unpack(s_ring_xy[i], s_ring_zs[i], x, y, z, src);
  return 1;
}

int cubo_ulp_reference(int16_t *x, int16_t *y, int16_t *z) {
  if (s_ring_total == 0)
    return 0;
  uint8_t src;
  unpack(s_ref_xy, s_ref_zs, x, y, z, &src);
  return 1;
}

uint32_t cubo_ulp_sample_count(void) { return s_ring_n; }
uint32_t cubo_ulp_sample_total(void) { return s_ring_total; }
uint32_t cubo_ulp_wake_reason(void) { return s_reason; }
uint32_t cubo_ulp_rejected(void) { return s_rejected; }
uint32_t cubo_ulp_active_count(void) { return s_active; }
uint32_t cubo_ulp_boot_us(void) { return s_boot_us; }
