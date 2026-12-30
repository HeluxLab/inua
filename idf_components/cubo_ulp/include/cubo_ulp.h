#pragma once
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Arranca el vigía antes de dormir: cada period_ms el ULP lee el registro reg del dispositivo
// I2C addr (pines sda/scl, que pasan al dominio RTC) y despierta al ESP32 si (valor & mask) != 0.
// wake = 0: lee igual pero no despierta nunca (para medir el consumo dormido).
esp_err_t cubo_ulp_start(int sda, int scl, uint8_t addr, uint8_t reg, uint8_t mask, uint32_t period_ms, int wake);

// Lecturas del vigía durante el último sueño (se leen al despertar, antes de que se borren).
uint32_t cubo_ulp_runs(void);
uint32_t cubo_ulp_nacks(void);
uint32_t cubo_ulp_last_value(void);
// true si el último despertar lo pidió el vigía.
int cubo_ulp_woke_us(void);

// Medición de despertares: lecturas crudas del acelerómetro (±4 g, 0,122 mg por cuenta) que hizo
// el vigía en el último sueño. cubo_ulp_sample(i): i = 0 la más vieja de las guardadas (hasta 16),
// src = WAKE_UP_SRC de esa lectura. cubo_ulp_reference: la primera lectura del sueño.
// Devuelven 0 si no hay dato.
int cubo_ulp_sample(int i, int16_t *x, int16_t *y, int16_t *z, uint8_t *src);
int cubo_ulp_reference(int16_t *x, int16_t *y, int16_t *z);
uint32_t cubo_ulp_sample_count(void);
uint32_t cubo_ulp_sample_total(void);
// Filtro de despertar: 1 = inclinación sostenida, 2 = movimiento confirmado; avisos descartados.
uint32_t cubo_ulp_wake_reason(void);
uint32_t cubo_ulp_rejected(void);
// Lecturas del último sueño con el giróscopo prendido, sobre cubo_ulp_sample_total().
uint32_t cubo_ulp_active_count(void);
// Marca de arranque (medición, temporal): µs de esp_timer cuando corrió el constructor.
uint32_t cubo_ulp_boot_us(void);

#ifdef __cplusplus
}
#endif
