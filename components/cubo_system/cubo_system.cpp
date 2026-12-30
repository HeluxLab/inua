#include "cubo_system.h"
#include "esphome/core/log.h"

#ifdef USE_ESP32
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#ifdef USE_WIFI
#include "esp_wifi.h"
#endif
#endif
#ifdef USE_ESP32_VARIANT_ESP32S3
#include "soc/usb_serial_jtag_struct.h"
#endif

namespace esphome {
namespace cubo_system {

static const char *const TAG = "cubo_system";

void CuboSystem::setup() {
#ifdef USE_ESP32
  // Al despertar los pines siguen retenidos como se durmieron: SD_MODE en 0 dejaba el
  // amplificador apagado, el reloj de los micrófonos quieto y ALRT en modo RTC.
  // Se sueltan antes de que el resto de los componentes los configure (prioridad alta).
  gpio_deep_sleep_hold_dis();
  for (uint8_t p : this->hold_low_pins_)
    gpio_hold_dis((gpio_num_t) p);
  if (this->low_battery_pin_ >= 0 && rtc_gpio_is_valid_gpio((gpio_num_t) this->low_battery_pin_))
    rtc_gpio_deinit((gpio_num_t) this->low_battery_pin_);
  for (uint8_t p : this->isolate_pins_) {
    rtc_gpio_hold_dis((gpio_num_t) p);
    rtc_gpio_deinit((gpio_num_t) p);
  }
  switch (esp_sleep_get_wakeup_cause()) {
    case ESP_SLEEP_WAKEUP_EXT0:
    case ESP_SLEEP_WAKEUP_ULP:  // vigía ULP: el IMU marcó movimiento
      this->wake_cause_ = "motion";
      break;
    case ESP_SLEEP_WAKEUP_EXT1: {
      // ext1 comparte el INT del cargador (dock) y el ALRT del medidor (batería baja).
      const uint64_t st = esp_sleep_get_ext1_wakeup_status();
      if (this->low_battery_pin_ >= 0 && (st & (1ULL << this->low_battery_pin_)))
        this->wake_cause_ = "low battery";
      else
        this->wake_cause_ = "dock";
      break;
    }
    case ESP_SLEEP_WAKEUP_TIMER:
      this->wake_cause_ = "timer";
      break;
    default:
      this->wake_cause_ = "power on";
      break;
  }
#endif
  ESP_LOGI(TAG, "arranque por: %s", this->wake_cause_);
  if (this->wake_cause_text_sensor_ != nullptr)
    this->wake_cause_text_sensor_->publish_state(this->wake_cause_);
}

void CuboSystem::update() {
#ifdef USE_ESP32_VARIANT_ESP32S3
  // Un host USB manda un SOF cada 1 ms; si el contador de tramas cambia, hay PC conectada.
  // Esto es independiente del driver y funciona aunque el logger no use el USB.
  const uint16_t sof = USB_SERIAL_JTAG.fram_num.sof_frame_index;
  bool connected;
  if (sof != this->last_sof_) {
    this->sof_still_ = 0;
    connected = true;
  } else {
    if (this->sof_still_ < 5)
      this->sof_still_++;
    connected = this->sof_still_ < 3;  // 3 s sin tramas = desconectado
  }
  this->last_sof_ = sof;
  if (connected != this->usb_host_) {
    this->usb_host_ = connected;
    ESP_LOGI(TAG, "host USB %s", connected ? "conectado" : "desconectado");
  }
  if (this->usb_host_binary_sensor_ != nullptr)
    this->usb_host_binary_sensor_->publish_state(this->usb_host_);
#endif
}

void CuboSystem::prepare_sleep() {
#ifdef USE_ESP32
  for (uint8_t p : this->hold_low_pins_) {
    auto pin = (gpio_num_t) p;
    gpio_reset_pin(pin);
    // gpio_reset_pin() prende el pull-up interno (~45 kΩ): contra la salida en 0 son ~73 µA por pin
    // durante todo el sueño. Medido 2026-12-06: tres pines, unos 220 µA de los 350 µA dormido.
    gpio_pullup_dis(pin);
    gpio_pulldown_dis(pin);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);
    gpio_hold_en(pin);
  }
  if (!this->hold_low_pins_.empty())
    gpio_deep_sleep_hold_en();
  // Pines al aire (2026-12-06): sin entrada, salida ni pulls durante el sueño (rtc_gpio_isolate).
  for (uint8_t p : this->isolate_pins_) {
    if (rtc_gpio_is_valid_gpio((gpio_num_t) p))
      rtc_gpio_isolate((gpio_num_t) p);
  }
  if (this->low_battery_pin_ >= 0) {
    // ALRT es open-drain sin pull-up externo: pull-up del dominio RTC, que solo sigue activo
    // en deep sleep si ese dominio queda alimentado (cuesta ~1 µA).
    auto pin = (gpio_num_t) this->low_battery_pin_;
    rtc_gpio_init(pin);
    rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pulldown_dis(pin);
    rtc_gpio_pullup_en(pin);
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  }
  ESP_LOGI(TAG, "pines retenidos en bajo para deep sleep: %u, aislados: %u", (unsigned) this->hold_low_pins_.size(),
           (unsigned) this->isolate_pins_.size());
#endif
}

void CuboSystem::on_powerdown() {
#if defined(USE_ESP32) && defined(USE_WIFI)
  wifi_ap_record_t ap;
  if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK)
    return;  // no está conectado
  if (esp_wifi_disconnect() == ESP_OK)
    delay(20);  // el aviso lo manda la tarea del Wi-Fi: hay que darle tiempo a salir
  esp_wifi_stop();
#endif
}

void CuboSystem::dump_config() {
  ESP_LOGCONFIG(TAG, "Cubo system:");
  ESP_LOGCONFIG(TAG, "  Causa del arranque: %s", this->wake_cause_);
  for (uint8_t p : this->hold_low_pins_)
    ESP_LOGCONFIG(TAG, "  Pin retenido en bajo al dormir: GPIO%u", p);
  if (this->low_battery_pin_ >= 0)
    ESP_LOGCONFIG(TAG, "  Alerta de batería baja (despertador ext1): GPIO%d", this->low_battery_pin_);
}

}  // namespace cubo_system
}  // namespace esphome
