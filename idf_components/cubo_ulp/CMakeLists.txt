# Vigía de movimiento en el coprocesador ULP RISC-V del ESP32-S3 (2026-12-04).
# Con el ESP32 dormido, el ULP lee por I2C (bit-bang en los mismos pines del bus) el registro WAKE_UP_SRC
# del IMU cada tanto y despierta al ESP32 cuando el IMU marcó movimiento.
idf_component_register(SRCS "cubo_ulp.c"
                       INCLUDE_DIRS "include"
                       REQUIRES ulp esp_driver_gpio esp_hw_support soc esp_timer)

set(ulp_app_name ulp_${COMPONENT_NAME})
set(ulp_riscv_sources "ulp/main.c")
set(ulp_exp_dep_srcs "cubo_ulp.c")
ulp_embed_binary(${ulp_app_name} "${ulp_riscv_sources}" "${ulp_exp_dep_srcs}")
