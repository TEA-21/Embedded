idf_component_register(
    SRCS
        "../../../hal/esp32s3_sx1262/sx1262_driver.cpp"
        "../../../hal/esp32s3_sx1262/gnss_uart.cpp"
        "../../../hal/esp32s3_sx1262/imu_baro_i2c.cpp"
        "../../../hal/esp32s3_sx1262/crypto_atecc_mbedtls.cpp"
        "../../../hal/esp32s3_sx1262/esp32_hal.cpp"
    INCLUDE_DIRS
        "../../../hal/esp32s3_sx1262"
    REQUIRES
        v2v_core esp_driver_spi esp_driver_uart esp_driver_i2c esp_timer mbedtls
    PRIV_REQUIRES
        esp_hw_support
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror -O2 -std=gnu++17
)
