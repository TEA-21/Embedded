idf_component_register(
    SRCS
        "app_main.cpp"
        "self_test.cpp"
        "runtime_tasks.cpp"
        "virt_bridge.cpp"
    REQUIRES
        v2v_core v2v_esp32_hal esp_timer freertos esp_system
        esp_driver_gpio esp_driver_spi esp_driver_uart esp_driver_i2c
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror -O2 -std=gnu++17
)
