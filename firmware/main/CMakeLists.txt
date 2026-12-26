idf_component_register(
    SRCS
        "app_main.cpp"
    REQUIRES
        v2v_core v2v_esp32_hal esp_timer freertos esp_system
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror -O2 -std=gnu++17
)
