cmake_minimum_required(VERSION 3.16)
project(v2v_subghz LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_ESP32_MOCK_TESTS "Build ESP32-S3 mock-IDF driver tests" ON)

add_library(v2v_core STATIC
    core/src/packet.cpp
    core/src/sal.cpp
    core/src/ekf.cpp
    core/src/neighbor_table.cpp
    core/src/security.cpp
    core/src/congestion.cpp
    core/src/collision.cpp
    core/src/v2v_engine.cpp
)

target_include_directories(v2v_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
)

target_compile_options(v2v_core PRIVATE
    -Wall -Wextra -Werror -O2 -fno-exceptions -fno-rtti
)

add_library(v2v_sim SHARED
    hal/sim_hal/sim_hal.cpp
    hal/sim_hal/sim_bridge_c.cpp
    core/tests/malloc_trap.cpp
)

target_include_directories(v2v_sim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core/tests
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/hal/sim_hal
)

target_link_libraries(v2v_sim PRIVATE v2v_core)
target_compile_definitions(v2v_sim PRIVATE V2V_BUILD_DLL)
target_compile_options(v2v_sim PRIVATE -Wall -Wextra -Werror -O2)
set_target_properties(v2v_sim PROPERTIES PREFIX "")

if(MINGW)
    target_link_options(v2v_sim PRIVATE -static-libgcc -static-libstdc++)
endif()

add_executable(test_core
    core/tests/test_core.cpp
    core/tests/malloc_trap.cpp
    hal/sim_hal/sim_hal.cpp
)

target_include_directories(test_core PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core/tests
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/hal/sim_hal
)

target_link_libraries(test_core PRIVATE v2v_core)
target_compile_options(test_core PRIVATE -Wall -Wextra -Werror -O2)

if(BUILD_ESP32_MOCK_TESTS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/hal/esp32s3_sx1262/esp32_hal.cpp")
    add_executable(test_esp32_hal
        hal/esp32s3_sx1262/tests/test_esp32_drivers.cpp
        hal/esp32s3_sx1262/esp32_hal.cpp
        hal/esp32s3_sx1262/sx1262_driver.cpp
        hal/esp32s3_sx1262/gnss_uart.cpp
        hal/esp32s3_sx1262/imu_baro_i2c.cpp
        hal/esp32s3_sx1262/crypto_atecc_mbedtls.cpp
        hal/esp32s3_sx1262/mock_idf/mbedtls/mock_mbedtls.cpp
    )
    target_include_directories(test_esp32_hal PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/core/include
        ${CMAKE_CURRENT_SOURCE_DIR}/hal
        ${CMAKE_CURRENT_SOURCE_DIR}/hal/esp32s3_sx1262
        ${CMAKE_CURRENT_SOURCE_DIR}/hal/esp32s3_sx1262/mock_idf
    )
    target_link_libraries(test_esp32_hal PRIVATE v2v_core)
    target_compile_options(test_esp32_hal PRIVATE -Wall -Wextra -Werror -O2)
endif()
