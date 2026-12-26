# projectmem - Embedded

_Last updated: 2026-12-26_

## Project purpose
Zero-heap, bare-metal C++17 vehicle-to-vehicle (and drone 3D) collision warning engine targeting ESP32-S3 + SX1262 (865–867 MHz GFSK, 200 kbps), paired with a Python Monte Carlo simulator and real ESP-IDF v5.4 / QEMU verification harness.

## Recent issues
- No issues logged yet.

## Decisions
- No decisions logged yet.

## Notes
- New feature: Add ESP-IDF v5.4 ESP32-S3 firmware and real mbedTLS P-256 support [firmware/main/app_main.cpp]
- New feature: Add CI, ATECC608C I2C framing, FreeRTOS runtime, and dual-node QEMU bridge [firmware/main/app_main.cpp]

## Key files
- `firmware/main/app_main.cpp`
- `.gitignore`
- `firmware/CMakeLists.txt`
- `firmware/components/v2v_core/CMakeLists.txt`
- `firmware/components/v2v_esp32_hal/CMakeLists.txt`
- `firmware/main/CMakeLists.txt`
- `firmware/sdkconfig.defaults`
- `hal/esp32s3_sx1262/crypto_atecc_mbedtls.cpp`
- `hal/esp32s3_sx1262/crypto_atecc_mbedtls.hpp`
- `hal/esp32s3_sx1262/gnss_uart.cpp`
- `.github/workflows/ci.yml`
- `README.md`
- `core/tests/malloc_trap.cpp`
- `docs/HARDWARE_WIRING.md`
- `eval/history.log`
- `eval/metrics.json`

## Open questions
- None logged yet.
