# Project Map - Embedded

## Project purpose
Zero-heap, bare-metal C++17 vehicle-to-vehicle (and drone 3D) collision warning engine targeting ESP32-S3 + SX1262 (865–867 MHz GFSK, 200 kbps), paired with a Python Monte Carlo simulator and real ESP-IDF v5.4 / QEMU verification harness.

## Structure
- `core/` — Portable C++17 engine (`-fno-exceptions -fno-rtti`, zero heap): `packet`, `sal`, `ekf`, `neighbor_table`, `security`, `congestion`, `collision`, `v2v_engine`, plus `tests/` (`test_core.cpp`, `malloc_trap.cpp`).
- `hal/hal_interface.hpp` — C function-pointer HAL contract (zero vtable overhead).
- `hal/sim_hal/` — `ctypes` C ABI bridge (`v2v_sim.dll` / `v2v_sim.so`).
- `hal/esp32s3_sx1262/` — ESP-IDF drivers (`sx1262_driver`, `gnss_uart`, `imu_baro_i2c`, `crypto_atecc_mbedtls`, `esp32_hal`) and `mock_idf/` host tests.
- `firmware/` — ESP-IDF v5.4 ESP32-S3 project with `Kconfig` modes (`SELF_TEST`, `RUNTIME`, `VIRT_BRIDGE`).
- `sim/` — Python RF channel, sensor noise, S1–S8 scenarios, and `qemu_bridge.py` dual-node virtual-RF soak harness.
- `eval/` — Monte Carlo KPI benchmark runner (`run_benchmarks.py`), `metrics.json`, `history.log`.
- `docs/HARDWARE_WIRING.md` — Reference BOM, GPIO pinout, power budget, and bench bring-up checklist.
- `.github/workflows/ci.yml` — Host build/tests/zero-heap/RAM/Monte Carlo + ESP32-S3 firmware/QEMU CI.

## Relationships
- `v2v_core` depends only on `hal/hal_interface.hpp`; linked into `test_core`, `test_esp32_hal`, `v2v_sim`, and `firmware`.
- `eval/run_benchmarks.py` loads `v2v_sim` via `ctypes` and verifies S1–S8 KPIs + `heap_allocs == 0`.
- `sim/qemu_bridge.py` launches two `qemu-system-xtensa` nodes running `VIRT_BRIDGE` and routes `V2V>` UART frames through `sim/rf_channel.py`.
- `core/tests/malloc_trap.cpp` hooks `malloc`/`calloc`/`realloc`/`free` via IAT patching on `_WIN32` and `__libc_*` interposition on Linux glibc.
