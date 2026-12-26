# Sub-GHz Local V2V Collision Warning System

Zero-heap, bare-metal C++17 vehicle-to-vehicle (and drone 3D) collision warning engine targeting ESP32-S3 + SX1262 (865–867 MHz GFSK, 200 kbps), paired with a Python Monte Carlo simulator and real ESP-IDF v5.4 / QEMU verification harness.

## System Overview

- **108-byte packed wire frame (`V2VPacket`):** `#pragma pack(push, 1)` layout with canonical TTL-masked signing slice (`bytes[0..37]`, bit 5 cleared so 1-hop relays do not break ECDSA signatures). Supports both `Vector3D` (`mode=0`) and `ScalarUWB` (`mode=1`) via the Sensor Abstraction Layer (`core/include/sal.hpp`).
- **10-step verify-on-demand RX pipeline (`core/src/collision.cpp`):**
  1. GNSS TOW freshness (`<= 500 ms`) & wrap-safe 64-bit replay gate (`verified_*` only; exact-frame duplicate ring for non-threats)
  2. ENU projection (`R_E = 6371000 m`) relative to fused host state
  3. Vertical switchback gate (`|z| > 7.0 m` dropped in Ground mode; bypassed in Drone 3D mode)
  4. Speed-adaptive distance gate `D_thresh = max(D_min, v_rel * T_horizon + D_margin)`
  5. CV / CTRV trajectory prediction (cylindrical volume in Drone 3D mode)
  6. Dynamic safety radius `R_safe` scaled by fused HDOP
  7. Candidate threat gate (`0 < t_cpa < T_warn`, separation `< R_safe`)
  8. Verify-on-demand ECDSA P-256 (`ATECC608C` I2C with `mbedTLS` fallback, 16-entry / 200 ms negative-crypto-cache)
  9. Physics plausibility check (spoofing flag, max speed, acceleration & position bounds)
  10. Alert dispatch (`Advisory` / `Warning` / `Critical`) and verified track update
- **Decoupled lightweight EKF (`core/src/ekf.cpp`):** 4-state horizontal `[px, py, vx, vy]` + 3-state vertical `[pz, vz, baro_bias]` + low-pass yaw-rate filter with cold-start heading guard (`speed > 1.5 m/s`).
- **Volatile 32-slot RAM neighbor table (`core/src/neighbor_table.cpp`):** Fixed `NeighborEntry[32]`, hard `1500 ms` TTL with unconditional `memset` wipe on eviction, zero persistent storage.
- **1 s rolling CBR congestion control (`core/src/congestion.cpp`):** Adaptive `1 / 5 / 10 Hz` TX rate and TX power step-down (`+22 -> +14 -> +10 dBm`) targeting `<= 25%` airtime ceiling.

## Repository Layout

```text
core/                 Portable C++17 engine (-fno-exceptions -fno-rtti, zero heap)
hal/hal_interface.hpp C function-pointer HAL contract (zero vtable overhead)
hal/sim_hal/          ctypes C ABI bridge (v2v_sim.dll / v2v_sim.so)
hal/esp32s3_sx1262/   ESP-IDF drivers (SX1262, GNSS UART, IMU/Baro I2C, ATECC608C/mbedTLS) + mock_idf/
firmware/             ESP-IDF v5.4 ESP32-S3 firmware project & QEMU self-test harness
sim/                  Python discrete-event simulator, RF channel, sensor noise, S1-S8 scenarios
eval/                 Monte Carlo KPI runner, metrics.json, history.log
docs/HARDWARE_WIRING.md Reference BOM, GPIO pinout, power budget, bench bring-up checklist
```

## Quickstart

### 1. Host Build & C++ Unit Tests

```bash
cmake -S . -B build -G Ninja
cmake --build build
./build/test_core
./build/test_esp32_hal
```

Zero-heap and static RAM audit:

```bash
nm -u -C build/libv2v_core.a   # must report no malloc/calloc/realloc/free/new/delete
size build/libv2v_core.a       # .data + .bss must be < 65536 bytes
```

### 2. Python 100-Seed Monte Carlo Benchmark

```bash
python eval/run_benchmarks.py --seeds 100
```

Outputs `eval/metrics.json` and appends summary metrics to `eval/history.log`.

### 3. ESP-IDF v5.4 ESP32-S3 Firmware Build

```bash
# Source ESP-IDF v5.4 environment first (e.g. export.sh / export.ps1)
idf.py -C firmware set-target esp32s3
idf.py -C firmware build
xtensa-esp32s3-elf-nm -u -C firmware/build/esp-idf/v2v_core/libv2v_core.a
xtensa-esp32s3-elf-size firmware/build/esp-idf/v2v_core/libv2v_core.a
```

### 4. QEMU ESP32-S3 Verification

```bash
# From firmware/build/ with ESP-IDF and qemu-xtensa on PATH:
esptool.py --chip esp32s3 merge_bin --fill-flash-size 4MB -o qemu_flash.bin @flash_args
qemu-system-xtensa -nographic -machine esp32s3 \
  -drive file=qemu_flash.bin,if=mtd,format=raw \
  -global driver=timer.esp32s3.timg,property=wdt_disable,value=true
```

Look for `=== V2V_ESP32S3_QEMU_ALL_PASSED ===` on serial output.

### 5. Firmware Run Modes (`Kconfig`) & Dual-Node QEMU Soak Test

Select `V2V_RUN_MODE` via `idf.py -C firmware menuconfig` (or `SDKCONFIG_DEFAULTS`):
- `CONFIG_V2V_RUN_MODE_SELF_TEST` (default): QEMU / bench self-test harness.
- `CONFIG_V2V_RUN_MODE_RUNTIME`: FreeRTOS 3-task hardware loop (`sensor_task`, `radio_rx_task`, `tx_alert_task`).
- `CONFIG_V2V_RUN_MODE_VIRT_BRIDGE`: UART0 framed virtual-RF bridge for dual-node QEMU testing:

```bash
# Build isolated VIRT_BRIDGE 4MB flash image (firmware/build_virt/qemu_flash.bin), then run:
python sim/qemu_bridge.py
```

Look for `=== QEMU_DUAL_NODE_SOAK_PASSED ===`.

## Verified KPI Scorecard

Values from `eval/metrics.json` (100 Monte Carlo seeds per scenario) and ESP32-S3 QEMU run:

| Metric | Target | Measured |
| --- | --- | --- |
| TPR (`S1, S2, S4, S6_col`) | `>= 99.5%` | `100.0%` (`S1 100/100`, `S2 100/100`, `S4 100/100`, `S6_col 50/50`) |
| FPR (`S3, S5, S6_safe`) | `<= 1.0%` | `0.0%` (`S3 0/100`, `S5 0/100`, `S6_safe 0/50`) |
| Hot-path `p99` (`Steps 1–7`, host) | `< 50 us` | `10.0 us` (`max 5153.0 us` OS preemption spike) |
| End-to-end alert latency (`RF + 60 ms ECDSA`) | `< 100 ms` | `65.5 ms` |
| Verify-on-demand ECDSA savings (`S7`) | `>= 80%` | `100.0%` (`0 / 100000` calls) |
| Peak 1 s rolling CBR (`S7`) | `< 30%` | `11.55%` |
| Security rejection rate (`S8`) | `100%` | `100.0%` (`0 / 20000` corruptions) |
| Dynamic heap allocations (`hot path`) | `0` | `0` (`libv2v_core.a`: 0 heap symbols) |
| Static RAM (`.data + .bss`) | `< 65536 B` | `0 B` (`sizeof(V2VEngine) = 8608 B`) |
| Xtensa ESP32-S3 `libv2v_core.a` | 0 heap, `< 64 KB` | 0 heap symbols, `0 B` `.data + .bss`, `16909 B` `.text` |
| QEMU ESP32-S3 harness | All pass | `V2V_ESP32S3_QEMU_ALL_PASSED` (0 panics/resets, `heap_delta=0`) |

> Note: QEMU executes software-emulated mbedTLS P-256 (`CONFIG_MBEDTLS_HARDWARE_SHA=n` to avoid a QEMU GDMA SHA bug) and does not reflect real silicon `< 50 us` hot-path latency.

## Hardware Documentation

See [docs/HARDWARE_WIRING.md](docs/HARDWARE_WIRING.md) for the reference BOM, GPIO pinout matching `Kconfig.projbuild` defaults, 3.3 V power budget, and bench bring-up checklist.
