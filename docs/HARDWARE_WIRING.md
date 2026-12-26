# Hardware Wiring, BOM & Bench Bring-Up Guide

Reference bill of materials and GPIO wiring for running the `v2v_esp32s3` firmware on physical ESP32-S3 hardware. Pin assignments match the upcoming `Kconfig.projbuild` defaults in `firmware/main/`.

## Reference BOM

| Subsystem | Part | Interface | Notes |
| --- | --- | --- | --- |
| MCU | ESP32-S3-WROOM-1 (4 MB+ flash) | — | Dual-core Xtensa LX7, 3.3 V logic |
| Sub-GHz Radio | SX1262 868 MHz module (e.g. Waveshare / Ebyte E22-900M22S) | SPI2 + DIO1/BUSY/RESET | 865–867 MHz GFSK, 200 kbps, up to `+22 dBm` |
| GNSS | u-blox MAX-M10S or NEO-M9N | UART1 (115200 8N1) | Supports `$GNRMC` NMEA & UBX `NAV-PVT` |
| IMU | ICM-42688-P | I2C0 (`0x68`) | 100 Hz accel & yaw rate |
| Barometer | BMP390 | I2C0 (`0x76`) | ~20 Hz vertical altitude fusion |
| Crypto Element | Microchip ATECC608C-SSHDA | I2C0 (`0x60`) | Hardware ECDSA P-256 (`mbedTLS` fallback) |
| Alert Audio | Active piezo buzzer (3.3 V or NPN driver) | GPIO | Continuous / pulsed alert patterns |
| Alert Visual | Status LED (with 330 ohm resistor) | GPIO | Optional RGB on DevKitC GPIO48 |

## GPIO Pinout

All peripherals operate at **3.3 V logic**. Tie all GNDs together.

### SPI2 — SX1262 Sub-GHz Radio

| Signal | ESP32-S3 GPIO | Direction | Notes |
| --- | --- | --- | --- |
| `SCK` | `12` | Out | SPI2 clock |
| `MOSI` | `11` | Out | SPI2 MOSI |
| `MISO` | `13` | In | SPI2 MISO |
| `CS` (`NSS`) | `10` | Out | Active low chip select |
| `RESET` (`NRST`) | `9` | Out | Active low hardware reset |
| `BUSY` | `14` | In | Poll low before SPI transactions |
| `DIO1` | `8` | In | Rising-edge IRQ (`RxDone`, `TxDone`, `CrcErr`) |

### UART1 — GNSS Receiver (`115200 8N1`)

| Signal | ESP32-S3 GPIO | Direction | Notes |
| --- | --- | --- | --- |
| `TX` | `17` | Out | Connect to GNSS `RX` |
| `RX` | `18` | In | Connect to GNSS `TX` |

### I2C0 — Sensors & Crypto (`400 kHz`)

Add 4.7 kOhm pull-up resistors to `3.3 V` on `SDA` and `SCL` if not already populated on breakouts.

| Signal / Device | ESP32-S3 GPIO / Address | Notes |
| --- | --- | --- |
| `SDA` | `4` | Shared I2C0 data |
| `SCL` | `5` | Shared I2C0 clock |
| ICM-42688-P IMU | `0x68` | `AD0` tied to GND |
| BMP390 Barometer | `0x76` | `SDO` tied to GND |
| ATECC608C-SSHDA | `0x60` | Default 7-bit I2C address |

### Alert I/O

| Signal | ESP32-S3 GPIO | Notes |
| --- | --- | --- |
| Buzzer | `21` | Use NPN transistor/MOSFET if coil/piezo > 15 mA |
| Status LED | `48` | Default status LED pin |

## Power Budget (3.3 V Rail)

Size the 3.3 V buck regulator for **at least 500 mA continuous** (1 A recommended with bulk 100 uF + 0.1 uF decoupling near the SX1262 `VDD`).

| Component | Typical Active | Peak |
| --- | --- | --- |
| ESP32-S3-WROOM-1 (Wi-Fi/BLE off, 240 MHz) | ~60 mA | ~110 mA |
| SX1262 (`+22 dBm` TX burst, 5.5 ms/packet) | ~12 mA (RX) | **~120 mA** (TX) |
| u-blox MAX-M10S / NEO-M9N | ~15–30 mA | ~45 mA |
| ICM-42688-P | ~1 mA | ~1.5 mA |
| BMP390 | ~0.7 mA | ~1 mA |
| ATECC608C-SSHDA | ~2 mA | ~5 mA |
| Buzzer / LED | ~10–20 mA | ~30 mA |
| **Total** | **~100–125 mA** | **~312 mA** |

## Bench Bring-Up Checklist

1. **Power & Shorts:** Verify `3.3 V` to `GND` continuity and confirm rail holds `3.30 V ± 0.05 V` under load before plugging in radio/GNSS.
2. **Antenna:** Attach a tuned `868 MHz` SMA antenna to the SX1262 **before** transmitting at `+22 dBm` to avoid damaging the PA.
3. **I2C Scan:** Confirm ACK at `0x68` (IMU), `0x76` (Baro), and `0x60` (ATECC608C) at 400 kHz.
4. **ATECC608C Wake & Timing:** On real silicon, prepend the `>= 60 us` SDA wake pulse + `1.5 ms` wake delay and per-opcode execution wait before reading responses (host `mock_idf` uses single-shot `i2c_master_transmit_receive`).
5. **SX1262 Bring-Up:** Pulse `RESET` low `1 ms`, confirm `BUSY` drops low, run `Sx1262Driver::init(866000000, 200000)`, verify `DIO1` fires on `TxDone` and `RxDone` between two boards.
6. **GNSS Fix:** Place antenna outdoors or near window; verify 115200 8N1 `$GNRMC` or UBX `NAV-PVT` frames pass checksum and converge `hdop_cm`.
7. **Crypto & Rotation:** Enable `CONFIG_MBEDTLS_HARDWARE_SHA=y` on physical silicon (keep `=n` only for QEMU), verify P-256 sign/verify and pseudonym rotation.
8. **Alert I/O:** Verify buzzer/LED patterns for `Advisory` (slow pulse), `Warning` (fast pulse), and `Critical` (continuous), clearing `1500 ms` after last threat frame.
