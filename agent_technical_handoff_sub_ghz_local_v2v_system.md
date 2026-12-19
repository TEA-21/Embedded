# Technical Handoff: Sub-GHz Local V2V Collision Warning System

**Target Audience:** Autonomous Coding & Simulation Agent  
**Objective:** Build the bare-metal C++17 V2V collision-warning engine from scratch, construct a high-fidelity multi-node physics/RF/sensor simulator, and run a recursive test-and-improve loop until all quantitative safety, latency, and security KPIs pass.

---

## 1. System Constraints & Non-Negotiable Rules

1. **Zero Cloud Dependency:** All positioning, tracking, prediction, and verification run 100% locally.
2. **Zero Persistent Storage:** Neighbor tracks exist strictly in volatile RAM with a hard TTL ($1500\text{ ms}$). Never write location history, pseudonyms, or encounter logs to disk/flash.
3. **Deterministic Bare-Metal Core:** The `core/` library must be written in portable **C++17** with **zero dynamic heap allocation** (`malloc`, `new`, `std::vector`, `std::string` are forbidden in the runtime hot path) so it compiles identically for the PC simulator and target MCUs (`ESP32-S3` / `STM32WL55`).
4. **Verify-on-Demand Cryptography:** Never run ECDSA verification on every incoming packet blindly. Run distance gating and TCPA/DCPA math first ($< 50\ \mu\text{s}$), and invoke ECDSA P-256 verification **only** when a packet represents an active or approaching collision threat.
5. **Single-Hop Primary Transport:** Design for direct 865–867 MHz GFSK broadcasts (200 kbps, 108-byte binary frame, $\approx 5.5\text{ ms}$ airtime) with an optional 1-bit `TTL` relay flag for extreme cliff bends.

---

## 2. Target Repository Structure

Create and maintain the following directory layout:

```text
v2v-subghz/
├── core/                       # Portable bare-metal C++17 (no OS/heap dependencies)
│   ├── include/
│   │   ├── packet.hpp          # 108-byte packed binary frame & serializer
│   │   ├── sal.hpp             # Sensor Abstraction Layer (Vector 3D vs Scalar UWB)
│   │   ├── ekf.hpp             # Lightweight GNSS + IMU + Baro sensor fusion
│   │   ├── neighbor_table.hpp  # Fixed-size volatile RAM table with 1.5s TTL
│   │   ├── collision.hpp       # ENU projection, gating, TCPA/DCPA, CTRV, HDOP margin
│   │   ├── security.hpp        # Verify-on-demand hook, pseudonym rotation, plausibility
│   │   └── congestion.hpp      # Adaptive TX rate/power controller for 865-867 MHz
│   └── src/                    # Corresponding .cpp implementations
├── hal/                        # Hardware Abstraction Layer
│   ├── hal_interface.hpp       # Radio, Crypto, Timer, Alert interfaces
│   ├── sim_hal/                # Host PC mock HAL wired to the simulator
│   └── esp32s3_sx1262/         # Target MCU port (Phase 4)
├── sim/                        # Discrete-event physics, RF, and sensor simulator
│   ├── world.py                # 2D/3D kinematics & obstacle geometry (corners, cliffs)
│   ├── rf_channel.py           # 865 MHz GFSK path loss, diffraction, & packet collisions
│   ├── sensor_noise.py         # GNSS multipath/drift, HDOP, IMU bias, Baro noise
│   ├── scenarios.py            # Standard + adversarial test scenario suite
│   └── bridge.py               # ctypes / pybind11 wrapper invoking C++ core/ directly
├── eval/                       # Recursive testing & optimization harness
│   ├── run_benchmarks.py       # Runs all scenarios and computes KPI scorecard
│   ├── metrics.json            # Machine-readable KPI output per iteration
│   └── history.log             # Iteration-by-iteration changelog and parameter tuning
└── CMakeLists.txt              # Builds core static lib, C++ unit tests, and sim shared lib
```

---

## 3. Data Contracts & Binary Packet Layout

### 3.1 Packed 108-Byte Broadcast Frame (`core/include/packet.hpp`)
Use `#pragma pack(push, 1)` (little-endian). Total size **must** assert `static_assert(sizeof(V2VPacket) == 108);`.

| Offset | Field | Type | Size (B) | Scaling / Notes |
| :--- | :--- | :--- | :--- | :--- |
| 0 | `version_flags` | `uint8_t` | 1 | Bits 0–3: Version (`1`); Bit 4: Mode (`0`=Vector, `1`=Scalar); Bit 5: `TTL` relay flag |
| 1 | `pseudonym_id` | `uint32_t` | 4 | Ephemeral rotating sender ID |
| 5 | `seq_num` | `uint16_t` | 2 | Monotonic packet counter per pseudonym |
| 7 | `timestamp_ms` | `uint32_t` | 4 | GNSS time-of-week in ms |
| 11 | `lat_e7` | `int32_t` | 4 | Latitude in degrees $\times 10^7$ |
| 15 | `lon_e7` | `int32_t` | 4 | Longitude in degrees $\times 10^7$ |
| 19 | `alt_cm` | `int32_t` | 4 | Fused GNSS + Baro altitude in cm |
| 23 | `vx_cms` | `int16_t` | 2 | East velocity in cm/s |
| 25 | `vy_cms` | `int16_t` | 2 | North velocity in cm/s |
| 27 | `vz_cms` | `int16_t` | 2 | Up velocity in cm/s |
| 29 | `yaw_rate_mrads` | `int16_t` | 2 | Yaw rate in mrad/s (from IMU) |
| 31 | `accel_cms2` | `int16_t` | 2 | Longitudinal acceleration in $\text{cm/s}^2$ |
| 33 | `hdop_cm` | `uint16_t` | 2 | Horizontal uncertainty bound in cm |
| 35 | `dim_dm` | `uint16_t` | 2 | Byte 0: Length (dm), Byte 1: Width (dm) |
| 37 | `status_flags` | `uint8_t` | 1 | Bit 0: GNSS spoofing flag; Bits 1–7: Fault/Battery |
| 38 | `signature` | `uint8_t[64]` | 64 | ECDSA P-256 signature over bytes `[0..37]` |
| 102 | `cert_hash` | `uint8_t[6]` | 6 | Truncated SHA-256 of active pseudonym public key |

### 3.2 Volatile Neighbor Table (`core/include/neighbor_table.hpp`)
* Fixed array: `NeighborEntry entries[32];`
* Evict any entry where `now_ms - entry.last_seen_ms > 1500` or `entry.distance_m > D_thresh`.
* Zero out memory (`memset`) on eviction.

---

## 4. Core Algorithms to Implement

### 4.1 Real-Time RX Pipeline (`core/src/collision.cpp`)
Execute strictly in this order for every incoming packet:

1. **Freshness & Replay Gate:** Reject if $|t_{\text{now}} - t_{\text{pkt}}| > 500\text{ ms}$ or `seq_num` is already seen for `pseudonym_id`.
2. **Local ENU Projection:** Convert neighbor $(\phi_j, \lambda_j, h_j)$ relative to host $(\phi_i, \lambda_i, h_i)$ with $R_E = 6{,}371{,}000\text{ m}$:
   $$x = (\lambda_j - \lambda_i) \cos(\phi_i) \cdot R_E, \qquad y = (\phi_j - \phi_i) \cdot R_E, \qquad z = h_j - h_i$$
3. **Vertical Switchback Gate (Ground Mode only):** Drop immediately if $|z| > 7.0\text{ m}$. (Bypass in Drone 3D Mode.)
4. **Speed-Adaptive Distance Gate:** Compute distance $d$ and closing speed $v_{\text{rel}}$. Drop if $d > D_{\text{thresh}}$:
   $$D_{\text{thresh}} = \max\!\bigl(D_{\text{min}},\; v_{\text{rel}} \cdot T_{\text{horizon}} + D_{\text{margin}}\bigr)$$
5. **Trajectory Prediction (CV + CTRV):**
   * **Constant Velocity (CV):** Given relative position $\mathbf{r}$ and relative velocity $\mathbf{v}$:
     $$t_{\text{CPA}} = -\frac{\mathbf{r} \cdot \mathbf{v}}{\|\mathbf{v}\|^2}, \qquad d_{\text{CPA}} = \|\mathbf{r} + \mathbf{v}\, t_{\text{CPA}}\|$$
     Drop if $\mathbf{r} \cdot \mathbf{v} \ge 0$ (moving apart).
   * **Curved Path (CTRV):** If either node's $|\omega| > \omega_{\text{thresh}}$, step-project positions over $t \in [0, T_{\text{warn}}]$ (e.g., $\Delta t = 0.2\text{ s}$) using Constant Turn Rate and Velocity to find minimum separation $d_{\text{CPA}}$ and $t_{\text{CPA}}$.
6. **Dynamic Safety Radius:**
   $$R_{\text{safe}} = \frac{W_i + W_j}{2} + k_{\text{hdop}} \cdot \sqrt{\sigma_{i,\text{hdop}}^2 + \sigma_{j,\text{hdop}}^2} + R_{\text{buffer}}$$
7. **Threat Evaluation:** Trigger candidate alert if $0 < t_{\text{CPA}} < T_{\text{warn}}$ **and** $d_{\text{CPA}} < R_{\text{safe}}$.
8. **Verify-on-Demand Crypto:** Only if Step 7 is true, call `hal_crypto_verify_ecdsa(pkt)`. Reject on failure.
9. **Physics Plausibility Check:** Compare against previous RAM entry for `pseudonym_id`. Reject if implied velocity jump $\Delta v / \Delta t > a_{\max}$ (e.g., $15\text{ m/s}^2$), teleportation occurs, or `status_flags` reports GNSS spoofing.
10. **Alert Output:** Trigger warning with urgency level based on $t_{\text{CPA}}$.

### 4.2 Adaptive Congestion Control (`core/src/congestion.cpp`)
* Track active neighbors $N_{\text{active}}$ and channel busy ratio (CBR) over a rolling $1\text{ s}$ window.
* Target airtime ceiling: $\le 25\%$ ($\approx 45\text{ packets/sec}$ total at $5.5\text{ ms}$/packet).
* Adjust host TX rate: $10\text{ Hz}$ (high speed / approaching junction), $5\text{ Hz}$ (normal), $1\text{ Hz}$ (stationary or $< 5\text{ km/h}$).
* Scale TX power down when $N_{\text{active}} > 8$ to shrink interference radius.

---

## 5. Simulation Environment Specification (`sim/`)

The simulator **must** execute the compiled C++ `core/` library directly via `ctypes` or `pybind11` (never re-implement the collision logic in Python).

### 5.1 Environmental & Noise Models
* **RF Channel (`rf_channel.py`):**
  * 865–867 MHz GFSK at 200 kbps ($5.5\text{ ms}$ packet duration).
  * Free-space path loss + single/double knife-edge diffraction loss around concrete building corners (configurable attenuation $15\text{ to }35\text{ dB}$).
  * Time-overlap collision model: if two packets overlap in time at a receiver with SIR below capture threshold ($6\text{ dB}$), drop both packets.
* **Sensor Noise (`sensor_noise.py`):**
  * GNSS: First-order Gauss-Markov correlated position drift ($\sigma = 1.5\text{ to }3.5\text{ m}$), realistic HDOP spikes near buildings/pit walls, and $5\text{ to }10\text{ Hz}$ update jitter.
  * IMU: White noise + slow bias drift at $100\text{ Hz}$.
  * Barometer: $\pm 0.5\text{ m}$ short-term noise + slow pressure drift.

### 5.2 Mandatory Scenario Suite (`scenarios.py`)
Run each scenario across **100 Monte Carlo seeds** per evaluation:

| ID | Scenario Name | Description | Primary Failure Mode Tested |
| :--- | :--- | :--- | :--- |
| `S1` | Blind 90-Degree Corner | 2 vehicles at $40\text{ km/h}$ approaching a concrete corner (NLOS) | Missed warning / late warning |
| `S2` | Highway Head-On | 2 vehicles at $80\text{ km/h}$ each ($44.4\text{ m/s}$ closing) | Static threshold too short |
| `S3` | Parallel Lane Pass | 2 vehicles passing safely in adjacent $3.2\text{ m}$ lanes with $2.5\text{ m}$ GNSS jitter | False-positive alarm spam |
| `S4` | Curved Turn-In | 1 vehicle turning around a $20\text{ m}$ radius bend toward an oncoming car | CV linear model misses curve (CTRV test) |
| `S5` | Mountain Switchback | 2 vehicles on overlapping hairpins separated by $15\text{ m}$ vertically | 2D false alarm (vertical gate test) |
| `S6` | Drone 3D Crossing | 2 UAVs at $15\text{ m/s}$ with $4\text{ m}$ vs. $15\text{ m}$ vertical separation | 3D TCPA/DCPA + barometer fusion |
| `S7` | Dense Fleet Congestion | 20 active nodes in radio range | Channel saturation & adaptive throttling |
| `S8` | Adversarial Attack | Attacker injects unsigned packets, replayed packets, and teleporting ghost cars | Security bypass & DoS CPU exhaustion |

---

## 6. Recursive Build-Test-Improve Loop (Agent Protocol)

Execute this autonomous loop until all KPIs in Section 6.1 are green across 100 Monte Carlo seeds:

1. **Build:** Compile `core/` with `-Wall -Wextra -Werror -O2` and run C++ unit tests.
2. **Simulate:** Run `python3 eval/run_benchmarks.py --seeds 100`.
3. **Inspect `eval/metrics.json`:** Identify the worst-performing scenario and root cause (e.g., high FPR in `S3` due to oversized $k_{\text{hdop}}$ or noisy yaw rate; late alerts in `S1` due to EKF lag or packet collisions).
4. **Hypothesize & Modify:** Adjust one isolated parameter or algorithm component at a time (e.g., EKF process noise $Q/R$, CTRV yaw-rate threshold, HDOP scaling $k_{\text{hdop}}$, congestion backoff curve, plausibility bounds).
5. **Log & Re-verify:** Record the hypothesis, diff, and before/after KPIs in `eval/history.log`. Revert any change that regresses another scenario.
6. **Repeat:** Continue until all acceptance criteria pass simultaneously with zero regressions.

### 6.1 Quantitative Acceptance Criteria (KPI Scorecard)

| Metric | Target Threshold | Scenarios |
| :--- | :--- | :--- |
| **True Positive Rate (TPR)** | $\ge 99.5\%$ with $t_{\text{warn}} \ge 2.5\text{ s}$ before impact | `S1`, `S2`, `S4`, `S6` (collision runs) |
| **False Positive Rate (FPR)** | $\le 1.0\%$ | `S3`, `S5`, `S6` (safe separation runs) |
| **Hot-Path Compute Time** | $< 50\ \mu\text{s}$ per packet (Steps 1–7) | All |
| **End-to-End Alert Latency** | $< 100\text{ ms}$ (RF + EKF + Math + 60 ms simulated ECDSA) | `S1`, `S2`, `S4` |
| **Verify-on-Demand Savings** | $\ge 80\%$ reduction in ECDSA calls vs. verify-all | `S7` |
| **Channel Busy Ratio (CBR)** | $< 30\%$ under 20-node load | `S7` |
| **Security Rejection Rate** | $100\%$ rejection of unsigned, replayed, and spoofed packets | `S8` |
| **Memory & Heap Safety** | $0$ heap allocations in hot path; static RAM $< 64\text{ KB}$ | All (verified via custom `malloc` trap) |

---

## 7. Phased Execution Plan

* **Phase 1 — Bare-Metal Core & Unit Tests:** Implement `core/` headers/sources, `static_assert` packet size, zero-heap allocator trap, and unit tests for ENU projection, TCPA/DCPA, CTRV, and Neighbor Table TTL eviction.
* **Phase 2 — Simulator & Baseline:** Build `sim/` and `eval/run_benchmarks.py`, bind to compiled `core/` shared library, and generate the baseline `eval/metrics.json`.
* **Phase 3 — Recursive Optimization:** Run the Section 6 loop to tune EKF fusion, CTRV switching, HDOP margins, and congestion control until all KPIs pass across 100 seeds.
* **Phase 4 — Hardware Port (`hal/esp32s3_sx1262/`):** Implement SPI driver for `SX1262` (865–867 MHz, 200 kbps GFSK, +22 dBm), UART parser for GNSS, I2C driver for IMU/Baro, and `ATECC608C` / `mbedTLS` hook for Verify-on-Demand ECDSA.