import math
import struct
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from sim.bridge import (
    V2VNode,
    V2VSimConfig,
    V2VSimVectorInput,
    default_config,
    sign_packet_for_test,
)
from sim.rf_channel import (
    PACKET_AIRTIME_MS,
    CornerObstacle,
    PendingTransmission,
    compute_rx_power_dbm,
    is_channel_busy_at,
    resolve_rx_collisions,
)
from sim.sensor_noise import BaroNoiseModel, GnssNoiseModel, ImuNoiseModel

BASE_LAT_E7 = 129716000
BASE_LON_E7 = 775946000
BASE_ALT_CM = 92000
EARTH_RADIUS_M = 6371000.0
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi
COS_LAT0 = math.cos(BASE_LAT_E7 * 1e-7 * DEG_TO_RAD)


def enu_to_llh_e7(x_m: float, y_m: float, z_m: float) -> tuple[int, int, int]:
    lat_e7 = BASE_LAT_E7 + round((y_m / EARTH_RADIUS_M) * RAD_TO_DEG * 1e7)
    lon_e7 = BASE_LON_E7 + round((x_m / (EARTH_RADIUS_M * COS_LAT0)) * RAD_TO_DEG * 1e7)
    alt_cm = BASE_ALT_CM + round(z_m * 100.0)
    return int(lat_e7), int(lon_e7), int(alt_cm)


def pack_raw_packet(
    *,
    pseudonym_id: int,
    seq_num: int,
    timestamp_ms: int,
    x_m: float,
    y_m: float,
    z_m: float,
    vx_mps: float,
    vy_mps: float,
    vz_mps: float = 0.0,
    yaw_rate_rads: float = 0.0,
    accel_mps2: float = 0.0,
    hdop_cm: int = 120,
    length_dm: int = 45,
    width_dm: int = 18,
    status_flags: int = 0,
    version_flags: int = 0x01,
    sign: bool = True,
) -> bytes:
    lat_e7, lon_e7, alt_cm = enu_to_llh_e7(x_m, y_m, z_m)
    dim_dm = (length_dm & 0xFF) | ((width_dm & 0xFF) << 8)
    header = struct.pack(
        "<BIHIiiihhhhhHHB",
        version_flags,
        pseudonym_id,
        seq_num & 0xFFFF,
        timestamp_ms & 0xFFFFFFFF,
        lat_e7,
        lon_e7,
        alt_cm,
        max(-32768, min(32767, round(vx_mps * 100.0))),
        max(-32768, min(32767, round(vy_mps * 100.0))),
        max(-32768, min(32767, round(vz_mps * 100.0))),
        max(-32768, min(32767, round(yaw_rate_rads * 1000.0))),
        max(-32768, min(32767, round(accel_mps2 * 100.0))),
        max(0, min(65535, hdop_cm)),
        dim_dm,
        status_flags & 0xFF,
    )
    raw = header + bytes(70)
    if sign:
        return sign_packet_for_test(pseudonym_id, raw)
    return raw


@dataclass
class KinematicState:
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    yaw_rate: float = 0.0
    accel_long: float = 0.0


@dataclass
class AttackInjection:
    time_ms: float
    rx_idx: int
    raw_bytes: bytes
    rx_power_dbm: float = -65.0


@dataclass
class ScenarioSpec:
    name: str
    duration_s: float
    is_collision: bool
    t_impact_s: float | None
    num_nodes: int
    pseudonym_ids: list[int]
    state_fn: Callable[[int, float], KinematicState]
    obstacles: list[CornerObstacle] = field(default_factory=list)
    cfg_override: Callable[[V2VSimConfig], None] | None = None
    attacks: list[AttackInjection] = field(default_factory=list)
    gnss_sigma_m: float = 2.0
    verify_peer_id: int | None = None
    stagger_gnss_max_ms: float = 0.0


@dataclass
class AlertEvent:
    rx_idx: int
    peer_id: int
    delivered_ms: float
    e2e_latency_ms: float
    is_attack: bool


@dataclass
class SimRunResult:
    alerts: list[AlertEvent]
    max_steps1_7_us: float
    p99_steps1_7_us: float
    total_rx_packets: int
    total_ecdsa_calls: int
    peak_cbr: float
    total_heap_allocs: int
    attack_packets: int
    attack_alerts_or_corruptions: int
    steps1_7_samples_us: list[float] = field(default_factory=list)
    min_tx_power_dbm: int = 22
    max_n_active: int = 0


def run_simulation(spec: ScenarioSpec, seed: int, base_cfg: V2VSimConfig | None = None) -> SimRunResult:
    rng = np.random.default_rng(seed)
    cfg = V2VSimConfig()
    src_cfg = base_cfg or default_config()
    for field_name, _ in V2VSimConfig._fields_:
        setattr(cfg, field_name, getattr(src_cfg, field_name))
    if spec.cfg_override:
        spec.cfg_override(cfg)

    nodes = [V2VNode(spec.pseudonym_ids[i], cfg) for i in range(spec.num_nodes)]
    gnss_models = [GnssNoiseModel(rng, sigma_pos_m=spec.gnss_sigma_m) for _ in range(spec.num_nodes)]
    imu_models = [ImuNoiseModel(rng) for _ in range(spec.num_nodes)]
    baro_models = [BaroNoiseModel(rng) for _ in range(spec.num_nodes)]

    pending_rf: list[PendingTransmission] = []
    recent_rf: list[PendingTransmission] = []
    alerts: list[AlertEvent] = []
    steps1_7_samples_us: list[float] = []
    total_rx = 0
    peak_cbr = 0.0
    min_tx_power_dbm = 22
    max_n_active = 0
    attack_idx = 0
    sorted_attacks = sorted(spec.attacks, key=lambda a: a.time_ms)
    attack_alerts_or_corruptions = 0

    total_steps = int(round(spec.duration_s * 100.0))
    t0_ms = 10000  # Start at 10,000 ms to avoid unsigned underflow near 0

    if spec.stagger_gnss_max_ms > 0.0:
        for gm in gnss_models:
            gm.next_gnss_ms = float(t0_ms) + float(rng.uniform(0.0, spec.stagger_gnss_max_ms))

    try:
        for step in range(total_steps + 1):
            t_s = step * 0.01
            now_ms = t0_ms + step * 10
            now_us = now_ms * 1000

            truths = [spec.state_fn(i, t_s) for i in range(spec.num_nodes)]

            # 1. Step sensors & poll TX
            for i in range(spec.num_nodes):
                st = truths[i]
                near_obs = any(st.x <= obs.x_max + 15.0 and st.y <= obs.y_max + 15.0 for obs in spec.obstacles)
                gnss_ok, dx, dy, dvx, dvy, hdop = gnss_models[i].step(float(now_ms), 0.01, near_obstacle=near_obs)
                a_l, a_z, w_z = imu_models[i].sample(st.accel_long, 0.0, st.yaw_rate)
                baro_alt = baro_models[i].sample(st.z)

                lat_e7, lon_e7, alt_cm = enu_to_llh_e7(st.x + dx, st.y + dy, st.z)
                _, _, baro_cm = enu_to_llh_e7(st.x, st.y, baro_alt)

                vin = V2VSimVectorInput()
                vin.timestamp_ms = now_ms
                vin.lat_e7 = lat_e7
                vin.lon_e7 = lon_e7
                vin.alt_cm = alt_cm
                vin.baro_alt_cm = baro_cm
                vin.gnss_vx_cms = max(-32768, min(32767, round((st.vx + dvx) * 100.0)))
                vin.gnss_vy_cms = max(-32768, min(32767, round((st.vy + dvy) * 100.0)))
                vin.hdop_cm = max(50, min(65535, round(hdop * 100.0)))
                vin.vdop_cm = max(80, min(65535, round(hdop * 150.0)))
                vin.accel_long_cms2 = max(-32768, min(32767, round(a_l * 100.0)))
                vin.accel_z_cms2 = max(-32768, min(32767, round(a_z * 100.0)))
                vin.yaw_rate_mrads = max(-32768, min(32767, round(w_z * 1000.0)))
                vin.gnss_valid = 1 if gnss_ok else 0
                vin.baro_valid = 1 if (step % 5 == 0) else 0
                vin.status_flags = 0

                nodes[i].step_sensors(vin, now_us)
                tx_frames = nodes[i].poll_tx(now_ms, now_us)
                for raw_bytes, tx_pwr, _ in tx_frames:
                    tx_start_ms = float(now_ms)
                    tx_clear = False
                    for attempt in range(3):
                        if not is_channel_busy_at(i, tx_start_ms, pending_rf):
                            tx_clear = True
                            break
                        if attempt + 1 < 3:
                            tx_start_ms += float(rng.uniform(1.0, 4.0))
                    if not tx_clear:
                        continue
                    min_tx_power_dbm = min(min_tx_power_dbm, int(tx_pwr))
                    tx_pos = (st.x, st.y, st.z)
                    rx_end_ms = tx_start_ms + PACKET_AIRTIME_MS
                    for j in range(spec.num_nodes):
                        if j == i:
                            continue
                        rx_pos = (truths[j].x, truths[j].y, truths[j].z)
                        rx_pwr = compute_rx_power_dbm(tx_pos, rx_pos, float(tx_pwr), spec.obstacles)
                        pending_rf.append(
                            PendingTransmission(
                                tx_idx=i,
                                rx_idx=j,
                                tx_start_ms=tx_start_ms,
                                rx_end_ms=rx_end_ms,
                                rx_power_dbm=rx_pwr,
                                raw_bytes=raw_bytes,
                                is_attack=False,
                                gen_ms=float(now_ms),
                            )
                        )

            # 2. Inject scheduled attack frames
            while attack_idx < len(sorted_attacks) and sorted_attacks[attack_idx].time_ms <= t_s * 1000.0 + 1e-6:
                atk = sorted_attacks[attack_idx]
                tx_start = float(t0_ms) + atk.time_ms
                pending_rf.append(
                    PendingTransmission(
                        tx_idx=-1,
                        rx_idx=atk.rx_idx,
                        tx_start_ms=tx_start,
                        rx_end_ms=tx_start + PACKET_AIRTIME_MS,
                        rx_power_dbm=atk.rx_power_dbm,
                        raw_bytes=atk.raw_bytes,
                        is_attack=True,
                    )
                )
                attack_idx += 1

            # 3. Deliver RF frames whose rx_end_ms <= now_ms
            due = [tr for tr in pending_rf if tr.rx_end_ms <= float(now_ms) + 1e-6]
            if due:
                pending_rf = [tr for tr in pending_rf if tr.rx_end_ms > float(now_ms) + 1e-6]
                survivors = resolve_rx_collisions(due, interferers=due + pending_rf + recent_rf)
                recent_rf.extend(due)
                recent_rf = [tr for tr in recent_rf if tr.rx_end_ms > float(now_ms) - 20.0]
                for tr in survivors:
                    rx_node = nodes[tr.rx_idx]
                    had_verified = (
                        rx_node.has_verified_peer(spec.verify_peer_id)
                        if (tr.is_attack and spec.verify_peer_id is not None)
                        else False
                    )
                    prev_ecdsa = rx_node.get_stats().ecdsa_calls
                    rx_ms = int(round(tr.rx_end_ms))
                    alert = rx_node.on_rx(rx_ms, rx_ms * 1000, tr.raw_bytes)
                    st_after = rx_node.get_stats()

                    total_rx += 1
                    steps1_7_samples_us.append(st_after.last_steps1_7_ns / 1000.0)
                    if st_after.cbr > peak_cbr:
                        peak_cbr = st_after.cbr
                    if int(st_after.n_active) > max_n_active:
                        max_n_active = int(st_after.n_active)

                    if tr.is_attack:
                        corrupted = had_verified and (not rx_node.has_verified_peer(spec.verify_peer_id))
                        if alert.triggered or corrupted:
                            attack_alerts_or_corruptions += 1

                    if alert.triggered:
                        ecdsa_added = 60.0 if st_after.ecdsa_calls > prev_ecdsa else 0.0
                        delivered_ms = tr.rx_end_ms + ecdsa_added
                        origin_ms = tr.gen_ms if tr.gen_ms is not None else tr.tx_start_ms
                        alerts.append(
                            AlertEvent(
                                rx_idx=tr.rx_idx,
                                peer_id=int(alert.peer_id),
                                delivered_ms=delivered_ms - float(t0_ms),
                                e2e_latency_ms=delivered_ms - origin_ms,
                                is_attack=tr.is_attack,
                            )
                        )
            elif recent_rf:
                recent_rf = [tr for tr in recent_rf if tr.rx_end_ms > float(now_ms) - 20.0]

        total_ecdsa = sum(n.get_stats().ecdsa_calls for n in nodes)
        total_heap = sum(n.get_stats().heap_allocs for n in nodes)
        for n in nodes:
            st = n.get_stats()
            if st.cbr > peak_cbr:
                peak_cbr = st.cbr
            if int(st.n_active) > max_n_active:
                max_n_active = int(st.n_active)
    finally:
        for n in nodes:
            n.close()

    max_us = max(steps1_7_samples_us) if steps1_7_samples_us else 0.0
    p99_us = float(np.percentile(steps1_7_samples_us, 99)) if steps1_7_samples_us else 0.0
    return SimRunResult(
        alerts=alerts,
        max_steps1_7_us=max_us,
        p99_steps1_7_us=p99_us,
        total_rx_packets=total_rx,
        total_ecdsa_calls=total_ecdsa,
        peak_cbr=peak_cbr,
        total_heap_allocs=total_heap,
        attack_packets=len(sorted_attacks),
        attack_alerts_or_corruptions=attack_alerts_or_corruptions,
        steps1_7_samples_us=steps1_7_samples_us,
        min_tx_power_dbm=min_tx_power_dbm,
        max_n_active=max_n_active,
    )
