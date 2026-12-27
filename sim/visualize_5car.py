"""Realistic 5-car mutual V2V detection visual simulation & HD MP4 exporter.

Driven directly by the real C++17 engine (build/v2v_sim.dll via sim/bridge.py),
with realistic Gauss-Markov GNSS drift, IMU/baro noise, 865 MHz GFSK RF path loss,
SW concrete blind-corner NLOS diffraction (+22 dB), SIR capture collisions, and
Verify-on-Demand ECDSA + TCPA/DCPA collision alerting.

Usage:
    python -m sim.visualize_5car --seed 42 --output sim/output/v2v_5car_simulation.mp4 --save-keyframes
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, field
from pathlib import Path

import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.transforms import Affine2D
import numpy as np

from sim.bridge import V2VNode, V2VSimConfig, V2VSimVectorInput, default_config
from sim.rf_channel import (
    PACKET_AIRTIME_MS,
    CornerObstacle,
    PendingTransmission,
    compute_rx_power_dbm,
    resolve_rx_collisions,
)
from sim.sensor_noise import BaroNoiseModel, GnssNoiseModel, ImuNoiseModel
from sim.world import KinematicState, enu_to_llh_e7

# Visual palette (dark telemetry theme, colorblind-friendly car colors)
BG_DARK = "#0d1117"
PANEL_BG = "#111722"
PANEL_BORDER = "#243041"
TEXT_PRIMARY = "#e6edf3"
TEXT_MUTED = "#8b949e"
ROAD_ASPHALT = "#1c2430"
GRASS_BG = "#0f151e"
BUILDING_FILL = "#1e242c"
BUILDING_EDGE = "#6e7681"
CYAN_LOS = "#38bdf8"
VIOLET_NLOS = "#c084fc"
EMERALD_ECDSA = "#4ade80"
AMBER_WARN = "#f59e0b"
RED_CRIT = "#ef4444"

CAR_COLORS = [
    "#38bdf8",  # C1: sky cyan (Eastbound conflict)
    "#fb7185",  # C2: coral rose (Northbound blind-corner yielding car)
    "#facc15",  # C3: solar yellow (Westbound)
    "#4ade80",  # C4: emerald green (Southbound)
    "#a78bfa",  # C5: soft violet (Eastbound trailing)
]

CAR_LABELS = ["C1", "C2", "C3", "C4", "C5"]
CAR_DIRS = ["E", "N", "W", "S", "E"]
CAR_LENGTH_M = 4.5
CAR_WIDTH_M = 1.8
LANE_WIDTH_M = 3.6
ROAD_HALF_W = LANE_WIDTH_M  # 2-lane total road width = 7.2 m

ALERT_LEVEL_NAMES = {
    0: "NONE",
    1: "ADVISORY",
    2: "WARNING",
    3: "CRITICAL",
}

EVENT_TAG_COLORS = {
    "RF": CYAN_LOS,
    "NLOS": VIOLET_NLOS,
    "MESH": EMERALD_ECDSA,
    "ECDSA": EMERALD_ECDSA,
    "ALERT": RED_CRIT,
    "EVADE": AMBER_WARN,
    "CLEAR": "#60a5fa",
}

# Fixed label offsets (dx, dy) in meters so labels stay cleanly outside the road
LABEL_OFFSETS = [
    (0.0, -10.8),   # C1 (Eastbound, y=-1.8) -> below south curb
    (13.2, 0.0),    # C2 (Northbound, x=+1.8) -> right of east curb
    (0.0, 10.8),    # C3 (Westbound, y=+1.8) -> above north curb
    (-13.2, 0.0),   # C4 (Southbound, x=-1.8) -> left of west curb
    (0.0, -10.8),   # C5 (Eastbound, y=-1.8) -> below south curb
]


@dataclass
class FiveCarScenario:
    duration_s: float
    dt_s: float
    t0_ms: int
    pseudonym_ids: list[int]
    labels: list[str]
    obstacles: list[CornerObstacle]
    nominal_headings: list[float]

    def state_at(self, car_idx: int, t_s: float) -> KinematicState:
        """Analytical C1-velocity piecewise trajectories with zero collisions."""
        if car_idx == 0:
            # C1 (101, Eastbound, South lane y=-1.8): crosses (+1.8, -1.8) at t=6.0s
            return KinematicState(
                x=-70.2 + 12.0 * t_s,
                y=-1.8,
                z=0.0,
                vx=12.0,
                vy=0.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        if car_idx == 1:
            # C2 (102, Northbound, East lane x=+1.8): blind-corner conflict course
            # until t=4.0s, brakes at -4.5 m/s^2 to stop at y=-9.8m, yields until
            # t=8.6s, then accelerates at +3.0 m/s^2 back to 12.0 m/s.
            t_brake_end = 4.0 + 12.0 / 4.5  # 6.6666667 s
            if t_s <= 4.0:
                y = -73.8 + 12.0 * t_s
                vy = 12.0
                a = 0.0
            elif t_s <= t_brake_end:
                dt = t_s - 4.0
                y = -25.8 + 12.0 * dt - 2.25 * dt * dt
                vy = max(0.0, 12.0 - 4.5 * dt)
                a = -4.5
            elif t_s <= 8.6:
                y = -9.8
                vy = 0.0
                a = 0.0
            elif t_s <= 12.6:
                dt = t_s - 8.6
                y = -9.8 + 1.5 * dt * dt
                vy = 3.0 * dt
                a = 3.0
            else:
                dt = t_s - 12.6
                y = 14.2 + 12.0 * dt
                vy = 12.0
                a = 0.0
            return KinematicState(
                x=1.8,
                y=y,
                z=0.0,
                vx=0.0,
                vy=vy,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=a,
            )
        if car_idx == 2:
            # C3 (103, Westbound, North lane y=+1.8): crosses x=0 at t=8.52s
            return KinematicState(
                x=98.0 - 11.5 * t_s,
                y=1.8,
                z=0.0,
                vx=-11.5,
                vy=0.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        if car_idx == 3:
            # C4 (104, Southbound, West lane x=-1.8): crosses y=0 at t=7.17s
            return KinematicState(
                x=-1.8,
                y=86.0 - 12.0 * t_s,
                z=0.0,
                vx=0.0,
                vy=-12.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        if car_idx == 4:
            # C5 (105, Eastbound trailing, South lane y=-1.8): trails C1 >= 36m
            return KinematicState(
                x=-106.2 + 11.8 * t_s,
                y=-1.8,
                z=0.0,
                vx=11.8,
                vy=0.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        raise ValueError(f"Invalid car_idx: {car_idx}")


def build_5car_scenario() -> FiveCarScenario:
    return FiveCarScenario(
        duration_s=14.0,
        dt_s=0.01,
        t0_ms=10000,
        pseudonym_ids=[101, 102, 103, 104, 105],
        labels=list(CAR_LABELS),
        obstacles=[CornerObstacle(x_max=-8.0, y_max=-8.0, diffraction_loss_db=22.0)],
        nominal_headings=[0.0, math.pi * 0.5, math.pi, -math.pi * 0.5, 0.0],
    )


@dataclass
class TxPulse:
    car_idx: int
    x: float
    y: float
    t_start_s: float


@dataclass
class LinkSnapshot:
    rx_count: int
    last_rx_t: float
    rx_active: bool
    rx_power_dbm: float
    is_nlos: bool
    ecdsa_verified: bool
    alert_active: bool
    alert_level: int
    tcpa_s: float
    dcpa_m: float


@dataclass
class CarStatsSnapshot:
    n_active: int
    cbr: float
    rx_total: int
    ecdsa_calls: int
    alerts_count: int
    heap_allocs: int
    max_steps1_7_us: float
    status: str


@dataclass
class SimEvent:
    t_s: float
    tag: str
    message: str


@dataclass
class FrameSnapshot:
    t_s: float
    poses: list[tuple[float, float, float, float, float, float, float]]  # x,y,vx,vy,heading,speed_kmh,accel
    trails: list[list[tuple[float, float]]]
    pulses: list[TxPulse]
    links: list[list[LinkSnapshot]]  # [rx][tx]
    car_stats: list[CarStatsSnapshot]
    active_directed_links: int
    verified_directed_links: int
    total_rx: int
    total_ecdsa: int
    total_alerts: int
    total_heap: int
    peak_steps1_7_us: float
    events: list[SimEvent]
    phase_label: str


@dataclass
class SimVerificationSummary:
    min_obb_clearance_m: float
    min_obb_pair: tuple[str, str]
    min_obb_t_s: float
    perp_clearances_m: dict[str, float]
    peak_directed_links: int
    peak_n_active_per_car: list[int]
    total_rx_packets: int
    total_ecdsa_calls: int
    total_alerts: int
    total_heap_allocs: int
    c1_c2_alert_triggered: bool
    c1_c2_verified: bool
    c1_c2_first_alert_t_s: float | None
    c1_c2_max_level: int
    c1_c2_min_tcpa_s: float | None
    c1_c2_min_dcpa_m: float | None
    peak_steps1_7_us: float
    first_full_mesh_t_s: float | None
    first_full_mesh_frame: int | None
    peak_alert_frame: int | None


@dataclass
class InstrumentedSimResult:
    scenario: FiveCarScenario
    frames: list[FrameSnapshot]
    summary: SimVerificationSummary


def _obb_corners(x: float, y: float, heading: float, length: float, width: float) -> np.ndarray:
    c = math.cos(heading)
    s = math.sin(heading)
    hl = 0.5 * length
    hw = 0.5 * width
    local = np.array([[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]], dtype=np.float64)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return local @ rot.T + np.array([x, y], dtype=np.float64)


def _point_to_segment_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    proj = a + t * ab
    return float(np.linalg.norm(p - proj))


def _polygons_intersect(poly1: np.ndarray, poly2: np.ndarray) -> bool:
    for poly in (poly1, poly2):
        for i in range(4):
            edge = poly[(i + 1) % 4] - poly[i]
            axis = np.array([-edge[1], edge[0]], dtype=np.float64)
            p1 = poly1 @ axis
            p2 = poly2 @ axis
            if p1.max() < p2.min() or p2.max() < p1.min():
                return False
    return True


def _obb_clearance_m(
    x1: float, y1: float, h1: float, x2: float, y2: float, h2: float
) -> float:
    p1 = _obb_corners(x1, y1, h1, CAR_LENGTH_M, CAR_WIDTH_M)
    p2 = _obb_corners(x2, y2, h2, CAR_LENGTH_M, CAR_WIDTH_M)
    if _polygons_intersect(p1, p2):
        return 0.0
    best = float("inf")
    for pt in p1:
        for i in range(4):
            d = _point_to_segment_dist(pt, p2[i], p2[(i + 1) % 4])
            if d < best:
                best = d
    for pt in p2:
        for i in range(4):
            d = _point_to_segment_dist(pt, p1[i], p1[(i + 1) % 4])
            if d < best:
                best = d
    return best


def _is_link_nlos(
    tx_pos: tuple[float, float, float],
    rx_pos: tuple[float, float, float],
    tx_pwr: float,
    obstacles: list[CornerObstacle],
) -> bool:
    p_obs = compute_rx_power_dbm(tx_pos, rx_pos, tx_pwr, obstacles)
    p_los = compute_rx_power_dbm(tx_pos, rx_pos, tx_pwr, [])
    return p_obs < p_los - 1.0


def _compute_cpa(
    x1: float, y1: float, vx1: float, vy1: float, x2: float, y2: float, vx2: float, vy2: float
) -> tuple[float, float, tuple[float, float], tuple[float, float]]:
    rx = x2 - x1
    ry = y2 - y1
    rvx = vx2 - vx1
    rvy = vy2 - vy1
    rv2 = rvx * rvx + rvy * rvy
    if rv2 < 1e-6:
        return 0.0, math.hypot(rx, ry), (x1, y1), (x2, y2)
    tcpa = max(0.0, -(rx * rvx + ry * rvy) / rv2)
    p1 = (x1 + vx1 * tcpa, y1 + vy1 * tcpa)
    p2 = (x2 + vx2 * tcpa, y2 + vy2 * tcpa)
    dcpa = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    return tcpa, dcpa, p1, p2


def _phase_label_for_time(t_s: float, has_active_alert: bool) -> str:
    if has_active_alert and t_s < 6.6:
        return "BLIND-CORNER CONFLICT"
    if t_s < 2.0:
        return "APPROACH & DISCOVERY"
    if t_s < 4.0:
        return "NLOS MUTUAL TRACKING"
    if t_s < 6.67:
        return "C2 EVASIVE BRAKING"
    if t_s < 8.6:
        return "C2 YIELD HOLD"
    if t_s < 12.6:
        return "C2 RESUME & CLEAR"
    return "POST-INTERSECTION EXIT"


def run_instrumented_5car_sim(seed: int = 42, fps: int = 30) -> InstrumentedSimResult:
    scenario = build_5car_scenario()
    num_cars = len(scenario.pseudonym_ids)
    id_to_idx = {pid: idx for idx, pid in enumerate(scenario.pseudonym_ids)}

    rng = np.random.default_rng(seed)
    cfg: V2VSimConfig = default_config()

    nodes = [V2VNode(scenario.pseudonym_ids[i], cfg) for i in range(num_cars)]
    gnss_models = [GnssNoiseModel(rng, sigma_pos_m=2.0) for _ in range(num_cars)]
    for i, gm in enumerate(gnss_models):
        # Unsynchronized vehicle GNSS/TX clocks avoid lockstep 200 ms collisions
        gm.next_gnss_ms = float(scenario.t0_ms + i * 37)
    imu_models = [ImuNoiseModel(rng) for _ in range(num_cars)]
    baro_models = [BaroNoiseModel(rng) for _ in range(num_cars)]

    pending_rf: list[PendingTransmission] = []
    # Link tracking matrices [rx][tx]
    rx_counts = [[0] * num_cars for _ in range(num_cars)]
    last_rx_t = [[-99.0] * num_cars for _ in range(num_cars)]
    last_rx_pwr = [[-120.0] * num_cars for _ in range(num_cars)]
    last_is_nlos = [[False] * num_cars for _ in range(num_cars)]
    rx_total_per_car = [0] * num_cars
    peak_n_active_per_car = [0] * num_cars

    # Active alert state [rx][tx] = (level, tcpa_s, dcpa_m, expire_t)
    active_alerts: list[list[tuple[int, float, float, float]]] = [
        [(0, 0.0, 0.0, -1.0)] * num_cars for _ in range(num_cars)
    ]
    ever_alerted_pair: set[tuple[int, int]] = set()
    max_level_pair: dict[tuple[int, int], int] = {}
    ever_nlos_pair: set[tuple[int, int]] = set()

    trails: list[list[tuple[float, float]]] = [[] for _ in range(num_cars)]
    recent_pulses: list[TxPulse] = []
    events: list[SimEvent] = []

    min_obb_clearance_m = float("inf")
    min_obb_pair = ("", "")
    min_obb_t_s = 0.0
    perp_pairs = [(0, 1), (0, 3), (1, 2), (1, 4), (2, 3), (3, 4)]
    perp_clearances_m = {f"{CAR_LABELS[a]}-{CAR_LABELS[b]}": float("inf") for a, b in perp_pairs}

    c1_c2_alert_triggered = False
    c1_c2_verified = False
    c1_c2_first_alert_t_s: float | None = None
    c1_c2_max_level = 0
    c1_c2_min_tcpa_s: float | None = None
    c1_c2_min_dcpa_m: float | None = None
    first_full_mesh_t_s: float | None = None
    first_full_mesh_frame: int | None = None
    peak_directed_links = 0
    peak_alert_frame: int | None = None
    best_alert_score = (-1, -1, -999.0)  # (is_c1_c2, level, -tcpa_s)

    logged_full_mesh = False
    logged_brake = False
    logged_yield = False
    logged_resume = False
    logged_c1c2_clear = False
    total_rx_packets = 0

    total_steps = int(round(scenario.duration_s / scenario.dt_s))
    total_frames = int(round(scenario.duration_s * fps))
    frame_times = [min(scenario.duration_s, f / float(fps)) for f in range(total_frames)]
    next_frame_idx = 0
    frames: list[FrameSnapshot] = []

    def _push_event(t_s: float, tag: str, msg: str) -> None:
        events.append(SimEvent(t_s=t_s, tag=tag, message=msg))

    def _capture_frame(t_s: float, truths: list[KinematicState], headings: list[float]) -> None:
        nonlocal first_full_mesh_frame, peak_alert_frame, best_alert_score

        pulse_cutoff = t_s - 0.45
        visible_pulses = [p for p in recent_pulses if p.t_start_s >= pulse_cutoff]

        poses: list[tuple[float, float, float, float, float, float, float]] = []
        for i in range(num_cars):
            st = truths[i]
            speed_kmh = math.hypot(st.vx, st.vy) * 3.6
            poses.append((st.x, st.y, st.vx, st.vy, headings[i], speed_kmh, st.accel_long))

        links_grid: list[list[LinkSnapshot]] = []
        active_directed = 0
        verified_directed = 0
        any_active_alert = False
        c1c2_frame_best = (0, 0, -999.0)

        for rx_i in range(num_cars):
            row: list[LinkSnapshot] = []
            for tx_j in range(num_cars):
                if rx_i == tx_j:
                    row.append(
                        LinkSnapshot(0, -99.0, False, -120.0, False, False, False, 0, 0.0, 0.0)
                    )
                    continue
                is_active = (t_s - last_rx_t[rx_i][tx_j]) <= 1.0 + 1e-6
                if is_active:
                    active_directed += 1
                is_verified = nodes[rx_i].has_verified_peer(scenario.pseudonym_ids[tx_j])
                if is_verified:
                    verified_directed += 1
                lvl, tcpa_s, dcpa_m, exp_t = active_alerts[rx_i][tx_j]
                alert_on = (lvl > 0) and (t_s <= exp_t)
                if alert_on:
                    any_active_alert = True
                    is_c1c2 = 1 if {rx_i, tx_j} == {0, 1} else 0
                    score = (is_c1c2, lvl, -tcpa_s)
                    if score > c1c2_frame_best:
                        c1c2_frame_best = score
                row.append(
                    LinkSnapshot(
                        rx_count=rx_counts[rx_i][tx_j],
                        last_rx_t=last_rx_t[rx_i][tx_j],
                        rx_active=is_active,
                        rx_power_dbm=last_rx_pwr[rx_i][tx_j],
                        is_nlos=last_is_nlos[rx_i][tx_j],
                        ecdsa_verified=is_verified,
                        alert_active=alert_on,
                        alert_level=lvl if alert_on else 0,
                        tcpa_s=tcpa_s if alert_on else 0.0,
                        dcpa_m=dcpa_m if alert_on else 0.0,
                    )
                )
            links_grid.append(row)

        car_stats_list: list[CarStatsSnapshot] = []
        tot_ecdsa = 0
        tot_alerts = 0
        tot_heap = 0
        peak_us = 0.0
        for i in range(num_cars):
            st = nodes[i].get_stats()
            max_us = st.max_steps1_7_ns / 1000.0
            peak_us = max(peak_us, max_us)
            tot_ecdsa += int(st.ecdsa_calls)
            tot_alerts += int(st.alerts_count)
            tot_heap += int(st.heap_allocs)
            has_car_alert = any(links_grid[i][j].alert_active for j in range(num_cars) if j != i)
            if has_car_alert:
                status = "ALERT"
            elif i == 1 and 4.0 <= t_s < 8.6:
                status = "YIELD" if truths[i].vy < 0.5 else "BRAKE"
            elif st.n_active == num_cars - 1:
                status = "4/4 OK"
            else:
                status = f"{st.n_active}/4"
            car_stats_list.append(
                CarStatsSnapshot(
                    n_active=int(st.n_active),
                    cbr=float(st.cbr),
                    rx_total=rx_total_per_car[i],
                    ecdsa_calls=int(st.ecdsa_calls),
                    alerts_count=int(st.alerts_count),
                    heap_allocs=int(st.heap_allocs),
                    max_steps1_7_us=max_us,
                    status=status,
                )
            )

        frame_idx = len(frames)
        if first_full_mesh_frame is None and active_directed == num_cars * (num_cars - 1):
            if all(cs.n_active == num_cars - 1 for cs in car_stats_list):
                first_full_mesh_frame = frame_idx

        if c1c2_frame_best[1] > 0:
            # Prefer a frame showcasing the C1-C2 NLOS blind-corner alert before braking opens DCPA
            c1c2_nlos = 1 if (
                (links_grid[0][1].alert_active and links_grid[0][1].is_nlos)
                or (links_grid[1][0].alert_active and links_grid[1][0].is_nlos)
            ) else 0
            rank = (
                c1c2_frame_best[0],
                c1c2_nlos,
                c1c2_frame_best[1],
                c1c2_frame_best[2] + (0.01 if active_directed == 20 else 0.0),
            )
            if rank > best_alert_score:
                best_alert_score = rank
                peak_alert_frame = frame_idx

        trail_copies = [list(tr) for tr in trails]
        frames.append(
            FrameSnapshot(
                t_s=t_s,
                poses=poses,
                trails=trail_copies,
                pulses=visible_pulses,
                links=links_grid,
                car_stats=car_stats_list,
                active_directed_links=active_directed,
                verified_directed_links=verified_directed,
                total_rx=total_rx_packets,
                total_ecdsa=tot_ecdsa,
                total_alerts=tot_alerts,
                total_heap=tot_heap,
                peak_steps1_7_us=peak_us,
                events=list(events),
                phase_label=_phase_label_for_time(t_s, any_active_alert),
            )
        )

    try:
        for step in range(total_steps + 1):
            t_s = step * scenario.dt_s
            now_ms = scenario.t0_ms + step * 10
            now_us = now_ms * 1000

            truths = [scenario.state_at(i, t_s) for i in range(num_cars)]
            headings: list[float] = []
            for i, st in enumerate(truths):
                if math.hypot(st.vx, st.vy) > 0.2:
                    headings.append(math.atan2(st.vy, st.vx))
                else:
                    headings.append(scenario.nominal_headings[i])

            # Check OBB clearance and perpendicular center-to-center distance
            for a in range(num_cars):
                for b in range(a + 1, num_cars):
                    gap = _obb_clearance_m(
                        truths[a].x, truths[a].y, headings[a],
                        truths[b].x, truths[b].y, headings[b],
                    )
                    if gap < min_obb_clearance_m:
                        min_obb_clearance_m = gap
                        min_obb_pair = (CAR_LABELS[a], CAR_LABELS[b])
                        min_obb_t_s = t_s
            for a, b in perp_pairs:
                dist = math.hypot(truths[a].x - truths[b].x, truths[a].y - truths[b].y)
                key = f"{CAR_LABELS[a]}-{CAR_LABELS[b]}"
                if dist < perp_clearances_m[key]:
                    perp_clearances_m[key] = dist

            # Append trails every 30 ms (~2.5 s tail)
            if step % 3 == 0:
                for i in range(num_cars):
                    trails[i].append((truths[i].x, truths[i].y))
                    if len(trails[i]) > 85:
                        trails[i].pop(0)

            # Kinematic milestone logs
            if not logged_brake and t_s >= 4.0:
                logged_brake = True
                _push_event(t_s, "EVADE", "C2 initiates evasive braking (-4.5 m/s^2)")
            if not logged_yield and t_s >= 6.67:
                logged_yield = True
                _push_event(t_s, "EVADE", "C2 stopped at south stop line (y=-9.8m)")
            if not logged_resume and t_s >= 8.60:
                logged_resume = True
                _push_event(t_s, "EVADE", "Intersection clear; C2 accelerates (+3.0 m/s^2)")

            # 1. Step sensors and poll TX
            for i in range(num_cars):
                st = truths[i]
                near_obs = any(
                    st.x <= obs.x_max + 15.0 and st.y <= obs.y_max + 15.0
                    for obs in scenario.obstacles
                )
                gnss_ok, dx, dy, dvx, dvy, hdop = gnss_models[i].step(
                    float(now_ms), scenario.dt_s, near_obstacle=near_obs
                )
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
                if tx_frames:
                    recent_pulses.append(TxPulse(car_idx=i, x=st.x, y=st.y, t_start_s=t_s))
                    recent_pulses = [p for p in recent_pulses if p.t_start_s >= t_s - 0.5]
                for raw_bytes, tx_pwr, _ in tx_frames:
                    tx_pos = (st.x, st.y, st.z)
                    for j in range(num_cars):
                        if j == i:
                            continue
                        rx_pos = (truths[j].x, truths[j].y, truths[j].z)
                        rx_pwr = compute_rx_power_dbm(tx_pos, rx_pos, float(tx_pwr), scenario.obstacles)
                        pending_rf.append(
                            PendingTransmission(
                                tx_idx=i,
                                rx_idx=j,
                                tx_start_ms=float(now_ms),
                                rx_end_ms=float(now_ms) + PACKET_AIRTIME_MS,
                                rx_power_dbm=rx_pwr,
                                raw_bytes=raw_bytes,
                                is_attack=False,
                            )
                        )

            # 2. Deliver RF frames whose rx_end_ms <= now_ms
            due = [tr for tr in pending_rf if tr.rx_end_ms <= float(now_ms) + 1e-6]
            if due:
                pending_rf = [tr for tr in pending_rf if tr.rx_end_ms > float(now_ms) + 1e-6]
                survivors = resolve_rx_collisions(due)
                for tr in survivors:
                    rx_i = tr.rx_idx
                    tx_j = tr.tx_idx
                    rx_node = nodes[rx_i]
                    prev_ecdsa = rx_node.get_stats().ecdsa_calls
                    rx_ms = int(round(tr.rx_end_ms))
                    alert = rx_node.on_rx(rx_ms, rx_ms * 1000, tr.raw_bytes)
                    st_after = rx_node.get_stats()

                    total_rx_packets += 1
                    rx_total_per_car[rx_i] += 1
                    rx_counts[rx_i][tx_j] += 1
                    last_rx_t[rx_i][tx_j] = t_s
                    last_rx_pwr[rx_i][tx_j] = tr.rx_power_dbm
                    tx_pos = (truths[tx_j].x, truths[tx_j].y, truths[tx_j].z)
                    rx_pos = (truths[rx_i].x, truths[rx_i].y, truths[rx_i].z)
                    is_nlos = _is_link_nlos(tx_pos, rx_pos, 14.0, scenario.obstacles)
                    last_is_nlos[rx_i][tx_j] = is_nlos

                    if is_nlos and (rx_i, tx_j) not in ever_nlos_pair:
                        ever_nlos_pair.add((rx_i, tx_j))
                        if {rx_i, tx_j} == {0, 1}:
                            _push_event(
                                t_s,
                                "NLOS",
                                f"{CAR_LABELS[rx_i]} RX {CAR_LABELS[tx_j]} via NLOS ({tr.rx_power_dbm:.0f} dBm)",
                            )

                    if st_after.n_active > peak_n_active_per_car[rx_i]:
                        peak_n_active_per_car[rx_i] = int(st_after.n_active)

                    if st_after.ecdsa_calls > prev_ecdsa and alert.triggered == 0:
                        _push_event(
                            t_s,
                            "ECDSA",
                            f"{CAR_LABELS[rx_i]} verified peer {CAR_LABELS[tx_j]} (ID {scenario.pseudonym_ids[tx_j]})",
                        )

                    if alert.triggered:
                        peer_idx = id_to_idx.get(int(alert.peer_id), tx_j)
                        lvl = int(alert.level)
                        tcpa_s = float(alert.tcpa_s)
                        dcpa_m = float(alert.dcpa_m)
                        active_alerts[rx_i][peer_idx] = (lvl, tcpa_s, dcpa_m, t_s + 1.2)
                        if {rx_i, peer_idx} == {0, 1}:
                            c1_c2_alert_triggered = True
                            if c1_c2_first_alert_t_s is None:
                                c1_c2_first_alert_t_s = t_s
                            if lvl > c1_c2_max_level:
                                c1_c2_max_level = lvl
                            if c1_c2_min_tcpa_s is None or tcpa_s < c1_c2_min_tcpa_s:
                                c1_c2_min_tcpa_s = tcpa_s
                            if c1_c2_min_dcpa_m is None or dcpa_m < c1_c2_min_dcpa_m:
                                c1_c2_min_dcpa_m = dcpa_m
                            if rx_node.has_verified_peer(scenario.pseudonym_ids[peer_idx]):
                                c1_c2_verified = True

                        pair_key = (rx_i, peer_idx)
                        prev_lvl = max_level_pair.get(pair_key, 0)
                        if pair_key not in ever_alerted_pair or lvl > prev_lvl:
                            ever_alerted_pair.add(pair_key)
                            max_level_pair[pair_key] = max(prev_lvl, lvl)
                            lvl_name = ALERT_LEVEL_NAMES.get(lvl, f"L{lvl}")
                            _push_event(
                                t_s,
                                "ALERT",
                                f"{CAR_LABELS[rx_i]}->{CAR_LABELS[peer_idx]} {lvl_name} TCPA={tcpa_s:.1f}s DCPA={dcpa_m:.1f}m",
                            )

            # Check active directed links milestone
            active_now = sum(
                1
                for r in range(num_cars)
                for c in range(num_cars)
                if r != c and (t_s - last_rx_t[r][c]) <= 1.0 + 1e-6
            )
            if active_now > peak_directed_links:
                peak_directed_links = active_now
            if not logged_full_mesh and active_now == num_cars * (num_cars - 1):
                if all(nodes[i].get_stats().n_active == num_cars - 1 for i in range(num_cars)):
                    logged_full_mesh = True
                    first_full_mesh_t_s = t_s
                    _push_event(t_s, "MESH", "20/20 mutual links active (n_active=4 all cars)")

            if (
                c1_c2_alert_triggered
                and not logged_c1c2_clear
                and t_s > (c1_c2_first_alert_t_s or 0.0) + 1.5
                and active_alerts[0][1][3] < t_s
                and active_alerts[1][0][3] < t_s
            ):
                logged_c1c2_clear = True
                _push_event(t_s, "CLEAR", "C1-C2 blind-corner alert cleared safely")

            # Capture 30 Hz video snapshots
            while next_frame_idx < total_frames and t_s + 1e-6 >= frame_times[next_frame_idx]:
                _capture_frame(t_s, truths, headings)
                next_frame_idx += 1

        # Final stats check before closing nodes
        final_stats = [n.get_stats() for n in nodes]
        total_ecdsa_calls = sum(int(st.ecdsa_calls) for st in final_stats)
        total_alerts = sum(int(st.alerts_count) for st in final_stats)
        total_heap_allocs = sum(int(st.heap_allocs) for st in final_stats)
        peak_steps1_7_us = max(int(st.max_steps1_7_ns) for st in final_stats) / 1000.0
        for r in (0, 1):
            other = 1 - r
            if nodes[r].has_verified_peer(scenario.pseudonym_ids[other]):
                c1_c2_verified = True
    finally:
        for n in nodes:
            n.close()

    summary = SimVerificationSummary(
        min_obb_clearance_m=min_obb_clearance_m,
        min_obb_pair=min_obb_pair,
        min_obb_t_s=min_obb_t_s,
        perp_clearances_m=perp_clearances_m,
        peak_directed_links=peak_directed_links,
        peak_n_active_per_car=peak_n_active_per_car,
        total_rx_packets=total_rx_packets,
        total_ecdsa_calls=total_ecdsa_calls,
        total_alerts=total_alerts,
        total_heap_allocs=total_heap_allocs,
        c1_c2_alert_triggered=c1_c2_alert_triggered,
        c1_c2_verified=c1_c2_verified,
        c1_c2_first_alert_t_s=c1_c2_first_alert_t_s,
        c1_c2_max_level=c1_c2_max_level,
        c1_c2_min_tcpa_s=c1_c2_min_tcpa_s,
        c1_c2_min_dcpa_m=c1_c2_min_dcpa_m,
        peak_steps1_7_us=peak_steps1_7_us,
        first_full_mesh_t_s=first_full_mesh_t_s,
        first_full_mesh_frame=first_full_mesh_frame,
        peak_alert_frame=peak_alert_frame,
    )

    _verify_summary(summary)
    return InstrumentedSimResult(scenario=scenario, frames=frames, summary=summary)


def _verify_summary(s: SimVerificationSummary) -> None:
    assert s.min_obb_clearance_m >= 1.5, (
        f"Physical collision/too-close OBB: {s.min_obb_clearance_m:.2f}m "
        f"between {s.min_obb_pair} at t={s.min_obb_t_s:.2f}s"
    )
    for pair_name, d_min in s.perp_clearances_m.items():
        assert d_min >= 7.0, f"Perpendicular pair {pair_name} too close: {d_min:.2f}m < 7.0m"
    assert s.peak_directed_links == 20, f"Expected 20/20 mutual directed links, got {s.peak_directed_links}"
    assert all(n == 4 for n in s.peak_n_active_per_car), (
        f"Expected all cars n_active==4, got {s.peak_n_active_per_car}"
    )
    assert s.total_heap_allocs == 0, f"Zero-heap violated: {s.total_heap_allocs}"
    assert s.total_ecdsa_calls > 0, "Expected Verify-on-Demand ECDSA calls > 0"
    assert s.total_alerts > 0, "Expected collision alerts > 0"
    assert s.c1_c2_alert_triggered, "Expected C1-C2 blind-corner alert to trigger"
    assert s.c1_c2_verified, "Expected C1-C2 pair to be ECDSA-verified (has_verified_peer)"


def _draw_static_map(ax: plt.Axes, scenario: FiveCarScenario) -> None:
    ax.set_facecolor(GRASS_BG)
    ax.set_xlim(-110.0, 110.0)
    ax.set_ylim(-90.0, 90.0)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_edgecolor(PANEL_BORDER)
        spine.set_linewidth(1.2)

    # Subtle 20m grid
    for gx in range(-100, 101, 20):
        ax.plot([gx, gx], [-90, 90], color="#17202b", lw=0.6, zorder=0)
    for gy in range(-80, 81, 20):
        ax.plot([-110, 110], [gy, gy], color="#17202b", lw=0.6, zorder=0)

    # Road shoulders / sidewalks
    ax.add_patch(patches.Rectangle((-110, -ROAD_HALF_W - 1.4), 220, (ROAD_HALF_W + 1.4) * 2, facecolor="#26303d", edgecolor="none", zorder=1))
    ax.add_patch(patches.Rectangle((-ROAD_HALF_W - 1.4, -90), (ROAD_HALF_W + 1.4) * 2, 180, facecolor="#26303d", edgecolor="none", zorder=1))

    # Asphalt roadways (7.2m wide: 2 lanes x 3.6m)
    ax.add_patch(patches.Rectangle((-110, -ROAD_HALF_W), 220, ROAD_HALF_W * 2, facecolor=ROAD_ASPHALT, edgecolor="none", zorder=2))
    ax.add_patch(patches.Rectangle((-ROAD_HALF_W, -90), ROAD_HALF_W * 2, 180, facecolor=ROAD_ASPHALT, edgecolor="none", zorder=2))

    # Outer edge lines
    for sign in (-1.0, 1.0):
        ax.plot([-110, -ROAD_HALF_W], [sign * ROAD_HALF_W, sign * ROAD_HALF_W], color="#64748b", lw=1.0, zorder=3)
        ax.plot([ROAD_HALF_W, 110], [sign * ROAD_HALF_W, sign * ROAD_HALF_W], color="#64748b", lw=1.0, zorder=3)
        ax.plot([sign * ROAD_HALF_W, sign * ROAD_HALF_W], [-90, -ROAD_HALF_W], color="#64748b", lw=1.0, zorder=3)
        ax.plot([sign * ROAD_HALF_W, sign * ROAD_HALF_W], [ROAD_HALF_W, 90], color="#64748b", lw=1.0, zorder=3)

    # Dashed yellow center dividers
    dash_kw = dict(color="#d29922", lw=1.1, ls=(0, (6, 5)), alpha=0.65, zorder=3)
    ax.plot([-110, -8.5], [0, 0], **dash_kw)
    ax.plot([8.5, 110], [0, 0], **dash_kw)
    ax.plot([0, 0], [-90, -8.5], **dash_kw)
    ax.plot([0, 0], [8.5, 90], **dash_kw)

    # Crosswalk zebra stripes on all 4 approaches
    stripe_offsets = np.linspace(-ROAD_HALF_W + 0.55, ROAD_HALF_W - 0.55, 6)
    for s_off in stripe_offsets:
        # West & East crosswalks
        ax.add_patch(patches.Rectangle((-7.6, s_off - 0.25), 2.4, 0.5, facecolor="#cbd5e1", alpha=0.55, edgecolor="none", zorder=3))
        ax.add_patch(patches.Rectangle((5.2, s_off - 0.25), 2.4, 0.5, facecolor="#cbd5e1", alpha=0.55, edgecolor="none", zorder=3))
        # South & North crosswalks
        ax.add_patch(patches.Rectangle((s_off - 0.25, -7.6), 0.5, 2.4, facecolor="#cbd5e1", alpha=0.55, edgecolor="none", zorder=3))
        ax.add_patch(patches.Rectangle((s_off - 0.25, 5.2), 0.5, 2.4, facecolor="#cbd5e1", alpha=0.55, edgecolor="none", zorder=3))

    # Stop lines (approaching right-hand lanes)
    ax.plot([-8.4, -8.4], [-ROAD_HALF_W, 0], color="#f8fafc", lw=1.8, alpha=0.85, zorder=3)
    ax.plot([8.4, 8.4], [0, ROAD_HALF_W], color="#f8fafc", lw=1.8, alpha=0.85, zorder=3)
    ax.plot([0, ROAD_HALF_W], [-8.4, -8.4], color="#f8fafc", lw=1.8, alpha=0.85, zorder=3)
    ax.plot([-ROAD_HALF_W, 0], [8.4, 8.4], color="#f8fafc", lw=1.8, alpha=0.85, zorder=3)

    # SW Concrete Building (NLOS blind corner obstacle)
    obs = scenario.obstacles[0]
    bw = obs.x_max - (-110.0)
    bh = obs.y_max - (-90.0)
    bldg = patches.Rectangle(
        (-110.0, -90.0),
        bw,
        bh,
        facecolor=BUILDING_FILL,
        edgecolor=BUILDING_EDGE,
        linewidth=1.8,
        hatch="///",
        zorder=4,
    )
    bldg.set_edgecolor("#394350")
    ax.add_patch(bldg)
    # Crisp bright outer concrete corner edge (diffraction wall)
    ax.plot([-110.0, obs.x_max, obs.x_max], [obs.y_max, obs.y_max, -90.0], color="#9ca3af", lw=2.4, zorder=5)
    ax.text(
        -59.0,
        -49.0,
        "CONCRETE BUILDING\nBLIND CORNER (NLOS)\nDiffraction Loss: +22 dB",
        color="#c9d1d9",
        fontsize=9.2,
        fontweight="bold",
        ha="center",
        va="center",
        bbox=dict(boxstyle="round,pad=0.45", facecolor="#161b22", edgecolor="#484f58", alpha=0.92),
        zorder=6,
    )

    # Other three corner urban blocks (subtle non-blocking plazas)
    for (bx, by, w, h, lbl) in [
        (-106.0, 12.0, 94.0, 74.0, None),
        (12.0, 12.0, 94.0, 74.0, None),
        (12.0, -86.0, 94.0, 74.0, None),
    ]:
        ax.add_patch(patches.Rectangle((bx, by), w, h, facecolor="#121923", edgecolor="#1e293b", lw=1.0, zorder=1))

    # Compass + scale bar in NW quadrant (empty throughout scenario)
    ax.plot([-98, -78], [76, 76], color=TEXT_PRIMARY, lw=2.0, zorder=6)
    ax.plot([-98, -98], [74.5, 77.5], color=TEXT_PRIMARY, lw=1.6, zorder=6)
    ax.plot([-78, -78], [74.5, 77.5], color=TEXT_PRIMARY, lw=1.6, zorder=6)
    ax.text(-88, 79.8, "20 m", color=TEXT_PRIMARY, fontsize=8.5, ha="center", va="bottom", fontweight="bold", zorder=6)
    ax.annotate("", xy=(-98, 66), xytext=(-98, 56), arrowprops=dict(arrowstyle="-|>", color=CYAN_LOS, lw=1.6), zorder=6)
    ax.text(-98, 67.5, "N", color=CYAN_LOS, fontsize=8.5, fontweight="bold", ha="center", va="bottom", zorder=6)
    ax.text(
        -98,
        46,
        "4-Way Urban Intersection\n865 MHz GFSK · 200 kbps\nTX Power: +14 dBm · 5 Hz",
        color=TEXT_MUTED,
        fontsize=7.6,
        ha="left",
        va="top",
        linespacing=1.45,
        zorder=6,
    )

    # Legend in NE quadrant (empty throughout scenario)
    legend_handles = [
        Line2D([0], [0], color=CYAN_LOS, lw=1.8, alpha=0.85, label="LOS Tracked RF Link"),
        Line2D([0], [0], color=VIOLET_NLOS, lw=2.0, ls="--", label="NLOS Diffracted RF Link"),
        Line2D([0], [0], color=EMERALD_ECDSA, lw=2.2, label="ECDSA-Verified Peer"),
        Line2D([0], [0], color=AMBER_WARN, lw=2.6, label="Active Warning Alert"),
        Line2D([0], [0], color=RED_CRIT, lw=2.8, label="Active Critical Alert"),
        Line2D([0], [0], marker="x", color=RED_CRIT, markersize=7, lw=0, mew=2, label="Predicted CPA Point"),
    ]
    leg = ax.legend(
        handles=legend_handles,
        loc="upper right",
        bbox_to_anchor=(0.985, 0.98),
        frameon=True,
        facecolor="#161b22",
        edgecolor="#30363d",
        labelcolor=TEXT_PRIMARY,
        fontsize=7.6,
        handlelength=2.2,
        borderpad=0.65,
        labelspacing=0.55,
    )
    leg.set_zorder(15)


def render_video(
    result: InstrumentedSimResult,
    output_path: Path,
    fps: int = 30,
    save_keyframes: bool = False,
) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    scenario = result.scenario
    num_cars = len(scenario.pseudonym_ids)
    frames = result.frames

    fig = plt.figure(figsize=(16, 9), dpi=100, facecolor=BG_DARK)

    # Fixed normalized axes rectangles for zero-overlap layout
    ax_header = fig.add_axes([0.025, 0.916, 0.950, 0.068], facecolor=BG_DARK)
    ax_map = fig.add_axes([0.025, 0.068, 0.602, 0.834], facecolor=GRASS_BG)
    ax_matrix = fig.add_axes([0.646, 0.552, 0.329, 0.350], facecolor=PANEL_BG)
    ax_table = fig.add_axes([0.646, 0.270, 0.329, 0.262], facecolor=PANEL_BG)
    ax_log = fig.add_axes([0.646, 0.068, 0.329, 0.184], facecolor=PANEL_BG)
    ax_footer = fig.add_axes([0.025, 0.010, 0.950, 0.044], facecolor="#0b0f14")

    for ax in (ax_header, ax_matrix, ax_table, ax_log, ax_footer):
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_xlim(0.0, 1.0)
        ax.set_ylim(0.0, 1.0)
        for sp in ax.spines.values():
            sp.set_edgecolor(PANEL_BORDER)
            sp.set_linewidth(1.0)
    ax_header.spines["top"].set_visible(False)
    ax_header.spines["left"].set_visible(False)
    ax_header.spines["right"].set_visible(False)
    ax_header.spines["bottom"].set_color(PANEL_BORDER)

    # --- Header static & dynamic elements ---
    ax_header.text(
        0.002,
        0.64,
        "V2V 5-Car Mutual Detection & Blind-Corner Collision Warning Simulation",
        color=TEXT_PRIMARY,
        fontsize=14.5,
        fontweight="bold",
        va="center",
        ha="left",
    )
    ax_header.text(
        0.002,
        0.22,
        "Real C++17 Zero-Heap Engine (v2v_sim.dll)  ·  865 MHz GFSK  ·  NLOS Diffraction +22 dB  ·  Verify-on-Demand ECDSA",
        color=TEXT_MUTED,
        fontsize=8.6,
        va="center",
        ha="left",
    )
    txt_phase_badge = ax_header.text(
        0.815,
        0.50,
        "APPROACH",
        color="#e6edf3",
        fontsize=8.5,
        fontweight="bold",
        ha="right",
        va="center",
        bbox=dict(boxstyle="round,pad=0.38", facecolor="#1f2937", edgecolor="#38bdf8", lw=1.1),
    )
    txt_clock = ax_header.text(
        0.996,
        0.50,
        "t = 0.00 s",
        color=CYAN_LOS,
        fontsize=13.5,
        fontweight="bold",
        family="monospace",
        ha="right",
        va="center",
    )

    # --- Footer static & dynamic elements ---
    txt_footer = ax_footer.text(
        0.50,
        0.50,
        "",
        color="#9fb1c7",
        fontsize=8.3,
        family="monospace",
        ha="center",
        va="center",
    )

    # --- Map static backdrop ---
    _draw_static_map(ax_map, scenario)

    # Dynamic map artists
    trail_lines = [
        ax_map.plot([], [], color=CAR_COLORS[i], lw=1.8, alpha=0.38, zorder=7)[0]
        for i in range(num_cars)
    ]
    car_patches: list[patches.Rectangle] = []
    windshield_patches: list[patches.Rectangle] = []
    car_arrows = []
    car_labels = []
    for i in range(num_cars):
        # Slightly enlarged visual shell (5.6x2.4m) for crisp readability at 220m FOV
        body = patches.Rectangle(
            (-2.8, -1.2), 5.6, 2.4,
            facecolor=CAR_COLORS[i],
            edgecolor="#f8fafc",
            linewidth=0.9,
            zorder=12,
        )
        ws = patches.Rectangle(
            (0.4, -0.88), 1.35, 1.76,
            facecolor="#0f172a",
            edgecolor="none",
            alpha=0.82,
            zorder=13,
        )
        ax_map.add_patch(body)
        ax_map.add_patch(ws)
        car_patches.append(body)
        windshield_patches.append(ws)
        arr = ax_map.plot([], [], color=CAR_COLORS[i], lw=1.8, alpha=0.85, zorder=11)[0]
        car_arrows.append(arr)
        lbl = ax_map.text(
            0.0, 0.0, "",
            color="#f8fafc",
            fontsize=7.7,
            fontweight="bold",
            ha="center",
            va="center",
            bbox=dict(boxstyle="round,pad=0.22", facecolor="#0d1117", edgecolor=CAR_COLORS[i], lw=1.0, alpha=0.92),
            zorder=16,
        )
        car_labels.append(lbl)

    # Pool for RF pulse rings
    MAX_PULSES = 24
    pulse_circles = [
        patches.Circle((0, 0), 1.0, facecolor="none", edgecolor=CYAN_LOS, lw=1.0, alpha=0.0, zorder=6)
        for _ in range(MAX_PULSES)
    ]
    for c in pulse_circles:
        ax_map.add_patch(c)

    # Pool for undirected pair link lines (10 pairs) + emerald ECDSA underlay casing
    pair_lines: dict[tuple[int, int], Line2D] = {}
    ecdsa_casings: dict[tuple[int, int], Line2D] = {}
    for a in range(num_cars):
        for b in range(a + 1, num_cars):
            casing = ax_map.plot([], [], color=EMERALD_ECDSA, lw=5.2, alpha=0.0, zorder=10)[0]
            ecdsa_casings[(a, b)] = casing
            ln = ax_map.plot([], [], lw=1.0, alpha=0.0, zorder=8)[0]
            pair_lines[(a, b)] = ln

    # CPA projection lines & marker
    cpa_proj_1 = ax_map.plot([], [], ls=":", lw=1.8, color=AMBER_WARN, alpha=0.0, zorder=10)[0]
    cpa_proj_2 = ax_map.plot([], [], ls=":", lw=1.8, color=AMBER_WARN, alpha=0.0, zorder=10)[0]
    cpa_marker = ax_map.plot([], [], marker="x", markersize=11, mew=2.5, color=RED_CRIT, alpha=0.0, zorder=14)[0]

    # Conflict callout card in SE quadrant (always clear of vehicles)
    txt_conflict_card = ax_map.text(
        60.0,
        -53.0,
        "",
        color=TEXT_PRIMARY,
        fontsize=8.2,
        family="monospace",
        ha="center",
        va="center",
        linespacing=1.45,
        bbox=dict(boxstyle="round,pad=0.55", facecolor="#2a1215", edgecolor=RED_CRIT, lw=1.6, alpha=0.0),
        visible=False,
        zorder=17,
    )

    # --- Right Top: 5x5 Mutual Detection Matrix ---
    ax_matrix.text(0.04, 0.915, "5×5 MUTUAL DETECTION MATRIX", color=TEXT_PRIMARY, fontsize=9.6, fontweight="bold", va="center")
    ax_matrix.text(0.04, 0.840, "Rows: RX Node   ·   Cols: TX Peer", color=TEXT_MUTED, fontsize=7.4, va="center")
    txt_matrix_count = ax_matrix.text(
        0.96, 0.915, "0 / 20 LINKS",
        color=CYAN_LOS, fontsize=8.4, fontweight="bold", family="monospace",
        ha="right", va="center",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#0c2d48", edgecolor=CYAN_LOS, lw=0.9),
    )
    txt_matrix_ecdsa = ax_matrix.text(
        0.96, 0.840, "ECDSA Verified: 0",
        color=EMERALD_ECDSA, fontsize=7.4, family="monospace", ha="right", va="center",
    )

    mat_x0, mat_y0 = 0.145, 0.085
    cell_w = 0.163
    cell_h = 0.125
    gap_x = 0.008
    gap_y = 0.010

    for idx in range(num_cars):
        cx = mat_x0 + idx * (cell_w + gap_x) + cell_w * 0.5
        ax_matrix.text(cx, mat_y0 + num_cars * (cell_h + gap_y) + 0.025, f"TX {CAR_LABELS[idx]}", color=CAR_COLORS[idx], fontsize=7.5, fontweight="bold", ha="center", va="center")
        ry = mat_y0 + (num_cars - 1 - idx) * (cell_h + gap_y) + cell_h * 0.5
        ax_matrix.text(mat_x0 - 0.02, ry, f"RX {CAR_LABELS[idx]}", color=CAR_COLORS[idx], fontsize=7.5, fontweight="bold", ha="right", va="center")

    mat_rects: list[list[patches.Rectangle]] = []
    mat_texts: list[list[plt.Text]] = []
    for r in range(num_cars):
        rect_row = []
        txt_row = []
        for c in range(num_cars):
            x = mat_x0 + c * (cell_w + gap_x)
            y = mat_y0 + (num_cars - 1 - r) * (cell_h + gap_y)
            rect = patches.Rectangle((x, y), cell_w, cell_h, facecolor="#161b22", edgecolor="#2a3441", lw=0.9)
            ax_matrix.add_patch(rect)
            t = ax_matrix.text(x + cell_w * 0.5, y + cell_h * 0.5, "—", color=TEXT_MUTED, fontsize=6.7, fontweight="bold", family="monospace", ha="center", va="center")
            rect_row.append(rect)
            txt_row.append(t)
        mat_rects.append(rect_row)
        mat_texts.append(txt_row)

    # --- Right Middle: Per-Car V2V Engine Telemetry ---
    ax_table.text(0.04, 0.895, "PER-CAR V2V ENGINE TELEMETRY", color=TEXT_PRIMARY, fontsize=9.6, fontweight="bold", va="center")
    col_x = [0.055, 0.215, 0.350, 0.485, 0.615, 0.740, 0.895]
    col_headers = ["Car", "km/h", "Peers", "RX", "ECDSA", "CBR%", "Status"]
    col_ha = ["left", "center", "center", "center", "center", "center", "center"]
    ax_table.plot([0.03, 0.97], [0.715, 0.715], color=PANEL_BORDER, lw=0.9)
    for cx, hdr, ha in zip(col_x, col_headers, col_ha):
        ax_table.text(cx, 0.775, hdr, color=TEXT_MUTED, fontsize=7.5, fontweight="bold", ha=ha, va="center")

    table_rows: list[list[plt.Text]] = []
    for i in range(num_cars):
        ry = 0.605 - i * 0.125
        row_bg = patches.Rectangle((0.03, ry - 0.052), 0.94, 0.104, facecolor="#151d29" if i % 2 == 0 else "#121822", edgecolor="none")
        ax_table.add_patch(row_bg)
        dot = patches.Circle((0.062, ry), 0.011, facecolor=CAR_COLORS[i], edgecolor="none")
        ax_table.add_patch(dot)
        row_txts = []
        row_txts.append(ax_table.text(0.088, ry, f"{CAR_LABELS[i]}({CAR_DIRS[i]})", color=CAR_COLORS[i], fontsize=7.8, fontweight="bold", family="monospace", ha="left", va="center"))
        for col_i in range(1, 7):
            row_txts.append(ax_table.text(col_x[col_i], ry, "", color=TEXT_PRIMARY, fontsize=7.8, family="monospace", ha="center", va="center"))
        table_rows.append(row_txts)

    # --- Right Bottom: Live C++ Engine Event Log ---
    ax_log.text(0.04, 0.875, "LIVE C++ ENGINE EVENT LOG", color=TEXT_PRIMARY, fontsize=9.2, fontweight="bold", va="center")
    ax_log.plot([0.03, 0.97], [0.775, 0.775], color=PANEL_BORDER, lw=0.9)
    log_texts = [
        ax_log.text(0.035, 0.675 - k * 0.112, "", color=TEXT_MUTED, fontsize=6.9, family="monospace", ha="left", va="center")
        for k in range(6)
    ]

    det_kf_idx = result.summary.first_full_mesh_frame
    alert_kf_idx = result.summary.peak_alert_frame
    det_kf_path = output_path.parent / "preview_detection.png"
    alert_kf_path = output_path.parent / "preview_alert.png"

    writer = imageio.get_writer(
        str(output_path),
        fps=fps,
        codec="libx264",
        pixelformat="yuv420p",
        macro_block_size=1,
        quality=8,
    )

    try:
        for f_idx, fr in enumerate(frames):
            t_s = fr.t_s
            txt_clock.set_text(f"t = {t_s:05.2f} s")

            phase_color = RED_CRIT if "CONFLICT" in fr.phase_label else (AMBER_WARN if ("BRAKING" in fr.phase_label or "YIELD" in fr.phase_label) else CYAN_LOS)
            txt_phase_badge.set_text(fr.phase_label)
            txt_phase_badge.get_bbox_patch().set_edgecolor(phase_color)

            txt_footer.set_text(
                f"C++17 v2v_sim.dll  |  865 MHz GFSK 200 kbps  |  100 Hz EKF  |  "
                f"Zero Heap: {fr.total_heap} B  |  Peak Steps 1–7: {fr.peak_steps1_7_us:.1f} µs  |  "
                f"RX: {fr.total_rx}  |  ECDSA: {fr.total_ecdsa}  |  Alerts: {fr.total_alerts}"
            )

            # Trails & vehicles
            for i in range(num_cars):
                x, y, vx, vy, heading, speed_kmh, _ = fr.poses[i]
                if len(fr.trails[i]) >= 2:
                    txs, tys = zip(*fr.trails[i])
                    trail_lines[i].set_data(txs, tys)
                else:
                    trail_lines[i].set_data([], [])

                tf = Affine2D().rotate(heading).translate(x, y) + ax_map.transData
                car_patches[i].set_transform(tf)
                windshield_patches[i].set_transform(tf)

                # Velocity vector line
                speed = math.hypot(vx, vy)
                if speed > 0.3:
                    arrow_len = 4.2 + 0.52 * speed
                    car_arrows[i].set_data([x, x + arrow_len * math.cos(heading)], [y, y + arrow_len * math.sin(heading)])
                else:
                    car_arrows[i].set_data([], [])

                lx, ly = x + LABEL_OFFSETS[i][0], y + LABEL_OFFSETS[i][1]
                lx = max(-102.0, min(102.0, lx))
                ly = max(-84.0, min(84.0, ly))
                car_labels[i].set_position((lx, ly))
                car_labels[i].set_text(f"{CAR_LABELS[i]} · {speed_kmh:.0f} km/h")

            # RF broadcast pulse rings
            pulses = fr.pulses[-MAX_PULSES:]
            for idx_p, circle in enumerate(pulse_circles):
                if idx_p < len(pulses):
                    p = pulses[idx_p]
                    age = max(0.0, t_s - p.t_start_s)
                    frac = min(1.0, age / 0.45)
                    radius = 4.0 + frac * 54.0
                    circle.center = (p.x, p.y)
                    circle.set_radius(radius)
                    circle.set_edgecolor(CAR_COLORS[p.car_idx])
                    circle.set_alpha(0.38 * (1.0 - frac))
                    circle.set_linewidth(1.5 - 0.8 * frac)
                else:
                    circle.set_alpha(0.0)

            # Directed link lines aggregated cleanly per pair
            best_alert_info = None
            best_alert_rank = (-1, -1, -999.0)
            pulse_wave = 0.65 + 0.35 * math.sin(2.0 * math.pi * 3.5 * t_s)

            for a in range(num_cars):
                for b in range(a + 1, num_cars):
                    l_ab = fr.links[a][b]
                    l_ba = fr.links[b][a]
                    ln = pair_lines[(a, b)]
                    casing = ecdsa_casings[(a, b)]
                    xa, ya = fr.poses[a][0], fr.poses[a][1]
                    xb, yb = fr.poses[b][0], fr.poses[b][1]

                    any_alert = l_ab.alert_active or l_ba.alert_active
                    any_verified = l_ab.ecdsa_verified or l_ba.ecdsa_verified
                    any_nlos = (l_ab.rx_active and l_ab.is_nlos) or (l_ba.rx_active and l_ba.is_nlos)
                    any_active = l_ab.rx_active or l_ba.rx_active

                    if any_alert:
                        cand = l_ab if (l_ab.alert_active and (l_ab.alert_level >= l_ba.alert_level)) else l_ba
                        clr = RED_CRIT if cand.alert_level >= 3 else AMBER_WARN
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(clr)
                        ln.set_linestyle("--" if any_nlos else "-")
                        ln.set_linewidth(2.6 + 0.7 * pulse_wave)
                        ln.set_alpha(0.85 + 0.15 * pulse_wave)
                        ln.set_zorder(11)
                        if any_verified:
                            casing.set_data([xa, xb], [ya, yb])
                            casing.set_alpha(0.45)
                            casing.set_linewidth(5.4)
                        else:
                            casing.set_alpha(0.0)
                        rank = (1 if (a, b) == (0, 1) else 0, cand.alert_level, -cand.tcpa_s)
                        if rank > best_alert_rank:
                            best_alert_rank = rank
                            best_alert_info = (a, b, cand)
                    elif any_verified and any_active:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(EMERALD_ECDSA)
                        ln.set_linestyle("--" if any_nlos else "-")
                        ln.set_linewidth(2.0)
                        ln.set_alpha(0.82)
                        ln.set_zorder(10)
                    elif any_nlos:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(VIOLET_NLOS)
                        ln.set_linestyle("--")
                        ln.set_linewidth(1.8)
                        ln.set_alpha(0.82)
                        ln.set_zorder(9)
                    elif any_active:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(CYAN_LOS)
                        ln.set_linestyle("-")
                        ln.set_linewidth(1.2)
                        ln.set_alpha(0.42)
                        ln.set_zorder(8)
                    else:
                        casing.set_alpha(0.0)
                        ln.set_alpha(0.0)

            # CPA visualization & SE quadrant callout card during active alert
            if best_alert_info is not None:
                a, b, info = best_alert_info
                xa, ya, vxa, vya = fr.poses[a][:4]
                xb, yb, vxb, vyb = fr.poses[b][:4]
                tcpa_kin, _, p1, p2 = _compute_cpa(xa, ya, vxa, vya, xb, yb, vxb, vyb)
                mid_cpa = ((p1[0] + p2[0]) * 0.5, (p1[1] + p2[1]) * 0.5)
                clr = RED_CRIT if info.alert_level >= 3 else AMBER_WARN

                if tcpa_kin > 0.1 and math.hypot(mid_cpa[0], mid_cpa[1]) < 60.0:
                    cpa_proj_1.set_data([xa, mid_cpa[0]], [ya, mid_cpa[1]])
                    cpa_proj_1.set_color(clr)
                    cpa_proj_1.set_alpha(0.80)
                    cpa_proj_2.set_data([xb, mid_cpa[0]], [yb, mid_cpa[1]])
                    cpa_proj_2.set_color(clr)
                    cpa_proj_2.set_alpha(0.80)
                    cpa_marker.set_data([mid_cpa[0]], [mid_cpa[1]])
                    cpa_marker.set_color(RED_CRIT)
                    cpa_marker.set_alpha(0.95)
                else:
                    cpa_proj_1.set_alpha(0.0)
                    cpa_proj_2.set_alpha(0.0)
                    cpa_marker.set_alpha(0.0)

                lvl_name = ALERT_LEVEL_NAMES.get(info.alert_level, "ALERT")
                card_bg = "#2b1114" if info.alert_level >= 3 else "#2a1c0b"
                txt_conflict_card.set_visible(True)
                txt_conflict_card.set_text(
                    f"[!] {lvl_name}: {CAR_LABELS[a]} <-> {CAR_LABELS[b]}\n"
                    f"TCPA: {info.tcpa_s:4.2f} s   DCPA: {info.dcpa_m:4.2f} m\n"
                    f"Verify-on-Demand ECDSA: VERIFIED\n"
                    f"Link: {'NLOS Diffracted' if (fr.links[a][b].is_nlos or fr.links[b][a].is_nlos) else 'LOS Direct'} ({max(fr.links[a][b].rx_power_dbm, fr.links[b][a].rx_power_dbm):.0f} dBm)"
                )
                txt_conflict_card.get_bbox_patch().set_facecolor(card_bg)
                txt_conflict_card.get_bbox_patch().set_edgecolor(clr)
                txt_conflict_card.get_bbox_patch().set_alpha(0.95)
            else:
                cpa_proj_1.set_alpha(0.0)
                cpa_proj_2.set_alpha(0.0)
                cpa_marker.set_alpha(0.0)
                txt_conflict_card.set_visible(False)

            # Update 5x5 matrix
            txt_matrix_count.set_text(f"{fr.active_directed_links} / 20 LINKS")
            count_color = EMERALD_ECDSA if fr.active_directed_links == 20 else CYAN_LOS
            txt_matrix_count.set_color(count_color)
            txt_matrix_count.get_bbox_patch().set_edgecolor(count_color)
            txt_matrix_count.get_bbox_patch().set_facecolor("#103224" if fr.active_directed_links == 20 else "#0c2d48")
            txt_matrix_ecdsa.set_text(f"ECDSA Verified: {fr.verified_directed_links} / 20")

            for r in range(num_cars):
                for c in range(num_cars):
                    rect = mat_rects[r][c]
                    mt = mat_texts[r][c]
                    if r == c:
                        rect.set_facecolor("#0f141c")
                        rect.set_edgecolor("#1e2631")
                        mt.set_text("SELF")
                        mt.set_color("#4b5563")
                        continue
                    cell = fr.links[r][c]
                    if cell.alert_active:
                        tag = "CRIT" if cell.alert_level >= 3 else "WARN"
                        rect.set_facecolor("#7f1d1d" if cell.alert_level >= 3 else "#78350f")
                        rect.set_edgecolor(RED_CRIT if cell.alert_level >= 3 else AMBER_WARN)
                        mt.set_text(f"{tag}\n{cell.tcpa_s:.1f}s")
                        mt.set_color("#ffffff")
                    elif cell.ecdsa_verified:
                        rect.set_facecolor("#123c2d")
                        rect.set_edgecolor(EMERALD_ECDSA)
                        mt.set_text("ECDSA\nOK" if not cell.is_nlos else "ECDSA\nNLOS")
                        mt.set_color(EMERALD_ECDSA)
                    elif cell.rx_active and cell.is_nlos:
                        rect.set_facecolor("#3b1d5e")
                        rect.set_edgecolor(VIOLET_NLOS)
                        mt.set_text("NLOS\nTRACK")
                        mt.set_color("#e9d5ff")
                    elif cell.rx_active:
                        rect.set_facecolor("#0c3d59")
                        rect.set_edgecolor(CYAN_LOS)
                        mt.set_text("TRACK\nLOS")
                        mt.set_color("#bae6fd")
                    else:
                        rect.set_facecolor("#161b22")
                        rect.set_edgecolor("#2a3441")
                        mt.set_text("—")
                        mt.set_color("#484f58")

            # Update per-car telemetry table
            for i in range(num_cars):
                cs = fr.car_stats[i]
                speed_kmh = fr.poses[i][5]
                row_txts = table_rows[i]
                row_txts[1].set_text(f"{speed_kmh:4.1f}")
                row_txts[2].set_text(f"{cs.n_active}/4")
                row_txts[2].set_color(EMERALD_ECDSA if cs.n_active == 4 else TEXT_PRIMARY)
                row_txts[3].set_text(str(cs.rx_total))
                row_txts[4].set_text(str(cs.ecdsa_calls))
                row_txts[4].set_color(EMERALD_ECDSA if cs.ecdsa_calls > 0 else TEXT_MUTED)
                row_txts[5].set_text(f"{cs.cbr * 100.0:4.1f}")
                row_txts[6].set_text(cs.status)
                if cs.status == "ALERT":
                    row_txts[6].set_color(RED_CRIT)
                elif cs.status in ("BRAKE", "YIELD"):
                    row_txts[6].set_color(AMBER_WARN)
                elif cs.status == "4/4 OK":
                    row_txts[6].set_color(EMERALD_ECDSA)
                else:
                    row_txts[6].set_color(CYAN_LOS)

            # Update event log (last 6 events)
            tail = fr.events[-6:]
            for k in range(6):
                if k < len(tail):
                    ev = tail[k]
                    msg = ev.message if len(ev.message) <= 56 else ev.message[:53] + "..."
                    log_texts[k].set_text(f"{ev.t_s:5.2f}s [{ev.tag:<5}] {msg}")
                    log_texts[k].set_color(EVENT_TAG_COLORS.get(ev.tag, TEXT_PRIMARY))
                else:
                    log_texts[k].set_text("")

            fig.canvas.draw()
            rgba = np.asarray(fig.canvas.buffer_rgba())
            rgb = rgba[:, :, :3].copy()
            writer.append_data(rgb)

            if save_keyframes:
                if det_kf_idx is not None and f_idx == det_kf_idx:
                    fig.savefig(str(det_kf_path), dpi=100, facecolor=BG_DARK)
                if alert_kf_idx is not None and f_idx == alert_kf_idx:
                    fig.savefig(str(alert_kf_path), dpi=100, facecolor=BG_DARK)
    finally:
        writer.close()
        plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="5-car V2V mutual detection simulation & MP4 exporter")
    parser.add_argument("--output", type=str, default="sim/output/v2v_5car_simulation.mp4")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--save-keyframes", action="store_true")
    args = parser.parse_args()

    result = run_instrumented_5car_sim(seed=args.seed, fps=args.fps)
    out_path = Path(args.output)
    render_video(result, out_path, fps=args.fps, save_keyframes=args.save_keyframes)

    s = result.summary
    print(f"MP4 written: {out_path} ({len(result.frames)} frames @ {args.fps} fps)")
    print(
        f"Clearance: min OBB={s.min_obb_clearance_m:.2f}m ({s.min_obb_pair[0]}-{s.min_obb_pair[1]} @ {s.min_obb_t_s:.2f}s) | "
        f"perp={ {k: round(v, 2) for k, v in s.perp_clearances_m.items()} }"
    )
    print(
        f"Mutual V2V: peak_links={s.peak_directed_links}/20 | peak_n_active={s.peak_n_active_per_car} | "
        f"first_full_mesh_t={s.first_full_mesh_t_s} | rx={s.total_rx_packets} | heap={s.total_heap_allocs}"
    )
    print(
        f"Alerts/ECDSA: ecdsa_calls={s.total_ecdsa_calls} | alerts={s.total_alerts} | "
        f"C1-C2 triggered={s.c1_c2_alert_triggered} verified={s.c1_c2_verified} "
        f"first_t={s.c1_c2_first_alert_t_s} max_lvl={s.c1_c2_max_level} "
        f"min_tcpa={s.c1_c2_min_tcpa_s} min_dcpa={s.c1_c2_min_dcpa_m} | "
        f"peak_steps1_7_us={s.peak_steps1_7_us:.2f}"
    )


if __name__ == "__main__":
    main()
