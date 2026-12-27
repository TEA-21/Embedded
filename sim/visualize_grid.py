"""2x2 Urban Grid (4 Intersections, 6 Cars) V2V Mutual Detection Simulation & Video.

Driven directly by the real C++17 zero-heap engine (build/v2v_sim.dll via sim/bridge.py),
featuring 4 intersections (I1-I4), 9 bounded concrete city blocks (B1-B9) with realistic
multi-block NLOS RF diffraction/shadowing (+22 dB per intersected block via slab-method
segment-AABB intersection), SIR capture collisions, and Verify-on-Demand ECDSA + TCPA/DCPA
collision alerting producing two simultaneous blind-corner alerts (I1: C1-C2, I4: C3-C4).

Usage:
    python -m sim.visualize_grid --seed 42 --output sim/output/v2v_4intersection_grid.mp4 --save-keyframes
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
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
    RX_SENSITIVITY_DBM,
    PendingTransmission,
    resolve_rx_collisions,
)
from sim.sensor_noise import BaroNoiseModel, GnssNoiseModel, ImuNoiseModel
from sim.world import KinematicState, enu_to_llh_e7

# Map coordinate bounds (equal aspect)
MAP_X_MIN, MAP_X_MAX = -112.0, 112.0
MAP_Y_MIN, MAP_Y_MAX = -90.0, 90.0

# 2x2 Urban Grid road geometry (2 lanes x 3.6 m = 7.2 m total width)
LANE_WIDTH_M = 3.6
ROAD_HALF_W = LANE_WIDTH_M
AVE_W_X = -46.0
AVE_E_X = 46.0
ST_S_Y = -32.0
ST_N_Y = 32.0

INTERSECTIONS: list[tuple[str, float, float]] = [
    ("I1", AVE_W_X, ST_S_Y),
    ("I2", AVE_E_X, ST_S_Y),
    ("I3", AVE_W_X, ST_N_Y),
    ("I4", AVE_E_X, ST_N_Y),
]
INTERSECTION_COORDS: list[tuple[float, float]] = [(ix, iy) for _, ix, iy in INTERSECTIONS]

# Visual palette (dark telemetry theme, colorblind-friendly car colors)
BG_DARK = "#0d1117"
PANEL_BG = "#111722"
PANEL_BORDER = "#243041"
TEXT_PRIMARY = "#e6edf3"
TEXT_MUTED = "#8b949e"
ROAD_ASPHALT = "#1c2430"
GRASS_BG = "#0f151e"
BUILDING_FILL = "#1a212b"
BUILDING_EDGE = "#465160"
CYAN_LOS = "#38bdf8"
VIOLET_NLOS = "#c084fc"
MAGENTA_2BLK = "#e879f9"
EMERALD_ECDSA = "#4ade80"
AMBER_WARN = "#f59e0b"
RED_CRIT = "#ef4444"
SHDW_BG = "#3a1e2a"
SHDW_EDGE = "#8c5268"

CAR_COLORS = [
    "#38bdf8",  # C1: sky cyan (EB Street S)
    "#fb7185",  # C2: coral rose (NB Ave W, yields at I1)
    "#facc15",  # C3: solar yellow (WB Street N)
    "#4ade80",  # C4: emerald green (SB Ave E, yields at I4)
    "#a78bfa",  # C5: soft violet (EB Street N)
    "#fb923c",  # C6: warm amber-orange (NB Ave E)
]

CAR_LABELS = ["C1", "C2", "C3", "C4", "C5", "C6"]
CAR_DIRS = ["E", "N", "W", "S", "E", "N"]
CAR_LENGTH_M = 4.5
CAR_WIDTH_M = 1.8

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

# Tight label offsets keeping labels clear of opposite lanes, peers & intersection badges
LABEL_OFFSETS: list[tuple[float, float]] = [
    (-2.0, 9.6),   # C1 (EB Street S, y=-33.8) -> north of ST S curb/crosswalk
    (11.8, 0.0),   # C2 (NB Ave W, x=-44.2) -> east of AVE W crosswalk
    (5.0, 9.8),    # C3 (WB Street N, y=+33.8) -> north-east of ST N (clears C4 & I4)
    (-15.0, 0.0),  # C4 (SB Ave E, x=+44.2) -> west of AVE E (clears C3 at I4)
    (0.0, -9.6),   # C5 (EB Street N, y=+30.2) -> south of ST N curb/crosswalk
    (11.8, 0.0),   # C6 (NB Ave E, x=+47.8) -> east of AVE E crosswalk
]

# 9 perpendicular pairs (3 E/W x 3 N/S)
PERP_PAIRS: list[tuple[int, int]] = [
    (0, 1), (0, 3), (0, 5),
    (1, 2), (1, 4),
    (2, 3), (2, 5),
    (3, 4), (4, 5),
]

CONFLICT_I1 = (0, 1)  # C1-C2 at I1 SW corner
CONFLICT_I4 = (2, 3)  # C3-C4 at I4 NE corner


@dataclass(frozen=True)
class RectObstacle:
    """Bounded axis-aligned concrete city block with NLOS diffraction loss."""

    block_id: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    diffraction_loss_db: float = 22.0


def segment_intersects_aabb(
    x1: float, y1: float, x2: float, y2: float, obs: RectObstacle
) -> bool:
    """Exact segment-AABB intersection test using the slab method."""
    dx = x2 - x1
    dy = y2 - y1
    t_min = 0.0
    t_max = 1.0

    for p0, dp, b_min, b_max in (
        (x1, dx, obs.x_min, obs.x_max),
        (y1, dy, obs.y_min, obs.y_max),
    ):
        if abs(dp) < 1e-12:
            if p0 < b_min or p0 > b_max:
                return False
        else:
            inv_d = 1.0 / dp
            t1 = (b_min - p0) * inv_d
            t2 = (b_max - p0) * inv_d
            if t1 > t2:
                t1, t2 = t2, t1
            t_min = max(t_min, t1)
            t_max = min(t_max, t2)
            if t_min > t_max:
                return False
    return True


def count_blocks_crossed(
    tx_pos: tuple[float, float, float],
    rx_pos: tuple[float, float, float],
    obstacles: list[RectObstacle],
) -> int:
    """Count distinct bounded city blocks intersected by the TX->RX segment."""
    count = 0
    for obs in obstacles:
        if segment_intersects_aabb(tx_pos[0], tx_pos[1], rx_pos[0], rx_pos[1], obs):
            count += 1
    return count


def compute_grid_rx_power_dbm(
    tx_pos: tuple[float, float, float],
    rx_pos: tuple[float, float, float],
    tx_power_dbm: float,
    obstacles: list[RectObstacle],
) -> float:
    """Compute received power using the sim/rf_channel.py FSPL formula plus per-block loss."""
    dx = rx_pos[0] - tx_pos[0]
    dy = rx_pos[1] - tx_pos[1]
    dz = rx_pos[2] - tx_pos[2]
    d = max(1.0, math.sqrt(dx * dx + dy * dy + dz * dz))
    fspl = 31.2 + 20.0 * math.log10(d)
    diff_loss = 0.0
    for obs in obstacles:
        if segment_intersects_aabb(tx_pos[0], tx_pos[1], rx_pos[0], rx_pos[1], obs):
            diff_loss += obs.diffraction_loss_db
    return tx_power_dbm - fspl - diff_loss


@dataclass
class GridScenario:
    duration_s: float
    dt_s: float
    t0_ms: int
    pseudonym_ids: list[int]
    labels: list[str]
    obstacles: list[RectObstacle]
    nominal_headings: list[float]

    def state_at(self, car_idx: int, t_s: float) -> KinematicState:
        """Analytical C1-velocity piecewise trajectories for 6 cars across 4 intersections."""
        if car_idx == 0:
            # C1 (101, EB Street S, y=-33.8): crosses I1 (-44.2, -33.8) at t=4.60s
            return KinematicState(
                x=-99.4 + 12.0 * t_s,
                y=-33.8,
                z=0.0,
                vx=12.0,
                vy=0.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        if car_idx == 1:
            # C2 (102, NB Ave W, x=-44.2): blind-corner conflict at I1 until t=2.6s,
            # brakes -4.5 m/s^2 to yield hold at y=-41.8, resumes at t=6.2s (+3.0 m/s^2)
            t_brake_end = 2.6 + 8.0 / 3.0
            if t_s <= 2.6:
                y = -89.0 + 12.0 * t_s
                vy = 12.0
                a = 0.0
            elif t_s <= t_brake_end:
                dt = t_s - 2.6
                y = -57.8 + 12.0 * dt - 2.25 * dt * dt
                vy = max(0.0, 12.0 - 4.5 * dt)
                a = -4.5
            elif t_s <= 6.2:
                y = -41.8
                vy = 0.0
                a = 0.0
            elif t_s <= 10.2:
                dt = t_s - 6.2
                y = -41.8 + 1.5 * dt * dt
                vy = 3.0 * dt
                a = 3.0
            else:
                dt = t_s - 10.2
                y = -17.8 + 12.0 * dt
                vy = 12.0
                a = 0.0
            return KinematicState(
                x=-44.2,
                y=y,
                z=0.0,
                vx=0.0,
                vy=vy,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=a,
            )
        if car_idx == 2:
            # C3 (103, WB Street N, y=+33.8): crosses I4 (+44.2, +33.8) at t=5.40s
            return KinematicState(
                x=106.3 - 11.5 * t_s,
                y=33.8,
                z=0.0,
                vx=-11.5,
                vy=0.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        if car_idx == 3:
            # C4 (104, SB Ave E, x=+44.2): blind-corner conflict at I4 until t=3.4s,
            # brakes -4.5 m/s^2 to yield hold at y=+41.8, resumes at t=7.2s (+3.0 m/s^2)
            t_brake_end = 3.4 + 8.0 / 3.0
            if t_s <= 3.4:
                y = 98.6 - 12.0 * t_s
                vy = -12.0
                a = 0.0
            elif t_s <= t_brake_end:
                dt = t_s - 3.4
                y = 57.8 - 12.0 * dt + 2.25 * dt * dt
                vy = min(0.0, -12.0 + 4.5 * dt)
                a = -4.5
            elif t_s <= 7.2:
                y = 41.8
                vy = 0.0
                a = 0.0
            elif t_s <= 11.2:
                dt = t_s - 7.2
                y = 41.8 - 1.5 * dt * dt
                vy = -3.0 * dt
                a = 3.0
            else:
                dt = t_s - 11.2
                y = 17.8 - 12.0 * dt
                vy = -12.0
                a = 0.0
            return KinematicState(
                x=44.2,
                y=y,
                z=0.0,
                vx=0.0,
                vy=vy,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=a,
            )
        if car_idx == 4:
            # C5 (105, EB Street N, y=+30.2)
            return KinematicState(
                x=-104.0 + 11.0 * t_s,
                y=30.2,
                z=0.0,
                vx=11.0,
                vy=0.0,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        if car_idx == 5:
            # C6 (106, NB Ave E, x=+47.8)
            return KinematicState(
                x=47.8,
                y=-102.0 + 11.2 * t_s,
                z=0.0,
                vx=0.0,
                vy=11.2,
                vz=0.0,
                yaw_rate=0.0,
                accel_long=0.0,
            )
        raise ValueError(f"Invalid car_idx: {car_idx}")


def build_grid_scenario() -> GridScenario:
    # Row-major 3x3 bounded city blocks recessed 6.2 m from road centerlines (2.6 m from curbs)
    x_cuts = [(-112.0, -52.2), (-39.8, 39.8), (52.2, 112.0)]
    y_cuts = [(38.2, 90.0), (-25.8, 25.8), (-90.0, -38.2)]  # Top, Mid, Bot
    obstacles: list[RectObstacle] = []
    idx = 1
    for y_min, y_max in y_cuts:
        for x_min, x_max in x_cuts:
            obstacles.append(
                RectObstacle(
                    block_id=f"B{idx}",
                    x_min=x_min,
                    x_max=x_max,
                    y_min=y_min,
                    y_max=y_max,
                    diffraction_loss_db=22.0,
                )
            )
            idx += 1

    return GridScenario(
        duration_s=18.0,
        dt_s=0.01,
        t0_ms=10000,
        pseudonym_ids=[101, 102, 103, 104, 105, 106],
        labels=list(CAR_LABELS),
        obstacles=obstacles,
        nominal_headings=[0.0, math.pi * 0.5, math.pi, -math.pi * 0.5, 0.0, math.pi * 0.5],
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
    n_blocks: int
    inst_rx_power_dbm: float
    inst_n_blocks: int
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
    tx_power_dbm: int
    status: str


@dataclass
class SimEvent:
    t_s: float
    tag: str
    message: str


@dataclass
class FrameSnapshot:
    t_s: float
    poses: list[tuple[float, float, float, float, float, float, float]]
    trails: list[list[tuple[float, float]]]
    pulses: list[TxPulse]
    links: list[list[LinkSnapshot]]
    car_stats: list[CarStatsSnapshot]
    active_directed_links: int
    verified_directed_links: int
    shadowed_links_now: int
    total_rx: int
    total_shadowed_drops: int
    total_ecdsa: int
    total_alerts: int
    total_heap: int
    peak_steps1_7_us: float
    events: list[SimEvent]
    phase_label: str


@dataclass
class ConflictMetrics:
    label: str
    pair: tuple[int, int]
    alert_triggered: bool = False
    verified: bool = False
    first_alert_t_s: float | None = None
    max_level: int = 0
    min_tcpa_s: float | None = None
    min_dcpa_m: float | None = None


@dataclass
class GridVerificationSummary:
    min_obb_clearance_m: float
    min_obb_pair: tuple[str, str]
    min_obb_t_s: float
    perp_clearances_m: dict[str, float]
    peak_directed_links: int
    peak_n_active_per_car: list[int]
    total_rx_packets: int
    shadowed_drops: int
    total_ecdsa_calls: int
    total_alerts: int
    total_heap_allocs: int
    i1_conflict: ConflictMetrics
    i4_conflict: ConflictMetrics
    peak_steps1_7_us: float
    observed_tx_powers: list[int]
    peak_mesh_t_s: float | None
    peak_mesh_frame: int | None
    dual_alert_frame: int | None


@dataclass
class InstrumentedGridResult:
    scenario: GridScenario
    frames: list[FrameSnapshot]
    summary: GridVerificationSummary


def _in_map(x: float, y: float) -> bool:
    return (MAP_X_MIN <= x <= MAP_X_MAX) and (MAP_Y_MIN <= y <= MAP_Y_MAX)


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


def _compute_cpa(
    x1: float, y1: float, vx1: float, vy1: float,
    x2: float, y2: float, vx2: float, vy2: float,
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


def _phase_label_for_time(t_s: float, i1_alert: bool, i4_alert: bool) -> str:
    if i1_alert and i4_alert:
        return "DUAL BLIND-CORNER ALERT"
    if i1_alert:
        return "I1 BLIND-CORNER ALERT"
    if i4_alert:
        return "I4 BLIND-CORNER ALERT"
    if t_s < 2.6:
        return "GRID APPROACH & SHADOWING"
    if t_s < 4.9:
        return "C2/C4 EVASIVE BRAKING"
    if t_s < 7.2:
        return "C2/C4 YIELD & CLEAR"
    if t_s < 11.2:
        return "RESUME & CROSS-GRID MESH"
    return "MULTI-BLOCK EXIT & FADE"


def run_instrumented_grid_sim(seed: int = 42, fps: int = 30) -> InstrumentedGridResult:
    scenario = build_grid_scenario()
    num_cars = len(scenario.pseudonym_ids)
    max_links = num_cars * (num_cars - 1)
    id_to_idx = {pid: idx for idx, pid in enumerate(scenario.pseudonym_ids)}

    rng = np.random.default_rng(seed)
    cfg: V2VSimConfig = default_config()

    nodes = [V2VNode(scenario.pseudonym_ids[i], cfg) for i in range(num_cars)]
    gnss_models = [GnssNoiseModel(rng, sigma_pos_m=2.0) for _ in range(num_cars)]
    for i, gm in enumerate(gnss_models):
        # Anti-lockstep staggering across the 6 cars on the 200 ms TX cadence
        gm.next_gnss_ms = float(scenario.t0_ms + i * 31)
    imu_models = [ImuNoiseModel(rng) for _ in range(num_cars)]
    baro_models = [BaroNoiseModel(rng) for _ in range(num_cars)]

    pending_rf: list[PendingTransmission] = []
    pending_n_blocks: dict[tuple[int, int, int], int] = {}
    # Link tracking matrices [rx][tx]
    rx_counts = [[0] * num_cars for _ in range(num_cars)]
    last_rx_t = [[-99.0] * num_cars for _ in range(num_cars)]
    last_rx_pwr = [[-130.0] * num_cars for _ in range(num_cars)]
    last_n_blocks = [[0] * num_cars for _ in range(num_cars)]
    last_tx_pwr = [22] * num_cars
    rx_total_per_car = [0] * num_cars
    peak_n_active_per_car = [0] * num_cars
    observed_tx_powers: set[int] = set()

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
    perp_clearances_m = {f"{CAR_LABELS[a]}-{CAR_LABELS[b]}": float("inf") for a, b in PERP_PAIRS}

    i1_metrics = ConflictMetrics(label="I1", pair=CONFLICT_I1)
    i4_metrics = ConflictMetrics(label="I4", pair=CONFLICT_I4)

    peak_directed_links = 0
    peak_mesh_t_s: float | None = None
    peak_mesh_frame: int | None = None
    best_mesh_score = (-1, -1, -1)  # (active_links, all_in_map, -shadowed)

    dual_alert_frame: int | None = None
    best_dual_score = (-1, -1, -1, -999.0)  # (both_on_map, any_nlos, level_sum, -max_tcpa)

    logged_c2_brake = False
    logged_c4_brake = False
    logged_c2_resume = False
    logged_c4_resume = False
    logged_mesh_peak = False
    logged_i1_clear = False
    logged_i4_clear = False
    total_rx_packets = 0
    shadowed_drops = 0

    total_steps = int(round(scenario.duration_s / scenario.dt_s))
    total_frames = int(round(scenario.duration_s * fps))
    frame_times = [min(scenario.duration_s, f / float(fps)) for f in range(total_frames)]
    next_frame_idx = 0
    frames: list[FrameSnapshot] = []

    def _push_event(t_s: float, tag: str, msg: str) -> None:
        events.append(SimEvent(t_s=t_s, tag=tag, message=msg))

    def _capture_frame(t_s: float, truths: list[KinematicState], headings: list[float]) -> None:
        nonlocal peak_mesh_frame, best_mesh_score, dual_alert_frame, best_dual_score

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
        shadowed_now = 0
        i1_alert_on = False
        i4_alert_on = False
        i1_lvl_max = 0
        i4_lvl_max = 0
        i1_nlos_on = False
        i4_nlos_on = False
        i1_tcpa_min = 999.0
        i4_tcpa_min = 999.0

        for rx_i in range(num_cars):
            rx_pos = (truths[rx_i].x, truths[rx_i].y, truths[rx_i].z)
            row: list[LinkSnapshot] = []
            for tx_j in range(num_cars):
                if rx_i == tx_j:
                    row.append(
                        LinkSnapshot(0, -99.0, False, -130.0, 0, 0.0, 0, False, False, 0, 0.0, 0.0)
                    )
                    continue
                tx_pos = (truths[tx_j].x, truths[tx_j].y, truths[tx_j].z)
                inst_n_blk = count_blocks_crossed(tx_pos, rx_pos, scenario.obstacles)
                inst_pwr = compute_grid_rx_power_dbm(
                    tx_pos, rx_pos, float(last_tx_pwr[tx_j]), scenario.obstacles
                )
                is_active = (t_s - last_rx_t[rx_i][tx_j]) <= 1.0 + 1e-6
                if is_active:
                    active_directed += 1
                elif inst_pwr < RX_SENSITIVITY_DBM:
                    shadowed_now += 1
                is_verified = nodes[rx_i].has_verified_peer(scenario.pseudonym_ids[tx_j])
                if is_verified:
                    verified_directed += 1
                lvl, tcpa_s, dcpa_m, exp_t = active_alerts[rx_i][tx_j]
                alert_on = (lvl > 0) and (t_s <= exp_t)
                if alert_on:
                    pair_set = {rx_i, tx_j}
                    if pair_set == set(CONFLICT_I1):
                        i1_alert_on = True
                        i1_lvl_max = max(i1_lvl_max, lvl)
                        i1_tcpa_min = min(i1_tcpa_min, tcpa_s)
                        if last_n_blocks[rx_i][tx_j] >= 1 or inst_n_blk >= 1:
                            i1_nlos_on = True
                    elif pair_set == set(CONFLICT_I4):
                        i4_alert_on = True
                        i4_lvl_max = max(i4_lvl_max, lvl)
                        i4_tcpa_min = min(i4_tcpa_min, tcpa_s)
                        if last_n_blocks[rx_i][tx_j] >= 1 or inst_n_blk >= 1:
                            i4_nlos_on = True

                row.append(
                    LinkSnapshot(
                        rx_count=rx_counts[rx_i][tx_j],
                        last_rx_t=last_rx_t[rx_i][tx_j],
                        rx_active=is_active,
                        rx_power_dbm=last_rx_pwr[rx_i][tx_j],
                        n_blocks=last_n_blocks[rx_i][tx_j],
                        inst_rx_power_dbm=inst_pwr,
                        inst_n_blocks=inst_n_blk,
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
            elif i == 1 and 2.6 <= t_s < 6.2:
                status = "YIELD" if truths[i].vy < 0.5 else "BRAKE"
            elif i == 3 and 3.4 <= t_s < 7.2:
                status = "YIELD" if abs(truths[i].vy) < 0.5 else "BRAKE"
            elif st.n_active == num_cars - 1:
                status = "5/5 OK"
            else:
                status = f"{st.n_active}/5"
            car_stats_list.append(
                CarStatsSnapshot(
                    n_active=int(st.n_active),
                    cbr=float(st.cbr),
                    rx_total=rx_total_per_car[i],
                    ecdsa_calls=int(st.ecdsa_calls),
                    alerts_count=int(st.alerts_count),
                    heap_allocs=int(st.heap_allocs),
                    max_steps1_7_us=max_us,
                    tx_power_dbm=last_tx_pwr[i],
                    status=status,
                )
            )

        frame_idx = len(frames)
        all_in_map = 1 if all(_in_map(truths[i].x, truths[i].y) for i in range(num_cars)) else 0
        # Prefer a peak 30/30 mesh frame with all 6 cars on map and no overlapping alert card
        mesh_score = (active_directed, all_in_map, 0 if (i1_alert_on or i4_alert_on) else 1, -shadowed_now)
        if mesh_score > best_mesh_score:
            best_mesh_score = mesh_score
            peak_mesh_frame = frame_idx

        if i1_alert_on and i4_alert_on:
            both_on_map = 1 if all(_in_map(truths[i].x, truths[i].y) for i in (0, 1, 2, 3)) else 0
            any_nlos = 1 if (i1_nlos_on or i4_nlos_on) else 0
            both_nlos = 1 if (i1_nlos_on and i4_nlos_on) else 0
            lvl_sum = i1_lvl_max + i4_lvl_max
            rank = (both_on_map, both_nlos, any_nlos, lvl_sum, -max(i1_tcpa_min, i4_tcpa_min))
            if rank > best_dual_score:
                best_dual_score = rank
                dual_alert_frame = frame_idx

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
                shadowed_links_now=shadowed_now,
                total_rx=total_rx_packets,
                total_shadowed_drops=shadowed_drops,
                total_ecdsa=tot_ecdsa,
                total_alerts=tot_alerts,
                total_heap=tot_heap,
                peak_steps1_7_us=peak_us,
                events=list(events),
                phase_label=_phase_label_for_time(t_s, i1_alert_on, i4_alert_on),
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

            # Analytical zero-collision verification across all 15 pairs & 9 perpendicular pairs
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
            for a, b in PERP_PAIRS:
                dist = math.hypot(truths[a].x - truths[b].x, truths[a].y - truths[b].y)
                key = f"{CAR_LABELS[a]}-{CAR_LABELS[b]}"
                if dist < perp_clearances_m[key]:
                    perp_clearances_m[key] = dist

            # Append trails every 30 ms (~2.4 s tail)
            if step % 3 == 0:
                for i in range(num_cars):
                    trails[i].append((truths[i].x, truths[i].y))
                    if len(trails[i]) > 80:
                        trails[i].pop(0)

            # Kinematic milestone logs
            if not logged_c2_brake and t_s >= 2.6:
                logged_c2_brake = True
                _push_event(t_s, "EVADE", "C2 brakes at I1 (-4.5 m/s^2) yielding to C1")
            if not logged_c4_brake and t_s >= 3.4:
                logged_c4_brake = True
                _push_event(t_s, "EVADE", "C4 brakes at I4 (-4.5 m/s^2) yielding to C3")
            if not logged_c2_resume and t_s >= 6.2:
                logged_c2_resume = True
                _push_event(t_s, "EVADE", "I1 clear; C2 accelerates (+3.0 m/s^2)")
            if not logged_c4_resume and t_s >= 7.2:
                logged_c4_resume = True
                _push_event(t_s, "EVADE", "I4 clear; C4 accelerates (+3.0 m/s^2)")

            # 1. Step sensors and poll TX
            for i in range(num_cars):
                st = truths[i]
                # Bounded urban-canyon HDOP spikes specifically on intersection approaches
                near_obs = any(
                    math.hypot(st.x - ix, st.y - iy) <= 22.0
                    for (ix, iy) in INTERSECTION_COORDS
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
                    if _in_map(st.x, st.y):
                        recent_pulses.append(TxPulse(car_idx=i, x=st.x, y=st.y, t_start_s=t_s))
                        recent_pulses = [p for p in recent_pulses if p.t_start_s >= t_s - 0.5]
                for raw_bytes, tx_pwr, _ in tx_frames:
                    last_tx_pwr[i] = int(tx_pwr)
                    observed_tx_powers.add(int(tx_pwr))
                    tx_pos = (st.x, st.y, st.z)
                    for j in range(num_cars):
                        if j == i:
                            continue
                        rx_pos = (truths[j].x, truths[j].y, truths[j].z)
                        rx_pwr = compute_grid_rx_power_dbm(
                            tx_pos, rx_pos, float(tx_pwr), scenario.obstacles
                        )
                        if rx_pwr < RX_SENSITIVITY_DBM:
                            shadowed_drops += 1
                            continue
                        pending_n_blocks[(i, j, now_ms)] = count_blocks_crossed(
                            tx_pos, rx_pos, scenario.obstacles
                        )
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
                    n_blk = pending_n_blocks.get((tx_j, rx_i, int(round(tr.tx_start_ms))))
                    if n_blk is None:
                        tx_pos = (truths[tx_j].x, truths[tx_j].y, truths[tx_j].z)
                        rx_pos = (truths[rx_i].x, truths[rx_i].y, truths[rx_i].z)
                        n_blk = count_blocks_crossed(tx_pos, rx_pos, scenario.obstacles)
                    last_n_blocks[rx_i][tx_j] = n_blk

                    if n_blk >= 1 and (rx_i, tx_j) not in ever_nlos_pair:
                        ever_nlos_pair.add((rx_i, tx_j))
                        pair_set = {rx_i, tx_j}
                        if pair_set == set(CONFLICT_I1):
                            _push_event(
                                t_s,
                                "NLOS",
                                f"{CAR_LABELS[rx_i]} RX {CAR_LABELS[tx_j]} I1 {n_blk}blk NLOS ({tr.rx_power_dbm:.0f} dBm)",
                            )
                        elif pair_set == set(CONFLICT_I4):
                            _push_event(
                                t_s,
                                "NLOS",
                                f"{CAR_LABELS[rx_i]} RX {CAR_LABELS[tx_j]} I4 {n_blk}blk NLOS ({tr.rx_power_dbm:.0f} dBm)",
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

                        pair_set = {rx_i, peer_idx}
                        for cm in (i1_metrics, i4_metrics):
                            if pair_set == set(cm.pair):
                                cm.alert_triggered = True
                                if cm.first_alert_t_s is None:
                                    cm.first_alert_t_s = t_s
                                cm.max_level = max(cm.max_level, lvl)
                                if cm.min_tcpa_s is None or tcpa_s < cm.min_tcpa_s:
                                    cm.min_tcpa_s = tcpa_s
                                if cm.min_dcpa_m is None or dcpa_m < cm.min_dcpa_m:
                                    cm.min_dcpa_m = dcpa_m
                                if rx_node.has_verified_peer(scenario.pseudonym_ids[peer_idx]):
                                    cm.verified = True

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
                for tr in due:
                    pending_n_blocks.pop((tr.tx_idx, tr.rx_idx, int(round(tr.tx_start_ms))), None)

            # Check active directed links milestone
            active_now = sum(
                1
                for r in range(num_cars)
                for c in range(num_cars)
                if r != c and (t_s - last_rx_t[r][c]) <= 1.0 + 1e-6
            )
            if active_now > peak_directed_links:
                peak_directed_links = active_now
            if not logged_mesh_peak and active_now >= max_links:
                logged_mesh_peak = True
                peak_mesh_t_s = t_s
                _push_event(t_s, "MESH", f"{max_links}/{max_links} grid links active (n_active=5)")

            if (
                i1_metrics.alert_triggered
                and not logged_i1_clear
                and t_s > (i1_metrics.first_alert_t_s or 0.0) + 1.5
                and active_alerts[0][1][3] < t_s
                and active_alerts[1][0][3] < t_s
            ):
                logged_i1_clear = True
                _push_event(t_s, "CLEAR", "I1 C1-C2 blind-corner alert cleared safely")

            if (
                i4_metrics.alert_triggered
                and not logged_i4_clear
                and t_s > (i4_metrics.first_alert_t_s or 0.0) + 1.5
                and active_alerts[2][3][3] < t_s
                and active_alerts[3][2][3] < t_s
            ):
                logged_i4_clear = True
                _push_event(t_s, "CLEAR", "I4 C3-C4 blind-corner alert cleared safely")

            # Capture 30 Hz video snapshots
            while next_frame_idx < total_frames and t_s + 1e-6 >= frame_times[next_frame_idx]:
                _capture_frame(t_s, truths, headings)
                next_frame_idx += 1

        # Final stats before closing nodes
        final_stats = [n.get_stats() for n in nodes]
        total_ecdsa_calls = sum(int(st.ecdsa_calls) for st in final_stats)
        total_alerts = sum(int(st.alerts_count) for st in final_stats)
        total_heap_allocs = sum(int(st.heap_allocs) for st in final_stats)
        peak_steps1_7_us = max(int(st.max_steps1_7_ns) for st in final_stats) / 1000.0
        for cm in (i1_metrics, i4_metrics):
            a, b = cm.pair
            if nodes[a].has_verified_peer(scenario.pseudonym_ids[b]) or nodes[b].has_verified_peer(
                scenario.pseudonym_ids[a]
            ):
                cm.verified = True
        if peak_mesh_t_s is None and peak_mesh_frame is not None:
            peak_mesh_t_s = frames[peak_mesh_frame].t_s
    finally:
        for n in nodes:
            n.close()

    summary = GridVerificationSummary(
        min_obb_clearance_m=min_obb_clearance_m,
        min_obb_pair=min_obb_pair,
        min_obb_t_s=min_obb_t_s,
        perp_clearances_m=perp_clearances_m,
        peak_directed_links=peak_directed_links,
        peak_n_active_per_car=peak_n_active_per_car,
        total_rx_packets=total_rx_packets,
        shadowed_drops=shadowed_drops,
        total_ecdsa_calls=total_ecdsa_calls,
        total_alerts=total_alerts,
        total_heap_allocs=total_heap_allocs,
        i1_conflict=i1_metrics,
        i4_conflict=i4_metrics,
        peak_steps1_7_us=peak_steps1_7_us,
        observed_tx_powers=sorted(observed_tx_powers),
        peak_mesh_t_s=peak_mesh_t_s,
        peak_mesh_frame=peak_mesh_frame,
        dual_alert_frame=dual_alert_frame,
    )
    _verify_summary(summary)
    return InstrumentedGridResult(scenario=scenario, frames=frames, summary=summary)


def _verify_summary(s: GridVerificationSummary) -> None:
    assert s.min_obb_clearance_m >= 1.5, (
        f"Physical collision/too-close OBB: {s.min_obb_clearance_m:.2f}m "
        f"between {s.min_obb_pair} at t={s.min_obb_t_s:.2f}s"
    )
    for pair_name, d_min in s.perp_clearances_m.items():
        assert d_min >= 7.0, f"Perpendicular pair {pair_name} too close: {d_min:.2f}m < 7.0m"
    assert s.total_heap_allocs == 0, f"Zero-heap violated: {s.total_heap_allocs}"
    assert s.shadowed_drops > 0, "Expected multi-block RF shadowing outages (shadowed_drops > 0)"
    assert s.peak_directed_links >= 24, f"Expected peak_directed_links >= 24, got {s.peak_directed_links}"
    assert all(n >= 4 for n in s.peak_n_active_per_car), (
        f"Expected all cars peak n_active >= 4, got {s.peak_n_active_per_car}"
    )
    assert s.i1_conflict.alert_triggered and s.i1_conflict.verified, (
        f"Expected I1 C1-C2 alert & ECDSA verification: {s.i1_conflict}"
    )
    assert s.i4_conflict.alert_triggered and s.i4_conflict.verified, (
        f"Expected I4 C3-C4 alert & ECDSA verification: {s.i4_conflict}"
    )
    assert s.dual_alert_frame is not None, "Expected simultaneous dual alert frame (I1 & I4)"


def _draw_static_grid_map(ax: plt.Axes, scenario: GridScenario) -> plt.Text:
    """Draw static 2x2 urban grid, 9 bounded city blocks, crosswalks, legend, compass/scale."""
    ax.set_facecolor(GRASS_BG)
    ax.set_xlim(MAP_X_MIN, MAP_X_MAX)
    ax.set_ylim(MAP_Y_MIN, MAP_Y_MAX)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_edgecolor(PANEL_BORDER)
        spine.set_linewidth(1.2)

    # Subtle 20 m background grid
    for gx in range(-100, 101, 20):
        ax.plot([gx, gx], [MAP_Y_MIN, MAP_Y_MAX], color="#141c27", lw=0.5, zorder=0)
    for gy in range(-80, 81, 20):
        ax.plot([MAP_X_MIN, MAP_X_MAX], [gy, gy], color="#141c27", lw=0.5, zorder=0)

    # Road shoulders / sidewalks (half-width + 1.4 m)
    sh_hw = ROAD_HALF_W + 1.4
    for rx in (AVE_W_X, AVE_E_X):
        ax.add_patch(
            patches.Rectangle(
                (rx - sh_hw, MAP_Y_MIN), sh_hw * 2, MAP_Y_MAX - MAP_Y_MIN,
                facecolor="#26303d", edgecolor="none", zorder=1,
            )
        )
    for ry in (ST_S_Y, ST_N_Y):
        ax.add_patch(
            patches.Rectangle(
                (MAP_X_MIN, ry - sh_hw), MAP_X_MAX - MAP_X_MIN, sh_hw * 2,
                facecolor="#26303d", edgecolor="none", zorder=1,
            )
        )

    # Asphalt roadways (7.2 m wide)
    for rx in (AVE_W_X, AVE_E_X):
        ax.add_patch(
            patches.Rectangle(
                (rx - ROAD_HALF_W, MAP_Y_MIN), ROAD_HALF_W * 2, MAP_Y_MAX - MAP_Y_MIN,
                facecolor=ROAD_ASPHALT, edgecolor="none", zorder=2,
            )
        )
    for ry in (ST_S_Y, ST_N_Y):
        ax.add_patch(
            patches.Rectangle(
                (MAP_X_MIN, ry - ROAD_HALF_W), MAP_X_MAX - MAP_X_MIN, ROAD_HALF_W * 2,
                facecolor=ROAD_ASPHALT, edgecolor="none", zorder=2,
            )
        )

    # Dashed yellow center dividers between intersections
    dash_kw = dict(color="#d29922", lw=1.0, ls=(0, (5, 5)), alpha=0.65, zorder=3)
    h_segs = [(MAP_X_MIN, AVE_W_X - 7.5), (AVE_W_X + 7.5, AVE_E_X - 7.5), (AVE_E_X + 7.5, MAP_X_MAX)]
    for ry in (ST_S_Y, ST_N_Y):
        for x0, x1 in h_segs:
            ax.plot([x0, x1], [ry, ry], **dash_kw)
    v_segs = [(MAP_Y_MIN, ST_S_Y - 7.5), (ST_S_Y + 7.5, ST_N_Y - 7.5), (ST_N_Y + 7.5, MAP_Y_MAX)]
    for rx in (AVE_W_X, AVE_E_X):
        for y0, y1 in v_segs:
            ax.plot([rx, rx], [y0, y1], **dash_kw)

    # Outer curb lane edge lines
    curb_kw = dict(color="#64748b", lw=0.9, zorder=3)
    for ry in (ST_S_Y, ST_N_Y):
        for sign in (-1.0, 1.0):
            for x0, x1 in [
                (MAP_X_MIN, AVE_W_X - ROAD_HALF_W),
                (AVE_W_X + ROAD_HALF_W, AVE_E_X - ROAD_HALF_W),
                (AVE_E_X + ROAD_HALF_W, MAP_X_MAX),
            ]:
                ax.plot([x0, x1], [ry + sign * ROAD_HALF_W, ry + sign * ROAD_HALF_W], **curb_kw)
    for rx in (AVE_W_X, AVE_E_X):
        for sign in (-1.0, 1.0):
            for y0, y1 in [
                (MAP_Y_MIN, ST_S_Y - ROAD_HALF_W),
                (ST_S_Y + ROAD_HALF_W, ST_N_Y - ROAD_HALF_W),
                (ST_N_Y + ROAD_HALF_W, MAP_Y_MAX),
            ]:
                ax.plot([rx + sign * ROAD_HALF_W, rx + sign * ROAD_HALF_W], [y0, y1], **curb_kw)

    # Crosswalks & stop lines at all 4 intersections + subtle intersection badges
    stripe_offsets = np.linspace(-ROAD_HALF_W + 0.55, ROAD_HALF_W - 0.55, 6)
    badge_offsets = {"I1": (-11.2, -11.2), "I2": (11.2, -11.2), "I3": (-11.2, 11.2), "I4": (12.0, 18.0)}
    for name, ix, iy in INTERSECTIONS:
        for s_off in stripe_offsets:
            ax.add_patch(patches.Rectangle((ix - 6.8, iy + s_off - 0.22), 2.1, 0.44, facecolor="#cbd5e1", alpha=0.5, edgecolor="none", zorder=3))
            ax.add_patch(patches.Rectangle((ix + 4.7, iy + s_off - 0.22), 2.1, 0.44, facecolor="#cbd5e1", alpha=0.5, edgecolor="none", zorder=3))
            ax.add_patch(patches.Rectangle((ix + s_off - 0.22, iy - 6.8), 0.44, 2.1, facecolor="#cbd5e1", alpha=0.5, edgecolor="none", zorder=3))
            ax.add_patch(patches.Rectangle((ix + s_off - 0.22, iy + 4.7), 0.44, 2.1, facecolor="#cbd5e1", alpha=0.5, edgecolor="none", zorder=3))
        ax.plot([ix - 7.5, ix - 7.5], [iy - ROAD_HALF_W, iy], color="#f8fafc", lw=1.6, alpha=0.82, zorder=3)
        ax.plot([ix + 7.5, ix + 7.5], [iy, iy + ROAD_HALF_W], color="#f8fafc", lw=1.6, alpha=0.82, zorder=3)
        ax.plot([ix, ix + ROAD_HALF_W], [iy - 7.5, iy - 7.5], color="#f8fafc", lw=1.6, alpha=0.82, zorder=3)
        ax.plot([ix - ROAD_HALF_W, ix], [iy + 7.5, iy + 7.5], color="#f8fafc", lw=1.6, alpha=0.82, zorder=3)
        bdx, bdy = badge_offsets[name]
        ax.text(
            ix + bdx, iy + bdy, name,
            color="#e2e8f0", fontsize=7.6, fontweight="bold", family="monospace",
            ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.20", facecolor="#161f2c", edgecolor="#64748b", lw=0.9, alpha=0.92),
            zorder=6,
        )

    # 9 bounded concrete city blocks (B1-B9)
    for obs in scenario.obstacles:
        w = obs.x_max - obs.x_min
        h = obs.y_max - obs.y_min
        bldg = patches.Rectangle(
            (obs.x_min, obs.y_min),
            w,
            h,
            facecolor=BUILDING_FILL,
            edgecolor="#343f4d",
            linewidth=1.5,
            hatch="///",
            zorder=4,
        )
        ax.add_patch(bldg)
        # Crisp bright outer diffraction perimeter
        ax.add_patch(
            patches.Rectangle(
                (obs.x_min, obs.y_min),
                w,
                h,
                facecolor="none",
                edgecolor="#64748b",
                linewidth=1.2,
                zorder=5,
            )
        )
        # Subtle block ID stamp in a clear corner away from overlays & badges
        if obs.block_id == "B1":
            lx, ly, ha, va = obs.x_min + 3.0, obs.y_min + 3.0, "left", "bottom"
        elif obs.block_id == "B9":
            lx, ly, ha, va = 0.5 * (obs.x_min + obs.x_max), obs.y_max - 2.8, "center", "top"
        elif obs.block_id == "B5":
            lx, ly, ha, va = 0.0, -17.5, "center", "center"
        else:
            lx, ly, ha, va = 0.5 * (obs.x_min + obs.x_max), 0.5 * (obs.y_min + obs.y_max), "center", "center"
        id_bbox = (
            dict(boxstyle="round,pad=0.18", facecolor="#121821", edgecolor="none", alpha=0.88)
            if obs.block_id in ("B1", "B5", "B9")
            else None
        )
        ax.text(
            lx, ly, obs.block_id,
            color="#8b9bb0" if obs.block_id in ("B1", "B5", "B9") else "#6f8096",
            fontsize=7.6, fontweight="bold", family="monospace",
            ha=ha, va=va, bbox=id_bbox, zorder=7 if obs.block_id in ("B1", "B5", "B9") else 5,
        )

    # Road name tags along quiet margins
    ax.text(AVE_W_X, MAP_Y_MAX - 2.2, "AVE W", color="#94a3b8", fontsize=6.6, fontweight="bold", ha="center", va="top", zorder=6)
    ax.text(AVE_E_X, MAP_Y_MAX - 2.2, "AVE E", color="#94a3b8", fontsize=6.6, fontweight="bold", ha="center", va="top", zorder=6)
    ax.text(MAP_X_MIN + 2.0, ST_S_Y, "ST S", color="#94a3b8", fontsize=6.6, fontweight="bold", ha="left", va="center", rotation=90, zorder=6)
    ax.text(MAP_X_MIN + 2.0, ST_N_Y, "ST N", color="#94a3b8", fontsize=6.6, fontweight="bold", ha="left", va="center", rotation=90, zorder=6)

    # Static Central Plaza label inside B5 (hidden dynamically whenever conflict card renders)
    txt_b5_static = ax.text(
        0.0,
        0.0,
        "CENTRAL PLAZA\nNLOS +22 dB / block",
        color="#d1dae5",
        fontsize=8.6,
        fontweight="bold",
        ha="center",
        va="center",
        bbox=dict(boxstyle="round,pad=0.46", facecolor="#121821", edgecolor="#526072", alpha=0.96),
        zorder=16,
    )

    # Legend tucked cleanly inside B1 (NW block: x in [-112, -52.2], y in [38.2, 90])
    legend_handles = [
        Line2D([0], [0], color=CYAN_LOS, lw=1.8, alpha=0.85, label="LOS Link (0 blk)"),
        Line2D([0], [0], color=VIOLET_NLOS, lw=1.9, ls="--", label="NLOS Link (1 blk)"),
        Line2D([0], [0], color=MAGENTA_2BLK, lw=1.9, ls=":", label="Multi-Block (2+ blk)"),
        Line2D([0], [0], color=EMERALD_ECDSA, lw=2.3, label="ECDSA-Verified Peer"),
        Line2D([0], [0], color=AMBER_WARN, lw=2.5, label="Warning Alert"),
        Line2D([0], [0], color=RED_CRIT, lw=2.7, label="Critical Alert"),
        Line2D([0], [0], marker="x", color=RED_CRIT, markersize=6.5, lw=0, mew=2.0, label="Predicted CPA"),
    ]
    leg = ax.legend(
        handles=legend_handles,
        loc="upper left",
        bbox_to_anchor=(0.015, 0.985),
        frameon=True,
        facecolor="#131922",
        edgecolor="#30363d",
        labelcolor=TEXT_PRIMARY,
        fontsize=6.6,
        handlelength=1.9,
        borderpad=0.50,
        labelspacing=0.40,
    )
    leg.get_frame().set_alpha(0.97)
    leg.set_zorder(15)

    # Compass + 20 m Scale Bar + RF summary tucked inside B9 (SE block: x in [52.2, 112], y in [-90, -38.2])
    ax.plot([72.0, 92.0], [-56.0, -56.0], color=TEXT_PRIMARY, lw=1.9, zorder=15)
    ax.plot([72.0, 72.0], [-57.5, -54.5], color=TEXT_PRIMARY, lw=1.5, zorder=15)
    ax.plot([92.0, 92.0], [-57.5, -54.5], color=TEXT_PRIMARY, lw=1.5, zorder=15)
    ax.text(82.0, -53.2, "20 m", color=TEXT_PRIMARY, fontsize=7.6, ha="center", va="bottom", fontweight="bold", zorder=15)
    ax.annotate("", xy=(102.0, -47.5), xytext=(102.0, -57.5), arrowprops=dict(arrowstyle="-|>", color=CYAN_LOS, lw=1.6), zorder=15)
    ax.text(102.0, -46.2, "N", color=CYAN_LOS, fontsize=7.8, fontweight="bold", ha="center", va="bottom", zorder=15)
    ax.text(
        82.5,
        -73.5,
        "2x2 Urban Grid (4 Int.)\n865 MHz GFSK · 200 kbps\nTX: +22 dBm · Sens: -105 dBm\nLoss: +22 dB / block",
        color="#a3b1c2",
        fontsize=6.7,
        ha="center",
        va="center",
        linespacing=1.42,
        bbox=dict(boxstyle="round,pad=0.42", facecolor="#131922", edgecolor="#30363d", alpha=0.97),
        zorder=15,
    )

    return txt_b5_static


def render_grid_video(
    result: InstrumentedGridResult,
    output_path: Path,
    fps: int = 30,
    save_keyframes: bool = False,
) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    scenario = result.scenario
    num_cars = len(scenario.pseudonym_ids)
    max_links = num_cars * (num_cars - 1)
    frames = result.frames

    fig = plt.figure(figsize=(16, 9), dpi=100, facecolor=BG_DARK)

    # Fixed normalized axes rectangles for zero-overlap layout
    ax_header = fig.add_axes([0.025, 0.916, 0.950, 0.068], facecolor=BG_DARK)
    ax_map = fig.add_axes([0.025, 0.068, 0.602, 0.834], facecolor=GRASS_BG)
    ax_matrix = fig.add_axes([0.646, 0.548, 0.329, 0.354], facecolor=PANEL_BG)
    ax_table = fig.add_axes([0.646, 0.266, 0.329, 0.264], facecolor=PANEL_BG)
    ax_log = fig.add_axes([0.646, 0.068, 0.329, 0.180], facecolor=PANEL_BG)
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

    # --- Header ---
    ax_header.text(
        0.002, 0.64,
        "V2V 2x2 Urban Grid (4 Intersections, 6 Cars) Mutual Detection & Dual NLOS Alerts",
        color=TEXT_PRIMARY, fontsize=13.5, fontweight="bold", va="center", ha="left",
    )
    ax_header.text(
        0.002, 0.22,
        "Real C++17 Zero-Heap Engine (v2v_sim.dll)  ·  9 Bounded Blocks (+22 dB/blk)  ·  865 MHz GFSK  ·  Verify-on-Demand ECDSA",
        color=TEXT_MUTED, fontsize=8.4, va="center", ha="left",
    )
    txt_phase_badge = ax_header.text(
        0.822, 0.50, "APPROACH",
        color="#e6edf3", fontsize=8.1, fontweight="bold", ha="right", va="center",
        bbox=dict(boxstyle="round,pad=0.36", facecolor="#1f2937", edgecolor=CYAN_LOS, lw=1.1),
    )
    txt_clock = ax_header.text(
        0.996, 0.50, "t = 0.00 s",
        color=CYAN_LOS, fontsize=13.2, fontweight="bold", family="monospace", ha="right", va="center",
    )

    # --- Footer ---
    txt_footer = ax_footer.text(
        0.50, 0.50, "",
        color="#9fb1c7", fontsize=8.1, family="monospace", ha="center", va="center",
    )

    # --- Map static backdrop ---
    txt_b5_static = _draw_static_grid_map(ax_map, scenario)

    # Dynamic map artists (vehicles, trails, arrows, labels)
    trail_lines = [
        ax_map.plot([], [], color=CAR_COLORS[i], lw=1.7, alpha=0.38, zorder=7)[0]
        for i in range(num_cars)
    ]
    car_patches: list[patches.Rectangle] = []
    windshield_patches: list[patches.Rectangle] = []
    car_arrows = []
    car_labels = []
    for i in range(num_cars):
        body = patches.Rectangle(
            (-2.6, -1.15), 5.2, 2.3,
            facecolor=CAR_COLORS[i], edgecolor="#f8fafc", linewidth=0.9, zorder=12,
        )
        ws = patches.Rectangle(
            (0.35, -0.82), 1.25, 1.64,
            facecolor="#0f172a", edgecolor="none", alpha=0.82, zorder=13,
        )
        ax_map.add_patch(body)
        ax_map.add_patch(ws)
        car_patches.append(body)
        windshield_patches.append(ws)
        arr = ax_map.plot([], [], color=CAR_COLORS[i], lw=1.7, alpha=0.85, zorder=11)[0]
        car_arrows.append(arr)
        lbl = ax_map.text(
            0.0, 0.0, "",
            color="#f8fafc", fontsize=6.9, fontweight="bold", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.19", facecolor="#0d1117", edgecolor=CAR_COLORS[i], lw=0.95, alpha=0.92),
            zorder=16,
        )
        car_labels.append(lbl)

    # Pool for RF pulse rings
    max_pulses = 28
    pulse_circles = [
        patches.Circle((0, 0), 1.0, facecolor="none", edgecolor=CYAN_LOS, lw=1.0, alpha=0.0, zorder=6)
        for _ in range(max_pulses)
    ]
    for c in pulse_circles:
        ax_map.add_patch(c)

    # 15 undirected pair link lines + emerald ECDSA underlay casings
    pair_lines: dict[tuple[int, int], Line2D] = {}
    ecdsa_casings: dict[tuple[int, int], Line2D] = {}
    for a in range(num_cars):
        for b in range(a + 1, num_cars):
            casing = ax_map.plot([], [], color=EMERALD_ECDSA, lw=5.4, alpha=0.0, zorder=10)[0]
            ecdsa_casings[(a, b)] = casing
            ln = ax_map.plot([], [], lw=1.0, alpha=0.0, zorder=8)[0]
            pair_lines[(a, b)] = ln

    # Up to 2 simultaneous CPA projection pairs & red X markers (I1 and I4)
    cpa_artists = []
    for _ in range(2):
        p1 = ax_map.plot([], [], ls=":", lw=1.8, color=AMBER_WARN, alpha=0.0, zorder=10)[0]
        p2 = ax_map.plot([], [], ls=":", lw=1.8, color=AMBER_WARN, alpha=0.0, zorder=10)[0]
        mk = ax_map.plot([], [], marker="x", markersize=11.5, mew=2.6, color=RED_CRIT, alpha=0.0, zorder=15)[0]
        cpa_artists.append((p1, p2, mk))

    # Active conflict callout card inside Central Plaza B5 (0, 0)
    txt_conflict_card = ax_map.text(
        0.0, 0.0, "",
        color=TEXT_PRIMARY, fontsize=6.4, family="monospace",
        ha="center", va="center", linespacing=1.42,
        bbox=dict(boxstyle="round,pad=0.72", facecolor="#2b1114", edgecolor=RED_CRIT, lw=1.5, alpha=0.96),
        visible=False, zorder=17,
    )

    # --- Right Top: 6x6 Mutual Detection Matrix ---
    ax_matrix.text(0.04, 0.922, "6x6 MUTUAL DETECTION MATRIX", color=TEXT_PRIMARY, fontsize=9.4, fontweight="bold", va="center")
    ax_matrix.text(0.04, 0.852, "Rows: RX Node   ·   Cols: TX Peer", color=TEXT_MUTED, fontsize=7.2, va="center")
    txt_matrix_count = ax_matrix.text(
        0.96, 0.922, f"0 / {max_links} LINKS",
        color=CYAN_LOS, fontsize=8.0, fontweight="bold", family="monospace",
        ha="right", va="center",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#0c2d48", edgecolor=CYAN_LOS, lw=0.9),
    )
    txt_matrix_sub = ax_matrix.text(
        0.96, 0.852, "ECDSA: 0  ·  SHDW: 0",
        color=EMERALD_ECDSA, fontsize=7.1, family="monospace", ha="right", va="center",
    )

    mat_x0, mat_y0 = 0.145, 0.056
    cell_w = 0.132
    cell_h = 0.105
    gap_x = 0.007
    gap_y = 0.009

    for idx in range(num_cars):
        cx = mat_x0 + idx * (cell_w + gap_x) + cell_w * 0.5
        ax_matrix.text(cx, mat_y0 + num_cars * (cell_h + gap_y) + 0.024, f"TX {CAR_LABELS[idx]}", color=CAR_COLORS[idx], fontsize=6.9, fontweight="bold", ha="center", va="center")
        ry = mat_y0 + (num_cars - 1 - idx) * (cell_h + gap_y) + cell_h * 0.5
        ax_matrix.text(mat_x0 - 0.018, ry, f"RX {CAR_LABELS[idx]}", color=CAR_COLORS[idx], fontsize=6.9, fontweight="bold", ha="right", va="center")

    mat_rects: list[list[patches.Rectangle]] = []
    mat_texts: list[list[plt.Text]] = []
    for r in range(num_cars):
        rect_row = []
        txt_row = []
        for c in range(num_cars):
            x = mat_x0 + c * (cell_w + gap_x)
            y = mat_y0 + (num_cars - 1 - r) * (cell_h + gap_y)
            rect = patches.Rectangle((x, y), cell_w, cell_h, facecolor="#161b22", edgecolor="#2a3441", lw=0.85)
            ax_matrix.add_patch(rect)
            t = ax_matrix.text(
                x + cell_w * 0.5, y + cell_h * 0.5, "—",
                color=TEXT_MUTED, fontsize=5.8, fontweight="bold", family="monospace",
                ha="center", va="center", linespacing=1.18,
            )
            rect_row.append(rect)
            txt_row.append(t)
        mat_rects.append(rect_row)
        mat_texts.append(txt_row)

    # --- Right Middle: Per-Car V2V Telemetry Table (6 rows) ---
    ax_table.text(0.04, 0.908, "PER-CAR V2V ENGINE TELEMETRY", color=TEXT_PRIMARY, fontsize=9.2, fontweight="bold", va="center")
    col_x = [0.055, 0.215, 0.350, 0.485, 0.615, 0.740, 0.892]
    col_headers = ["Car", "km/h", "Peers", "RX", "ECDSA", "CBR%", "Status"]
    col_ha = ["left", "center", "center", "center", "center", "center", "center"]
    ax_table.plot([0.03, 0.97], [0.742, 0.742], color=PANEL_BORDER, lw=0.9)
    for cx, hdr, ha in zip(col_x, col_headers, col_ha):
        ax_table.text(cx, 0.798, hdr, color=TEXT_MUTED, fontsize=7.2, fontweight="bold", ha=ha, va="center")

    table_rows: list[list[plt.Text]] = []
    for i in range(num_cars):
        ry = 0.648 - i * 0.111
        row_bg = patches.Rectangle((0.03, ry - 0.046), 0.94, 0.092, facecolor="#151d29" if i % 2 == 0 else "#121822", edgecolor="none")
        ax_table.add_patch(row_bg)
        dot = patches.Circle((0.060, ry), 0.010, facecolor=CAR_COLORS[i], edgecolor="none")
        ax_table.add_patch(dot)
        row_txts = [
            ax_table.text(0.086, ry, f"{CAR_LABELS[i]}({CAR_DIRS[i]})", color=CAR_COLORS[i], fontsize=7.4, fontweight="bold", family="monospace", ha="left", va="center")
        ]
        for col_i in range(1, 7):
            row_txts.append(ax_table.text(col_x[col_i], ry, "", color=TEXT_PRIMARY, fontsize=7.4, family="monospace", ha="center", va="center"))
        table_rows.append(row_txts)

    # --- Right Bottom: Live C++ Engine Event Log (last 6 events) ---
    ax_log.text(0.04, 0.875, "LIVE C++ ENGINE EVENT LOG", color=TEXT_PRIMARY, fontsize=9.0, fontweight="bold", va="center")
    ax_log.plot([0.03, 0.97], [0.775, 0.775], color=PANEL_BORDER, lw=0.9)
    log_texts = [
        ax_log.text(0.032, 0.675 - k * 0.112, "", color=TEXT_MUTED, fontsize=6.6, family="monospace", ha="left", va="center")
        for k in range(6)
    ]

    overview_kf_idx = result.summary.peak_mesh_frame
    dual_kf_idx = result.summary.dual_alert_frame
    overview_kf_path = output_path.parent / "grid_preview_overview.png"
    alerts_kf_path = output_path.parent / "grid_preview_alerts.png"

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

            if "ALERT" in fr.phase_label:
                phase_color = RED_CRIT
            elif "BRAKING" in fr.phase_label or "YIELD" in fr.phase_label:
                phase_color = AMBER_WARN
            else:
                phase_color = CYAN_LOS
            txt_phase_badge.set_text(fr.phase_label)
            txt_phase_badge.get_bbox_patch().set_edgecolor(phase_color)

            txt_footer.set_text(
                f"C++17 v2v_sim.dll  |  865 MHz GFSK 200 kbps  |  TX +22 dBm  |  Zero Heap: {fr.total_heap} B  |  "
                f"Peak Steps 1-7: {fr.peak_steps1_7_us:.1f} us  |  RX: {fr.total_rx}  |  ShdwDrops: {fr.total_shadowed_drops}  |  "
                f"ECDSA: {fr.total_ecdsa}  |  Alerts: {fr.total_alerts}"
            )

            # Trails & vehicles (hide completely when outside [-112, 112] x [-90, 90])
            in_map_flags = []
            for i in range(num_cars):
                x, y, vx, vy, heading, speed_kmh, _ = fr.poses[i]
                visible = _in_map(x, y)
                in_map_flags.append(visible)

                vis_pts = [(tx, ty) for (tx, ty) in fr.trails[i] if _in_map(tx, ty)]
                if len(vis_pts) >= 2:
                    txs, tys = zip(*vis_pts)
                    trail_lines[i].set_data(txs, tys)
                    trail_lines[i].set_visible(True)
                else:
                    trail_lines[i].set_data([], [])
                    trail_lines[i].set_visible(False)

                car_patches[i].set_visible(visible)
                windshield_patches[i].set_visible(visible)
                car_arrows[i].set_visible(visible)
                car_labels[i].set_visible(visible)

                if visible:
                    tf = Affine2D().rotate(heading).translate(x, y) + ax_map.transData
                    car_patches[i].set_transform(tf)
                    windshield_patches[i].set_transform(tf)
                    speed = math.hypot(vx, vy)
                    if speed > 0.3:
                        arrow_len = 3.8 + 0.45 * speed
                        car_arrows[i].set_data(
                            [x, x + arrow_len * math.cos(heading)],
                            [y, y + arrow_len * math.sin(heading)],
                        )
                    else:
                        car_arrows[i].set_data([], [])

                    lx = max(MAP_X_MIN + 10.0, min(MAP_X_MAX - 10.0, x + LABEL_OFFSETS[i][0]))
                    ly = max(MAP_Y_MIN + 5.0, min(MAP_Y_MAX - 5.0, y + LABEL_OFFSETS[i][1]))
                    car_labels[i].set_position((lx, ly))
                    car_labels[i].set_text(f"{CAR_LABELS[i]} · {speed_kmh:.0f} km/h")

            # RF broadcast pulse rings
            pulses = fr.pulses[-max_pulses:]
            for idx_p, circle in enumerate(pulse_circles):
                if idx_p < len(pulses):
                    p = pulses[idx_p]
                    age = max(0.0, t_s - p.t_start_s)
                    frac = min(1.0, age / 0.45)
                    radius = 4.0 + frac * 50.0
                    circle.center = (p.x, p.y)
                    circle.set_radius(radius)
                    circle.set_edgecolor(CAR_COLORS[p.car_idx])
                    circle.set_alpha(0.32 * (1.0 - frac))
                    circle.set_linewidth(1.4 - 0.7 * frac)
                else:
                    circle.set_alpha(0.0)

            # Pair link lines & active conflicts
            active_conflicts: list[tuple[int, int, str, LinkSnapshot, bool]] = []
            pulse_wave = 0.65 + 0.35 * math.sin(2.0 * math.pi * 3.5 * t_s)

            for a in range(num_cars):
                for b in range(a + 1, num_cars):
                    l_ab = fr.links[a][b]
                    l_ba = fr.links[b][a]
                    ln = pair_lines[(a, b)]
                    casing = ecdsa_casings[(a, b)]

                    if not (in_map_flags[a] and in_map_flags[b]):
                        casing.set_alpha(0.0)
                        ln.set_alpha(0.0)
                        continue

                    xa, ya = fr.poses[a][0], fr.poses[a][1]
                    xb, yb = fr.poses[b][0], fr.poses[b][1]

                    any_alert = l_ab.alert_active or l_ba.alert_active
                    any_verified = l_ab.ecdsa_verified or l_ba.ecdsa_verified
                    any_active = l_ab.rx_active or l_ba.rx_active
                    max_blk = max(
                        l_ab.n_blocks if l_ab.rx_active else 0,
                        l_ba.n_blocks if l_ba.rx_active else 0,
                    )

                    if any_alert:
                        cand = l_ab if (l_ab.alert_active and (l_ab.alert_level >= l_ba.alert_level)) else l_ba
                        clr = RED_CRIT if cand.alert_level >= 3 else AMBER_WARN
                        is_nlos_now = max(l_ab.n_blocks, l_ba.n_blocks, l_ab.inst_n_blocks, l_ba.inst_n_blocks) >= 1
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(clr)
                        ln.set_linestyle("-")
                        ln.set_linewidth(2.8 + 0.4 * pulse_wave)
                        ln.set_alpha(0.92 + 0.08 * pulse_wave)
                        ln.set_zorder(11)
                        if any_verified:
                            casing.set_data([xa, xb], [ya, yb])
                            casing.set_alpha(0.60)
                            casing.set_linewidth(6.2)
                        else:
                            casing.set_alpha(0.0)
                        int_lbl = "I1" if (a, b) == CONFLICT_I1 else ("I4" if (a, b) == CONFLICT_I4 else "INT")
                        active_conflicts.append((a, b, int_lbl, cand, is_nlos_now))
                    elif any_verified and any_active:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(EMERALD_ECDSA)
                        ln.set_linestyle(":" if max_blk >= 2 else ("--" if max_blk == 1 else "-"))
                        ln.set_linewidth(2.0)
                        ln.set_alpha(0.80)
                        ln.set_zorder(10)
                    elif any_active and max_blk >= 2:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(MAGENTA_2BLK)
                        ln.set_linestyle(":")
                        ln.set_linewidth(1.7)
                        ln.set_alpha(0.68)
                        ln.set_zorder(9)
                    elif any_active and max_blk == 1:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(VIOLET_NLOS)
                        ln.set_linestyle("--")
                        ln.set_linewidth(1.5)
                        ln.set_alpha(0.65)
                        ln.set_zorder(9)
                    elif any_active:
                        casing.set_alpha(0.0)
                        ln.set_data([xa, xb], [ya, yb])
                        ln.set_color(CYAN_LOS)
                        ln.set_linestyle("-")
                        ln.set_linewidth(1.15)
                        ln.set_alpha(0.40)
                        ln.set_zorder(8)
                    else:
                        casing.set_alpha(0.0)
                        ln.set_alpha(0.0)

            # Prioritize I1 & I4 conflicts for up to 2 CPA markers and B5 conflict card
            active_conflicts.sort(
                key=lambda item: (
                    0 if (item[0], item[1]) == CONFLICT_I1 else (1 if (item[0], item[1]) == CONFLICT_I4 else 2),
                    -item[3].alert_level,
                    item[3].tcpa_s,
                )
            )
            shown_conflicts = active_conflicts[:2]

            for slot_idx in range(2):
                p1_line, p2_line, mk = cpa_artists[slot_idx]
                if slot_idx < len(shown_conflicts):
                    a, b, _, cand, _ = shown_conflicts[slot_idx]
                    xa, ya, vxa, vya = fr.poses[a][:4]
                    xb, yb, vxb, vyb = fr.poses[b][:4]
                    tcpa_kin, _, pt1, pt2 = _compute_cpa(xa, ya, vxa, vya, xb, yb, vxb, vyb)
                    mid_cpa = ((pt1[0] + pt2[0]) * 0.5, (pt1[1] + pt2[1]) * 0.5)
                    clr = RED_CRIT if cand.alert_level >= 3 else AMBER_WARN
                    if tcpa_kin > 0.08 and _in_map(mid_cpa[0], mid_cpa[1]):
                        p1_line.set_data([xa, mid_cpa[0]], [ya, mid_cpa[1]])
                        p1_line.set_color(clr)
                        p1_line.set_alpha(0.80)
                        p2_line.set_data([xb, mid_cpa[0]], [yb, mid_cpa[1]])
                        p2_line.set_color(clr)
                        p2_line.set_alpha(0.80)
                        mk.set_data([mid_cpa[0]], [mid_cpa[1]])
                        mk.set_color(RED_CRIT)
                        mk.set_alpha(0.95)
                    else:
                        p1_line.set_alpha(0.0)
                        p2_line.set_alpha(0.0)
                        mk.set_alpha(0.0)
                else:
                    p1_line.set_alpha(0.0)
                    p2_line.set_alpha(0.0)
                    mk.set_alpha(0.0)

            if shown_conflicts:
                txt_b5_static.set_visible(False)
                card_blocks = []
                max_lvl = 0
                for a, b, int_lbl, cand, is_nlos_now in shown_conflicts:
                    max_lvl = max(max_lvl, cand.alert_level)
                    lvl_name = ALERT_LEVEL_NAMES.get(cand.alert_level, "ALERT")
                    l_ab = fr.links[a][b]
                    l_ba = fr.links[b][a]
                    best_link = l_ab if l_ab.rx_power_dbm >= l_ba.rx_power_dbm else l_ba
                    pwr = best_link.rx_power_dbm
                    n_blk = best_link.n_blocks
                    link_txt = f"NLOS {n_blk}blk" if n_blk >= 1 else "LOS"
                    ecdsa_ok = l_ab.ecdsa_verified or l_ba.ecdsa_verified
                    card_blocks.append(
                        f" [!] {int_lbl} {lvl_name}: {CAR_LABELS[a]} <-> {CAR_LABELS[b]} \n"
                        f"   TCPA:{cand.tcpa_s:4.2f}s  DCPA:{cand.dcpa_m:4.2f}m \n"
                        f"   {link_txt} ({pwr:.0f} dBm)  ECDSA:{'OK' if ecdsa_ok else 'PEND'} "
                    )
                txt_conflict_card.set_text("\n------------------------\n".join(card_blocks))
                card_bg = "#2b1114" if max_lvl >= 3 else "#2a1c0b"
                card_edge = RED_CRIT if max_lvl >= 3 else AMBER_WARN
                txt_conflict_card.get_bbox_patch().set_facecolor(card_bg)
                txt_conflict_card.get_bbox_patch().set_edgecolor(card_edge)
                txt_conflict_card.set_visible(True)
            else:
                txt_conflict_card.set_visible(False)
                txt_b5_static.set_visible(True)

            # Update 6x6 matrix (precedence: SELF > CRIT > WARN > ECDSA > 2BLK > NLOS > LOS > SHDW > -)
            txt_matrix_count.set_text(f"{fr.active_directed_links} / {max_links} LINKS")
            cnt_color = EMERALD_ECDSA if fr.active_directed_links >= max_links else CYAN_LOS
            txt_matrix_count.set_color(cnt_color)
            txt_matrix_count.get_bbox_patch().set_edgecolor(cnt_color)
            txt_matrix_count.get_bbox_patch().set_facecolor("#103224" if fr.active_directed_links >= max_links else "#0c2d48")
            txt_matrix_sub.set_text(f"ECDSA: {fr.verified_directed_links}  ·  SHDW: {fr.shadowed_links_now}")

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
                    if cell.alert_active and cell.alert_level >= 3:
                        rect.set_facecolor("#7f1d1d")
                        rect.set_edgecolor(RED_CRIT)
                        mt.set_text(f"CRIT\n{cell.tcpa_s:.1f}s")
                        mt.set_color("#ffffff")
                    elif cell.alert_active:
                        rect.set_facecolor("#78350f")
                        rect.set_edgecolor(AMBER_WARN)
                        mt.set_text(f"WARN\n{cell.tcpa_s:.1f}s")
                        mt.set_color("#ffffff")
                    elif cell.ecdsa_verified:
                        rect.set_facecolor("#123c2d")
                        rect.set_edgecolor(EMERALD_ECDSA)
                        sub = "2BLK" if cell.n_blocks >= 2 else ("NLOS" if cell.n_blocks == 1 else "OK")
                        mt.set_text(f"ECDSA\n{sub}")
                        mt.set_color("#d1fae5")
                    elif cell.rx_active and cell.n_blocks >= 2:
                        rect.set_facecolor("#701a75")
                        rect.set_edgecolor(MAGENTA_2BLK)
                        mt.set_text(f"2BLK\n{cell.rx_power_dbm:.0f}")
                        mt.set_color("#fae8ff")
                    elif cell.rx_active and cell.n_blocks == 1:
                        rect.set_facecolor("#311b57")
                        rect.set_edgecolor(VIOLET_NLOS)
                        mt.set_text(f"NLOS\n{cell.rx_power_dbm:.0f}")
                        mt.set_color("#e9d5ff")
                    elif cell.rx_active:
                        rect.set_facecolor("#0c3d59")
                        rect.set_edgecolor(CYAN_LOS)
                        mt.set_text(f"LOS\n{cell.rx_power_dbm:.0f}")
                        mt.set_color("#bae6fd")
                    elif cell.inst_rx_power_dbm < RX_SENSITIVITY_DBM:
                        rect.set_facecolor(SHDW_BG)
                        rect.set_edgecolor(SHDW_EDGE)
                        mt.set_text(f"SHDW\n{cell.inst_n_blocks}blk")
                        mt.set_color("#fecdd3")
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
                row_txts[2].set_text(f"{cs.n_active}/5")
                row_txts[2].set_color(
                    EMERALD_ECDSA if cs.n_active == 5 else (AMBER_WARN if cs.n_active <= 3 else CYAN_LOS)
                )
                row_txts[3].set_text(str(cs.rx_total))
                row_txts[4].set_text(str(cs.ecdsa_calls))
                row_txts[4].set_color(EMERALD_ECDSA if cs.ecdsa_calls > 0 else TEXT_MUTED)
                row_txts[5].set_text(f"{cs.cbr * 100.0:4.1f}")
                row_txts[6].set_text(cs.status)
                if cs.status == "ALERT":
                    row_txts[6].set_color(RED_CRIT)
                elif cs.status in ("BRAKE", "YIELD"):
                    row_txts[6].set_color(AMBER_WARN)
                elif cs.status == "5/5 OK":
                    row_txts[6].set_color(EMERALD_ECDSA)
                else:
                    row_txts[6].set_color(CYAN_LOS)

            # Update event log (last 6 events, full short tags, >= 56 char line limit)
            tail = fr.events[-6:]
            for k in range(6):
                if k < len(tail):
                    ev = tail[k]
                    msg = ev.message if len(ev.message) <= 58 else ev.message[:55] + "..."
                    log_texts[k].set_text(f"{ev.t_s:5.2f}s [{ev.tag:<5}] {msg}")
                    if ev.tag == "ALERT":
                        ev_color = "#ff6b6b" if "CRITICAL" in ev.message else "#fbbf24"
                    else:
                        ev_color = EVENT_TAG_COLORS.get(ev.tag, TEXT_PRIMARY)
                    log_texts[k].set_color(ev_color)
                else:
                    log_texts[k].set_text("")

            fig.canvas.draw()
            rgba = np.asarray(fig.canvas.buffer_rgba())
            writer.append_data(rgba[:, :, :3].copy())

            if save_keyframes:
                if overview_kf_idx is not None and f_idx == overview_kf_idx:
                    fig.savefig(str(overview_kf_path), dpi=100, facecolor=BG_DARK)
                if dual_kf_idx is not None and f_idx == dual_kf_idx:
                    fig.savefig(str(alerts_kf_path), dpi=100, facecolor=BG_DARK)
    finally:
        writer.close()
        plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="2x2 urban grid (4 intersections, 6 cars) V2V MP4 exporter")
    parser.add_argument("--output", type=str, default="sim/output/v2v_4intersection_grid.mp4")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--save-keyframes", action="store_true")
    args = parser.parse_args()

    result = run_instrumented_grid_sim(seed=args.seed, fps=args.fps)
    out_path = Path(args.output)
    render_grid_video(result, out_path, fps=args.fps, save_keyframes=args.save_keyframes)

    s = result.summary
    print(f"MP4 written: {out_path} ({len(result.frames)} frames @ {args.fps} fps)")
    print(
        f"Clearance: min OBB={s.min_obb_clearance_m:.2f}m ({s.min_obb_pair[0]}-{s.min_obb_pair[1]} @ {s.min_obb_t_s:.2f}s) | "
        f"perp={ {k: round(v, 2) for k, v in s.perp_clearances_m.items()} }"
    )
    print(
        f"Mutual V2V: peak_links={s.peak_directed_links}/30 | peak_n_active={s.peak_n_active_per_car} | "
        f"tx_pwr={s.observed_tx_powers} dBm | rx={s.total_rx_packets} | shadowed_drops={s.shadowed_drops} | heap={s.total_heap_allocs}"
    )
    for cm in (s.i1_conflict, s.i4_conflict):
        print(
            f"Conflict {cm.label}: triggered={cm.alert_triggered} verified={cm.verified} "
            f"first_t={cm.first_alert_t_s} max_lvl={cm.max_level} min_tcpa={cm.min_tcpa_s} min_dcpa={cm.min_dcpa_m}"
        )
    print(
        f"Keyframes: overview_frame={s.peak_mesh_frame} (t={s.peak_mesh_t_s}) | "
        f"dual_alert_frame={s.dual_alert_frame} | ecdsa_calls={s.total_ecdsa_calls} | "
        f"alerts={s.total_alerts} | peak_steps1_7_us={s.peak_steps1_7_us:.2f}"
    )


if __name__ == "__main__":
    main()
