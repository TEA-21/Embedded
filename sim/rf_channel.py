import math
from dataclasses import dataclass


PACKET_AIRTIME_MS = 5.5
RX_SENSITIVITY_DBM = -105.0
SIR_CAPTURE_DB = 6.0


@dataclass(frozen=True)
class CornerObstacle:
    """Axis-aligned concrete corner obstacle occupying x <= x_max and y <= y_max."""
    x_max: float
    y_max: float
    diffraction_loss_db: float = 22.0


def _segment_intersects_corner(x1: float, y1: float, x2: float, y2: float, obs: CornerObstacle) -> bool:
    # Sample segment parametrically to detect intersection with x <= x_max and y <= y_max
    if (x1 <= obs.x_max and y1 <= obs.y_max) or (x2 <= obs.x_max and y2 <= obs.y_max):
        return True
    dx = x2 - x1
    dy = y2 - y1
    for i in range(1, 20):
        t = i / 20.0
        px = x1 + t * dx
        py = y1 + t * dy
        if px <= obs.x_max and py <= obs.y_max:
            return True
    return False


def compute_rx_power_dbm(
    tx_pos: tuple[float, float, float],
    rx_pos: tuple[float, float, float],
    tx_power_dbm: float,
    obstacles: list[CornerObstacle],
) -> float:
    dx = rx_pos[0] - tx_pos[0]
    dy = rx_pos[1] - tx_pos[1]
    dz = rx_pos[2] - tx_pos[2]
    d = max(1.0, math.sqrt(dx * dx + dy * dy + dz * dz))
    fspl = 31.2 + 20.0 * math.log10(d)
    diff_loss = 0.0
    for obs in obstacles:
        if _segment_intersects_corner(tx_pos[0], tx_pos[1], rx_pos[0], rx_pos[1], obs):
            diff_loss += obs.diffraction_loss_db
    return tx_power_dbm - fspl - diff_loss


@dataclass
class PendingTransmission:
    tx_idx: int
    rx_idx: int
    tx_start_ms: float
    rx_end_ms: float
    rx_power_dbm: float
    raw_bytes: bytes
    is_attack: bool = False


def resolve_rx_collisions(transmissions: list[PendingTransmission]) -> list[PendingTransmission]:
    """Drops frames below sensitivity or colliding with SIR < 6 dB at the same receiver."""
    by_rx: dict[int, list[PendingTransmission]] = {}
    for tr in transmissions:
        if tr.rx_power_dbm >= RX_SENSITIVITY_DBM:
            by_rx.setdefault(tr.rx_idx, []).append(tr)

    survivors: list[PendingTransmission] = []
    for _, frames in by_rx.items():
        for i, f in enumerate(frames):
            max_interferer = -999.0
            for j, other in enumerate(frames):
                if i == j:
                    continue
                if f.tx_start_ms < other.rx_end_ms and other.tx_start_ms < f.rx_end_ms:
                    if other.rx_power_dbm > max_interferer:
                        max_interferer = other.rx_power_dbm
            if max_interferer < -900.0 or (f.rx_power_dbm - max_interferer) >= SIR_CAPTURE_DB:
                survivors.append(f)
    return survivors
