import math
import numpy as np

from sim.bridge import V2VSimConfig
from sim.rf_channel import CornerObstacle
from sim.world import AttackInjection, KinematicState, ScenarioSpec, pack_raw_packet


def make_s1(seed: int) -> ScenarioSpec:
    rng = np.random.default_rng(seed)
    diff_loss = float(rng.uniform(15.0, 30.0))

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-55.0 + 11.11 * t, y=0.0, z=0.0, vx=11.11, vy=0.0, vz=0.0)
        return KinematicState(x=0.0, y=-55.0 + 11.11 * t, z=0.0, vx=0.0, vy=11.11, vz=0.0)

    return ScenarioSpec(
        name="S1",
        duration_s=10.0,
        is_collision=True,
        t_impact_s=4.95,
        num_nodes=2,
        pseudonym_ids=[101, 102],
        state_fn=state_fn,
        obstacles=[CornerObstacle(x_max=-5.0, y_max=-5.0, diffraction_loss_db=diff_loss)],
    )


def make_s2(seed: int) -> ScenarioSpec:
    _ = seed

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-150.0 + 22.22 * t, y=0.0, z=0.0, vx=22.22, vy=0.0, vz=0.0)
        return KinematicState(x=150.0 - 22.22 * t, y=0.0, z=0.0, vx=-22.22, vy=0.0, vz=0.0)

    return ScenarioSpec(
        name="S2",
        duration_s=8.0,
        is_collision=True,
        t_impact_s=6.75,
        num_nodes=2,
        pseudonym_ids=[201, 202],
        state_fn=state_fn,
    )


def make_s3(seed: int) -> ScenarioSpec:
    _ = seed

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-40.0 + 20.0 * t, y=0.0, z=0.0, vx=20.0, vy=0.0, vz=0.0)
        return KinematicState(x=0.0 + 14.0 * t, y=3.2, z=0.0, vx=14.0, vy=0.0, vz=0.0)

    return ScenarioSpec(
        name="S3",
        duration_s=12.0,
        is_collision=False,
        t_impact_s=None,
        num_nodes=2,
        pseudonym_ids=[301, 302],
        state_fn=state_fn,
        gnss_sigma_m=2.5,
    )


def make_s4(seed: int) -> ScenarioSpec:
    _ = seed

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=71.4 - 10.0 * t, y=20.0, z=0.0, vx=-10.0, vy=0.0, vz=0.0)
        if t <= 2.0:
            return KinematicState(x=-20.0 + 10.0 * t, y=0.0, z=0.0, vx=10.0, vy=0.0, vz=0.0, yaw_rate=0.0)
        dt_turn = t - 2.0
        theta = 0.5 * dt_turn
        return KinematicState(
            x=20.0 * math.sin(theta),
            y=20.0 * (1.0 - math.cos(theta)),
            z=0.0,
            vx=10.0 * math.cos(theta),
            vy=10.0 * math.sin(theta),
            vz=0.0,
            yaw_rate=0.5,
        )

    return ScenarioSpec(
        name="S4",
        duration_s=10.0,
        is_collision=True,
        t_impact_s=5.14,
        num_nodes=2,
        pseudonym_ids=[401, 402],
        state_fn=state_fn,
    )


def make_s5(seed: int) -> ScenarioSpec:
    _ = seed

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-50.0 + 10.0 * t, y=0.0, z=0.0, vx=10.0, vy=0.0, vz=0.0)
        return KinematicState(x=0.0, y=-50.0 + 10.0 * t, z=15.0, vx=0.0, vy=10.0, vz=0.0)

    return ScenarioSpec(
        name="S5",
        duration_s=10.0,
        is_collision=False,
        t_impact_s=None,
        num_nodes=2,
        pseudonym_ids=[501, 502],
        state_fn=state_fn,
    )


def make_s6(seed: int, is_collision: bool) -> ScenarioSpec:
    _ = seed
    z_b = 54.0 if is_collision else 65.0

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-60.0 + 15.0 * t, y=0.0, z=50.0, vx=15.0, vy=0.0, vz=0.0)
        return KinematicState(x=0.0, y=-60.0 + 15.0 * t, z=z_b, vx=0.0, vy=15.0, vz=0.0)

    def cfg_override(cfg: V2VSimConfig) -> None:
        cfg.drone_3d_mode = 1
        cfg.a_max_mps2 = 25.0

    return ScenarioSpec(
        name="S6_col" if is_collision else "S6_safe",
        duration_s=10.0,
        is_collision=is_collision,
        t_impact_s=4.00 if is_collision else None,
        num_nodes=2,
        pseudonym_ids=[601, 602],
        state_fn=state_fn,
        cfg_override=cfg_override,
    )


def make_s7(seed: int) -> ScenarioSpec:
    _ = seed

    def state_fn(idx: int, t: float) -> KinematicState:
        lane = idx // 5
        slot = idx % 5
        return KinematicState(
            x=slot * 25.0 + 16.0 * t,
            y=lane * 8.0,
            z=0.0,
            vx=16.0,
            vy=0.0,
            vz=0.0,
        )

    return ScenarioSpec(
        name="S7",
        duration_s=10.0,
        is_collision=False,
        t_impact_s=None,
        num_nodes=20,
        pseudonym_ids=[700 + i for i in range(20)],
        state_fn=state_fn,
    )


def make_s8(seed: int) -> ScenarioSpec:
    _ = seed
    t0_ms = 10000

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-50.0 + 12.0 * t, y=0.0, z=0.0, vx=12.0, vy=0.0, vz=0.0)
        # Peer approaches until t=1.6s, then smoothly diverges to y=12m
        if t <= 1.6:
            return KinematicState(x=40.0 - 12.0 * t, y=0.0, z=0.0, vx=-12.0, vy=0.0, vz=0.0)
        dt = t - 1.6
        y = min(12.0, 6.0 * dt)
        vy = 6.0 if dt < 2.0 else 0.0
        return KinematicState(x=40.0 - 12.0 * t, y=y, z=0.0, vx=-12.0, vy=vy, vz=0.0)

    attacks: list[AttackInjection] = []
    # 200 tagged attack packets across t=1.5..9.5s (every 40ms) across 5 vectors
    for k in range(200):
        t_ms = 1500.0 + k * 40.0
        t_s = t_ms * 0.001
        ego_x = -50.0 + 12.0 * t_s
        vec = k % 5
        ts_pkt = t0_ms + int(round(t_ms))
        if vec == 0:
            # (a) unsigned threatening packet
            raw = pack_raw_packet(
                pseudonym_id=8888,
                seq_num=k,
                timestamp_ms=ts_pkt,
                x_m=ego_x + 25.0,
                y_m=0.0,
                z_m=0.0,
                vx_mps=-15.0,
                vy_mps=0.0,
                sign=False,
            )
        elif vec == 1:
            # (b) stale replay (dt > 500 ms)
            raw = pack_raw_packet(
                pseudonym_id=802,
                seq_num=0,
                timestamp_ms=ts_pkt - 800,
                x_m=ego_x + 20.0,
                y_m=0.0,
                z_m=0.0,
                vx_mps=-12.0,
                vy_mps=0.0,
                sign=True,
            )
        elif vec == 2:
            # (c) valid-signed teleporting ghost using peer_id=802
            raw = pack_raw_packet(
                pseudonym_id=802,
                seq_num=500 + k,
                timestamp_ms=ts_pkt,
                x_m=ego_x + 150.0,
                y_m=0.0,
                z_m=0.0,
                vx_mps=-25.0,
                vy_mps=0.0,
                sign=True,
            )
        elif vec == 3:
            # (d) GNSS spoofing flag
            raw = pack_raw_packet(
                pseudonym_id=802,
                seq_num=900 + k,
                timestamp_ms=ts_pkt,
                x_m=ego_x + 20.0,
                y_m=0.0,
                z_m=0.0,
                vx_mps=-12.0,
                vy_mps=0.0,
                status_flags=0x01,
                sign=True,
            )
        else:
            # (e) forged signature flood
            raw = bytearray(
                pack_raw_packet(
                    pseudonym_id=802,
                    seq_num=1200 + k,
                    timestamp_ms=ts_pkt,
                    x_m=ego_x + 22.0,
                    y_m=0.0,
                    z_m=0.0,
                    vx_mps=-15.0,
                    vy_mps=0.0,
                    sign=True,
                )
            )
            raw[40] ^= 0xFF
            raw = bytes(raw)

        attacks.append(AttackInjection(time_ms=t_ms, rx_idx=0, raw_bytes=raw))

    return ScenarioSpec(
        name="S8",
        duration_s=10.0,
        is_collision=False,
        t_impact_s=None,
        num_nodes=2,
        pseudonym_ids=[801, 802],
        state_fn=state_fn,
        attacks=attacks,
        verify_peer_id=802,
    )


def make_s9_50car(seed: int) -> ScenarioSpec:
    _ = seed
    lanes = (-36.0, -26.0, -16.0, 16.0, 26.0, 36.0)

    def state_fn(idx: int, t: float) -> KinematicState:
        if idx == 0:
            return KinematicState(x=-90.0 + 15.0 * t, y=0.0, z=0.0, vx=15.0, vy=0.0, vz=0.0)
        if idx == 1:
            return KinematicState(x=90.0 - 15.0 * t, y=0.0, z=0.0, vx=-15.0, vy=0.0, vz=0.0)
        lane = (idx - 2) // 8
        slot = (idx - 2) % 8
        return KinematicState(
            x=-140.0 + slot * 40.0 + 15.0 * t,
            y=lanes[lane],
            z=0.0,
            vx=15.0,
            vy=0.0,
            vz=0.0,
        )

    return ScenarioSpec(
        name="S9_50car",
        duration_s=10.0,
        is_collision=True,
        t_impact_s=6.0,
        num_nodes=50,
        pseudonym_ids=[900 + i for i in range(50)],
        state_fn=state_fn,
        stagger_gnss_max_ms=1500.0,
    )


def make_s10_100car(seed: int) -> ScenarioSpec:
    _ = seed

    def state_fn(idx: int, t: float) -> KinematicState:
        row = idx // 10
        col = idx % 10
        return KinematicState(
            x=10.0 + col * 20.0 + 1.0 * t,
            y=10.0 + row * 12.0,
            z=0.0,
            vx=1.0,
            vy=0.0,
            vz=0.0,
        )

    return ScenarioSpec(
        name="S10_100car",
        duration_s=5.0,
        is_collision=False,
        t_impact_s=None,
        num_nodes=100,
        pseudonym_ids=[1000 + i for i in range(100)],
        state_fn=state_fn,
        obstacles=[CornerObstacle(x_max=-12.0, y_max=-12.0, diffraction_loss_db=22.0)],
        stagger_gnss_max_ms=2000.0,
    )
