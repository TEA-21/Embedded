import argparse
import glob
import math
import os
import shutil
import socket
import struct
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.rf_channel import (
    CornerObstacle,
    PACKET_AIRTIME_MS,
    PendingTransmission,
    compute_rx_power_dbm,
    resolve_rx_collisions,
)

MSG_INIT = 0x00
MSG_READY = 0x01
MSG_REG_PEER = 0x02
MSG_STEP = 0x03
MSG_RX_FRAME = 0x04
MSG_TX_FRAME = 0x05
MSG_ALERT = 0x06
MSG_STATS_REQ = 0x07
MSG_STATS_RESP = 0x08
MSG_ACK = 0x09

BASE_LAT_E7 = 129716000
BASE_LON_E7 = 775946000
BASE_ALT_CM = 92000
EARTH_RADIUS_M = 6371000.0


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(msg_type: int, payload: bytes) -> bytes:
    body = f"{msg_type:02X}{len(payload):04X}{payload.hex().upper()}".encode("ascii")
    crc = crc16_ccitt(body)
    return b"V2V>" + body + f"*{crc:04X}\n".encode("ascii")


def decode_frame(line: str) -> tuple[int, bytes] | None:
    if not line.startswith("V2V>") or len(line) < 15:
        return None
    star = line.rfind("*")
    if star < 10 or len(line) - star != 5:
        return None
    body = line[4:star].encode("ascii")
    rx_crc = int(line[star + 1 :], 16)
    if crc16_ccitt(body) != rx_crc:
        raise ValueError(f"CRC mismatch in line: {line}")
    msg_type = int(line[4:6], 16)
    plen = int(line[6:10], 16)
    payload = bytes.fromhex(line[10:star])
    if len(payload) != plen:
        raise ValueError(f"Length mismatch: expected {plen}, got {len(payload)}")
    return msg_type, payload


def enu_to_wgs84(x_m: float, y_m: float, z_m: float) -> tuple[int, int, int]:
    lat0_rad = math.radians(BASE_LAT_E7 * 1e-7)
    dlat_deg = math.degrees(y_m / EARTH_RADIUS_M)
    dlon_deg = math.degrees(x_m / (EARTH_RADIUS_M * math.cos(lat0_rad)))
    lat_e7 = BASE_LAT_E7 + int(round(dlat_deg * 1e7))
    lon_e7 = BASE_LON_E7 + int(round(dlon_deg * 1e7))
    alt_cm = BASE_ALT_CM + int(round(z_m * 100.0))
    return lat_e7, lon_e7, alt_cm


def find_qemu_binary(override: str | None) -> str:
    if override:
        if os.path.isfile(override):
            return override
        raise FileNotFoundError(f"QEMU binary not found: {override}")
    in_path = shutil.which("qemu-system-xtensa")
    if in_path:
        return in_path
    candidates = []
    tools_root = os.environ.get("IDF_TOOLS_PATH", r"D:\tools\espressif")
    pattern = os.path.join(tools_root, "tools", "qemu-xtensa", "*", "qemu", "bin", "qemu-system-xtensa*")
    candidates.extend(glob.glob(pattern))
    for c in candidates:
        if os.path.isfile(c):
            return c
    raise FileNotFoundError("Could not locate qemu-system-xtensa; pass --qemu <path>")


def pick_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


@dataclass
class NodeStats:
    ecdsa_calls: int
    alerts_count: int
    cbr: float
    n_active: int
    free_heap: int


@dataclass
class AlertEvent:
    level: int
    peer_id: int
    tcpa_s: float
    dcpa_m: float


class QemuNodeClient:
    def __init__(self, name: str, qemu_bin: str, flash_path: Path, timeout_s: float = 20.0):
        self.name = name
        self.port = pick_free_port()
        self.timeout_s = timeout_s
        cmd = [
            qemu_bin,
            "-nographic",
            "-machine",
            "esp32s3",
            "-drive",
            f"file={flash_path},if=mtd,format=raw",
            "-serial",
            f"tcp:127.0.0.1:{self.port},server",
            "-monitor",
            "none",
        ]
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        self.sock: socket.socket | None = None
        self._buf = bytearray()
        self._connect_and_wait_boot()

    def _connect_and_wait_boot(self) -> None:
        deadline = time.monotonic() + self.timeout_s
        last_err: Exception | None = None
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                err = self.proc.stderr.read().decode("utf-8", errors="replace") if self.proc.stderr else ""
                raise RuntimeError(f"{self.name} QEMU exited early ({self.proc.returncode}): {err}")
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=1.0)
                s.settimeout(self.timeout_s)
                self.sock = s
                break
            except OSError as e:
                last_err = e
                time.sleep(0.05)
        if self.sock is None:
            raise TimeoutError(f"{self.name} failed to connect on port {self.port}: {last_err}")

        # Wait for V2V_BRIDGE_BOOT banner while ignoring ESP-IDF boot logs
        while time.monotonic() < deadline:
            line = self._readline(deadline)
            if "V2V_BRIDGE_BOOT" in line:
                return
        raise TimeoutError(f"{self.name} timed out waiting for V2V_BRIDGE_BOOT")

    def _readline(self, deadline: float) -> str:
        assert self.sock is not None
        while True:
            nl = self._buf.find(b"\n")
            if nl >= 0:
                raw = bytes(self._buf[:nl])
                del self._buf[: nl + 1]
                return raw.decode("ascii", errors="replace").strip("\r")
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"{self.name} timed out reading serial line")
            self.sock.settimeout(rem)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError(f"{self.name} serial connection closed")
            self._buf.extend(chunk)

    def _send(self, msg_type: int, payload: bytes) -> None:
        assert self.sock is not None
        self.sock.sendall(encode_frame(msg_type, payload))

    def _recv_frame(self, deadline: float) -> tuple[int, bytes]:
        while True:
            line = self._readline(deadline)
            if not line.startswith("V2V>"):
                continue
            parsed = decode_frame(line)
            if parsed is not None:
                return parsed

    def init_node(self, node_id: int) -> tuple[int, bytes]:
        self._send(MSG_INIT, struct.pack("<I", node_id))
        deadline = time.monotonic() + self.timeout_s
        mtype, payload = self._recv_frame(deadline)
        if mtype != MSG_READY or len(payload) != 69:
            raise RuntimeError(f"{self.name} expected READY, got type=0x{mtype:02X} len={len(payload)}")
        rid = struct.unpack_from("<I", payload, 0)[0]
        return rid, payload[4:69]

    def register_peer(self, peer_id: int, pubkey_65: bytes) -> None:
        self._send(MSG_REG_PEER, struct.pack("<I", peer_id) + pubkey_65)
        deadline = time.monotonic() + self.timeout_s
        mtype, payload = self._recv_frame(deadline)
        if mtype != MSG_ACK or payload != b"\x01":
            raise RuntimeError(f"{self.name} REG_PEER failed: type=0x{mtype:02X} payload={payload!r}")

    def step_sensors(
        self,
        now_ms: int,
        x_m: float,
        y_m: float,
        z_m: float,
        vx_mps: float,
        vy_mps: float,
    ) -> list[tuple[int, bytes]]:
        lat_e7, lon_e7, alt_cm = enu_to_wgs84(x_m, y_m, z_m)
        payload = struct.pack(
            "<Iiiii4h3h3B",
            now_ms,
            lat_e7,
            lon_e7,
            alt_cm,
            alt_cm,
            int(round(vx_mps * 100.0)),
            int(round(vy_mps * 100.0)),
            100,  # hdop_cm
            150,  # vdop_cm
            0,    # accel_long_cms2
            0,    # accel_z_cms2
            0,    # yaw_rate_mrads
            1,    # gnss_valid
            1,    # baro_valid
            0,    # status_flags
        )
        assert len(payload) == 37
        self._send(MSG_STEP, payload)
        deadline = time.monotonic() + self.timeout_s
        tx_frames: list[tuple[int, bytes]] = []
        while True:
            mtype, data = self._recv_frame(deadline)
            if mtype == MSG_TX_FRAME:
                assert len(data) == 109
                tx_power_dbm = struct.unpack_from("<b", data, 0)[0]
                tx_frames.append((tx_power_dbm, data[1:109]))
            elif mtype == MSG_ACK:
                if data != b"\x01":
                    raise RuntimeError(f"{self.name} STEP NACK")
                return tx_frames
            else:
                raise RuntimeError(f"{self.name} unexpected msg 0x{mtype:02X} during STEP")

    def on_rx(self, now_ms: int, frame_108: bytes) -> list[AlertEvent]:
        assert len(frame_108) == 108
        self._send(MSG_RX_FRAME, struct.pack("<I", now_ms) + frame_108)
        deadline = time.monotonic() + self.timeout_s
        alerts: list[AlertEvent] = []
        while True:
            mtype, data = self._recv_frame(deadline)
            if mtype == MSG_ALERT:
                assert len(data) == 13
                level, peer_id, tcpa_s, dcpa_m = struct.unpack("<BIff", data)
                alerts.append(AlertEvent(level=level, peer_id=peer_id, tcpa_s=tcpa_s, dcpa_m=dcpa_m))
            elif mtype == MSG_ACK:
                if data != b"\x01":
                    raise RuntimeError(f"{self.name} RX_FRAME NACK")
                return alerts
            else:
                raise RuntimeError(f"{self.name} unexpected msg 0x{mtype:02X} during RX_FRAME")

    def get_stats(self) -> NodeStats:
        self._send(MSG_STATS_REQ, b"")
        deadline = time.monotonic() + self.timeout_s
        mtype, data = self._recv_frame(deadline)
        if mtype != MSG_STATS_RESP or len(data) != 28:
            raise RuntimeError(f"{self.name} expected STATS_RESP, got 0x{mtype:02X} len={len(data)}")
        ecdsa_calls, alerts_count, cbr, n_active, free_heap = struct.unpack("<QQfII", data)
        return NodeStats(
            ecdsa_calls=ecdsa_calls,
            alerts_count=alerts_count,
            cbr=cbr,
            n_active=n_active,
            free_heap=free_heap,
        )

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=3.0)


def route_tick(
    nodes: list[QemuNodeClient],
    positions: list[tuple[float, float, float]],
    velocities: list[tuple[float, float]],
    now_ms: int,
    obstacles: list[CornerObstacle],
) -> tuple[int, list[list[AlertEvent]]]:
    pending: list[PendingTransmission] = []
    for tx_idx, node in enumerate(nodes):
        tx_frames = node.step_sensors(
            now_ms,
            positions[tx_idx][0],
            positions[tx_idx][1],
            positions[tx_idx][2],
            velocities[tx_idx][0],
            velocities[tx_idx][1],
        )
        for tx_power_dbm, frame_bytes in tx_frames:
            for rx_idx in range(len(nodes)):
                if rx_idx == tx_idx:
                    continue
                rx_power = compute_rx_power_dbm(
                    positions[tx_idx], positions[rx_idx], float(tx_power_dbm), obstacles
                )
                pending.append(
                    PendingTransmission(
                        tx_idx=tx_idx,
                        rx_idx=rx_idx,
                        tx_start_ms=float(now_ms),
                        rx_end_ms=float(now_ms) + PACKET_AIRTIME_MS,
                        rx_power_dbm=rx_power,
                        raw_bytes=frame_bytes,
                    )
                )

    survivors = resolve_rx_collisions(pending)
    alerts_by_node: list[list[AlertEvent]] = [[] for _ in nodes]
    rx_time_ms = now_ms + int(round(PACKET_AIRTIME_MS))
    for tr in survivors:
        alerts = nodes[tr.rx_idx].on_rx(rx_time_ms, tr.raw_bytes)
        alerts_by_node[tr.rx_idx].extend(alerts)
    return len(survivors), alerts_by_node


def main() -> int:
    parser = argparse.ArgumentParser(description="Dual-Node ESP32-S3 QEMU Virtual-RF Soak Test")
    parser.add_argument("--qemu", default=None, help="Path to qemu-system-xtensa binary")
    parser.add_argument(
        "--flash",
        default=str(ROOT / "firmware" / "build_virt" / "qemu_flash.bin"),
        help="Path to 4MB VIRT_BRIDGE merged flash image",
    )
    args = parser.parse_args()

    qemu_bin = find_qemu_binary(args.qemu)
    flash_path = Path(args.flash).resolve()
    if not flash_path.is_file():
        raise FileNotFoundError(f"Flash image not found: {flash_path}")

    print(f"INFO: qemu={qemu_bin}")
    print(f"INFO: flash={flash_path}")

    node_a: QemuNodeClient | None = None
    node_b: QemuNodeClient | None = None
    try:
        node_a = QemuNodeClient("NodeA", qemu_bin, flash_path)
        node_b = QemuNodeClient("NodeB", qemu_bin, flash_path)
        nodes = [node_a, node_b]

        id_a, pub_a = node_a.init_node(0x10000001)
        id_b, pub_b = node_b.init_node(0x20000002)
        assert id_a == 0x10000001 and id_b == 0x20000002
        node_a.register_peer(id_b, pub_b)
        node_b.register_peer(id_a, pub_a)
        print(f"PASS: dual-node INIT & P-256 pubkey cross-registration (A=0x{id_a:08X}, B=0x{id_b:08X})")

        stats_a_before = node_a.get_stats()
        stats_b_before = node_b.get_stats()
        print(
            f"INFO: initial free_heap A={stats_a_before.free_heap}, B={stats_b_before.free_heap}"
        )

        # Concrete corner obstacle positioned to verify RF channel diffraction path
        obstacles = [CornerObstacle(x_max=-5.0, y_max=-5.0, diffraction_loss_db=22.0)]

        # Phase A: Safe parallel pass (10 ticks @ 100 ms), 10 m lateral separation, same velocity
        phase_a_rx = 0
        phase_a_alerts = 0
        for tick in range(10):
            now_ms = 10000 + tick * 100
            x = -20.0 + tick * 1.6
            positions = [(x, 0.0, 0.0), (x, 10.0, 0.0)]
            velocities = [(16.0, 0.0), (16.0, 0.0)]
            rx_cnt, alerts = route_tick(nodes, positions, velocities, now_ms, obstacles)
            phase_a_rx += rx_cnt
            phase_a_alerts += len(alerts[0]) + len(alerts[1])

        stats_a_mid = node_a.get_stats()
        stats_b_mid = node_b.get_stats()
        assert phase_a_rx > 0, "Phase A expected RF frames exchanged"
        assert phase_a_alerts == 0, f"Phase A expected 0 alerts, got {phase_a_alerts}"
        assert stats_a_mid.ecdsa_calls == 0 and stats_b_mid.ecdsa_calls == 0, (
            f"Phase A expected 0 ECDSA calls, got A={stats_a_mid.ecdsa_calls} B={stats_b_mid.ecdsa_calls}"
        )
        print(
            f"PASS: Phase A safe parallel pass (rx_frames={phase_a_rx}, alerts=0, ecdsa_calls=0/0)"
        )

        # Phase B: Head-on closing collision (20 ticks @ 100 ms), starting 70 m apart at 30 m/s closing
        # 2.1 s gap after Phase A lets Phase A neighbor entries expire cleanly via 1500 ms TTL
        phase_b_rx = 0
        alerts_a: list[AlertEvent] = []
        alerts_b: list[AlertEvent] = []
        for tick in range(20):
            now_ms = 13000 + tick * 100
            dt_s = tick * 0.1
            pos_a = (-35.0 + 15.0 * dt_s, 0.0, 0.0)
            pos_b = (35.0 - 15.0 * dt_s, 0.0, 0.0)
            positions = [pos_a, pos_b]
            velocities = [(15.0, 0.0), (-15.0, 0.0)]
            rx_cnt, alerts = route_tick(nodes, positions, velocities, now_ms, obstacles)
            phase_b_rx += rx_cnt
            alerts_a.extend(alerts[0])
            alerts_b.extend(alerts[1])

        stats_a_after = node_a.get_stats()
        stats_b_after = node_b.get_stats()

        assert phase_b_rx > 0, "Phase B expected RF frames exchanged"
        assert len(alerts_a) >= 1 and len(alerts_b) >= 1, (
            f"Phase B expected alerts on both nodes, got A={len(alerts_a)} B={len(alerts_b)}"
        )
        assert any(0.0 < a.tcpa_s < 3.5 for a in alerts_a), f"NodeA invalid tcpa: {alerts_a}"
        assert any(0.0 < a.tcpa_s < 3.5 for a in alerts_b), f"NodeB invalid tcpa: {alerts_b}"
        assert stats_a_after.ecdsa_calls >= 1 and stats_b_after.ecdsa_calls >= 1, (
            f"Phase B expected real P-256 verify calls >= 1, got A={stats_a_after.ecdsa_calls} B={stats_b_after.ecdsa_calls}"
        )
        print(
            f"PASS: Phase B head-on collision (rx_frames={phase_b_rx}, "
            f"alerts A={len(alerts_a)} first_tcpa={alerts_a[0].tcpa_s:.2f}s, "
            f"B={len(alerts_b)} first_tcpa={alerts_b[0].tcpa_s:.2f}s, "
            f"ecdsa_calls A={stats_a_after.ecdsa_calls} B={stats_b_after.ecdsa_calls})"
        )

        heap_delta_a = stats_a_before.free_heap - stats_a_after.free_heap
        heap_delta_b = stats_b_before.free_heap - stats_b_after.free_heap
        assert heap_delta_a == 0 and heap_delta_b == 0, (
            f"Heap leak detected: delta_A={heap_delta_a}, delta_B={heap_delta_b}"
        )
        print(
            f"PASS: Heap invariant (delta_A={heap_delta_a}, delta_B={heap_delta_b}, "
            f"free_heap A={stats_a_after.free_heap}, B={stats_b_after.free_heap})"
        )
        print("=== QEMU_DUAL_NODE_SOAK_PASSED ===")
        return 0
    finally:
        if node_a is not None:
            node_a.close()
        if node_b is not None:
            node_b.close()


if __name__ == "__main__":
    raise SystemExit(main())
