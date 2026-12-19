import ctypes
import os
import shutil
import sys
from pathlib import Path


def _load_library() -> ctypes.CDLL:
    root = Path(__file__).resolve().parent.parent
    lib_name = "v2v_sim.dll" if sys.platform == "win32" else "v2v_sim.so"
    lib_path = root / "build" / lib_name
    if not lib_path.exists():
        raise FileNotFoundError(f"Shared library not found: {lib_path}")

    if sys.platform == "win32" and hasattr(os, "add_dll_directory"):
        gxx = shutil.which("g++")
        if gxx:
            mingw_bin = str(Path(gxx).resolve().parent)
            if os.path.isdir(mingw_bin):
                os.add_dll_directory(mingw_bin)
        os.add_dll_directory(str(lib_path.parent))

    return ctypes.CDLL(str(lib_path))


class V2VSimConfig(ctypes.Structure):
    _fields_ = [
        ("drone_3d_mode", ctypes.c_uint8),
        ("length_dm", ctypes.c_uint8),
        ("width_dm", ctypes.c_uint8),
        ("enable_ttl_relay", ctypes.c_uint8),
        ("ekf_q_pos", ctypes.c_float),
        ("ekf_q_vel", ctypes.c_float),
        ("ekf_r_gnss_scale", ctypes.c_float),
        ("ekf_r_vel_scale", ctypes.c_float),
        ("ekf_r_baro", ctypes.c_float),
        ("ekf_q_baro_bias", ctypes.c_float),
        ("alpha_gnss", ctypes.c_float),
        ("yaw_lpf_alpha", ctypes.c_float),
        ("omega_thresh_rads", ctypes.c_float),
        ("d_min_m", ctypes.c_float),
        ("t_horizon_s", ctypes.c_float),
        ("d_margin_m", ctypes.c_float),
        ("t_warn_s", ctypes.c_float),
        ("k_hdop", ctypes.c_float),
        ("r_buffer_m", ctypes.c_float),
        ("r_safe_z_m", ctypes.c_float),
        ("r_safe_scalar_m", ctypes.c_float),
        ("cbr_target", ctypes.c_float),
        ("cbr_throttle_thresh", ctypes.c_float),
        ("a_max_mps2", ctypes.c_float),
        ("v_max_mps", ctypes.c_float),
        ("pos_tol_m", ctypes.c_float),
        ("n_active_power_thresh", ctypes.c_uint32),
    ]


class V2VSimVectorInput(ctypes.Structure):
    _fields_ = [
        ("timestamp_ms", ctypes.c_uint32),
        ("lat_e7", ctypes.c_int32),
        ("lon_e7", ctypes.c_int32),
        ("alt_cm", ctypes.c_int32),
        ("baro_alt_cm", ctypes.c_int32),
        ("gnss_vx_cms", ctypes.c_int16),
        ("gnss_vy_cms", ctypes.c_int16),
        ("hdop_cm", ctypes.c_uint16),
        ("vdop_cm", ctypes.c_uint16),
        ("accel_long_cms2", ctypes.c_int16),
        ("accel_z_cms2", ctypes.c_int16),
        ("yaw_rate_mrads", ctypes.c_int16),
        ("gnss_valid", ctypes.c_uint8),
        ("baro_valid", ctypes.c_uint8),
        ("status_flags", ctypes.c_uint8),
        ("reserved0", ctypes.c_uint8 * 3),
    ]


class V2VSimPacketBytes(ctypes.Structure):
    _fields_ = [("data", ctypes.c_uint8 * 108)]


class V2VSimTxFrame(ctypes.Structure):
    _fields_ = [
        ("data", ctypes.c_uint8 * 108),
        ("tx_power_dbm", ctypes.c_int8),
        ("is_relay", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 2),
    ]


class V2VSimAlert(ctypes.Structure):
    _fields_ = [
        ("triggered", ctypes.c_uint8),
        ("level", ctypes.c_uint8),
        ("reserved0", ctypes.c_uint16),
        ("peer_id", ctypes.c_uint32),
        ("tcpa_s", ctypes.c_float),
        ("dcpa_m", ctypes.c_float),
    ]


class V2VSimStats(ctypes.Structure):
    _fields_ = [
        ("last_steps1_7_ns", ctypes.c_uint64),
        ("max_steps1_7_ns", ctypes.c_uint64),
        ("last_total_rx_ns", ctypes.c_uint64),
        ("ecdsa_calls", ctypes.c_uint64),
        ("alerts_count", ctypes.c_uint64),
        ("heap_allocs", ctypes.c_uint64),
        ("cbr", ctypes.c_float),
        ("n_active", ctypes.c_uint32),
    ]


assert ctypes.sizeof(V2VSimVectorInput) == 40
assert ctypes.sizeof(V2VSimPacketBytes) == 108
assert ctypes.sizeof(V2VSimTxFrame) == 112
assert ctypes.sizeof(V2VSimAlert) == 16

_LIB = _load_library()

_LIB.v2v_default_config.argtypes = [ctypes.POINTER(V2VSimConfig)]
_LIB.v2v_default_config.restype = None

_LIB.v2v_node_create.argtypes = [ctypes.c_uint32, ctypes.POINTER(V2VSimConfig)]
_LIB.v2v_node_create.restype = ctypes.c_void_p

_LIB.v2v_node_destroy.argtypes = [ctypes.c_void_p]
_LIB.v2v_node_destroy.restype = None

_LIB.v2v_node_set_config.argtypes = [ctypes.c_void_p, ctypes.POINTER(V2VSimConfig)]
_LIB.v2v_node_set_config.restype = None

_LIB.v2v_node_step_sensors.argtypes = [ctypes.c_void_p, ctypes.POINTER(V2VSimVectorInput), ctypes.c_uint64]
_LIB.v2v_node_step_sensors.restype = None

_LIB.v2v_node_poll_tx.argtypes = [
    ctypes.c_void_p,
    ctypes.c_uint32,
    ctypes.c_uint64,
    ctypes.POINTER(V2VSimTxFrame),
    ctypes.c_int32,
]
_LIB.v2v_node_poll_tx.restype = ctypes.c_int32

_LIB.v2v_node_on_rx.argtypes = [
    ctypes.c_void_p,
    ctypes.c_uint32,
    ctypes.c_uint64,
    ctypes.POINTER(V2VSimPacketBytes),
    ctypes.POINTER(V2VSimAlert),
]
_LIB.v2v_node_on_rx.restype = ctypes.c_int32

_LIB.v2v_node_get_stats.argtypes = [ctypes.c_void_p, ctypes.POINTER(V2VSimStats)]
_LIB.v2v_node_get_stats.restype = None

_LIB.v2v_node_has_verified_peer.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
_LIB.v2v_node_has_verified_peer.restype = ctypes.c_uint8

_LIB.v2v_sign_packet_for_test.argtypes = [ctypes.c_uint32, ctypes.POINTER(V2VSimPacketBytes)]
_LIB.v2v_sign_packet_for_test.restype = None


def default_config() -> V2VSimConfig:
    cfg = V2VSimConfig()
    _LIB.v2v_default_config(ctypes.byref(cfg))
    return cfg


def sign_packet_for_test(pseudonym_id: int, raw_bytes: bytes) -> bytes:
    pkt = V2VSimPacketBytes()
    ctypes.memmove(pkt.data, raw_bytes, 108)
    _LIB.v2v_sign_packet_for_test(ctypes.c_uint32(pseudonym_id), ctypes.byref(pkt))
    return bytes(pkt.data)


class V2VNode:
    def __init__(self, pseudonym_id: int, cfg: V2VSimConfig | None = None):
        self._cfg = cfg or default_config()
        self._ptr = _LIB.v2v_node_create(ctypes.c_uint32(pseudonym_id), ctypes.byref(self._cfg))
        if not self._ptr:
            raise RuntimeError("v2v_node_create failed")
        self._tx_buf = (V2VSimTxFrame * 8)()

    def close(self) -> None:
        if getattr(self, "_ptr", None):
            _LIB.v2v_node_destroy(self._ptr)
            self._ptr = None

    def __del__(self) -> None:
        self.close()

    def step_sensors(self, sample: V2VSimVectorInput, now_us: int) -> None:
        _LIB.v2v_node_step_sensors(self._ptr, ctypes.byref(sample), ctypes.c_uint64(now_us))

    def poll_tx(self, now_ms: int, now_us: int) -> list[tuple[bytes, int, bool]]:
        n = _LIB.v2v_node_poll_tx(self._ptr, ctypes.c_uint32(now_ms), ctypes.c_uint64(now_us), self._tx_buf, 8)
        out: list[tuple[bytes, int, bool]] = []
        for i in range(n):
            f = self._tx_buf[i]
            out.append((bytes(f.data), int(f.tx_power_dbm), bool(f.is_relay)))
        return out

    def on_rx(self, now_ms: int, now_us: int, raw_bytes: bytes) -> V2VSimAlert:
        pkt = V2VSimPacketBytes()
        ctypes.memmove(pkt.data, raw_bytes, 108)
        alert = V2VSimAlert()
        _LIB.v2v_node_on_rx(
            self._ptr,
            ctypes.c_uint32(now_ms),
            ctypes.c_uint64(now_us),
            ctypes.byref(pkt),
            ctypes.byref(alert),
        )
        return alert

    def get_stats(self) -> V2VSimStats:
        st = V2VSimStats()
        _LIB.v2v_node_get_stats(self._ptr, ctypes.byref(st))
        return st

    def has_verified_peer(self, peer_id: int) -> bool:
        return bool(_LIB.v2v_node_has_verified_peer(self._ptr, ctypes.c_uint32(peer_id)))
