"""Python ctypes bridge to the compiled C11 Melfield Autopilot Core (melfield_ap.dll/.so).

Allows the 6-DOF Python SIL simulator & Monte Carlo suite to drive the EXACT same
compiled C11 estimator, S-curve trajectory generator, and cascaded controller
that runs on the STM32F722 flight controller.
"""

from __future__ import annotations

import ctypes
import pathlib
import sys

from sensors import ImuSample, RangePacket, FlowPacket


PHASE_NAMES = [
    "IDLE", "SPOOL", "LIFTOFF", "CLIMB", "HOVER",
    "MOVE", "LAND", "TOUCHDOWN", "EMERG_LAND",
]


class MfApiOutput(ctypes.Structure):
    _fields_ = [
        ("throttle_u", ctypes.c_float),
        ("roll_cmd_deg", ctypes.c_float),
        ("pitch_cmd_deg", ctypes.c_float),
        ("yaw_rate_dps", ctypes.c_float),
        ("angle_mode", ctypes.c_int32),
        ("reset_inner_i", ctypes.c_int32),
        ("request_disarm", ctypes.c_int32),
    ]


class MfApiTelemetry(ctypes.Structure):
    _fields_ = [
        ("pos_e_cm", ctypes.c_float),
        ("pos_n_cm", ctypes.c_float),
        ("agl_cm", ctypes.c_float),
        ("vel_e_cms", ctypes.c_float),
        ("vel_n_cms", ctypes.c_float),
        ("vel_u_cms", ctypes.c_float),
        ("bias_e_cmss", ctypes.c_float),
        ("bias_n_cmss", ctypes.c_float),
        ("bias_u_cmss", ctypes.c_float),
        ("ref_e_cm", ctypes.c_float),
        ("ref_n_cm", ctypes.c_float),
        ("ref_z_cm", ctypes.c_float),
        ("hover_u_adapt", ctypes.c_float),
        ("pos_err_cm", ctypes.c_float),
        ("phase", ctypes.c_int32),
        ("valid_xy", ctypes.c_int32),
        ("valid_z", ctypes.c_int32),
        ("is_settled", ctypes.c_int32),
        ("flow_reject_cnt", ctypes.c_int32),
        ("preflight_mask", ctypes.c_int32),
    ]


def _load_lib() -> ctypes.CDLL:
    root = pathlib.Path(__file__).resolve().parent.parent / "core" / "build"
    name = "melfield_ap.dll" if sys.platform.startswith("win") else "libmelfield_ap.so"
    lib_path = root / name
    if not lib_path.exists():
        raise FileNotFoundError(f"Compiled C11 core library not found at {lib_path}")
    lib = ctypes.CDLL(str(lib_path))

    lib.mf_api_create.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float]
    lib.mf_api_create.restype = ctypes.c_void_p
    lib.mf_api_destroy.argtypes = [ctypes.c_void_p]
    lib.mf_api_reset.argtypes = [ctypes.c_void_p]
    lib.mf_api_gyro.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mf_api_rf.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int32, ctypes.c_float, ctypes.c_float, ctypes.c_int]
    lib.mf_api_flow.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int32, ctypes.c_int32, ctypes.c_uint8,
                                ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mf_api_takeoff.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mf_api_takeoff.restype = ctypes.c_int
    lib.mf_api_hover.argtypes = [ctypes.c_void_p]
    lib.mf_api_hover.restype = ctypes.c_int
    lib.mf_api_move_rel.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mf_api_move_rel.restype = ctypes.c_int
    lib.mf_api_move_enu.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mf_api_move_enu.restype = ctypes.c_int
    lib.mf_api_land.argtypes = [ctypes.c_void_p]
    lib.mf_api_land.restype = ctypes.c_int
    lib.mf_api_emerg_land.argtypes = [ctypes.c_void_p]
    lib.mf_api_step.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_float, ctypes.c_int,
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(MfApiOutput),
    ]
    lib.mf_api_get_telemetry.argtypes = [ctypes.c_void_p, ctypes.POINTER(MfApiTelemetry)]
    return lib


_LIB: ctypes.CDLL | None = None


class CAutopilot:
    """Wrapper around the compiled C11 Melfield autopilot."""

    def __init__(self, is_mtf01: bool = False, hover_u_init: float = 0.405, flow_scale: float = 0.0):
        global _LIB
        if _LIB is None:
            _LIB = _load_lib()
        self._lib = _LIB
        self._h = self._lib.mf_api_create(1 if is_mtf01 else 0, hover_u_init, flow_scale)
        if not self._h:
            raise RuntimeError("mf_api_create returned NULL")
        self._out = MfApiOutput()
        self._tel = MfApiTelemetry()

    def close(self) -> None:
        if self._h:
            self._lib.mf_api_destroy(self._h)
            self._h = None

    def __del__(self) -> None:
        self.close()

    def feed_gyro(self, roll_dps: float, pitch_dps: float, dt_s: float) -> None:
        self._lib.mf_api_gyro(self._h, roll_dps, pitch_dps, dt_s)

    def feed_rf(self, rf: RangePacket, imu: ImuSample, capture_zero: bool) -> None:
        self._lib.mf_api_rf(
            self._h, int(rf.timestamp_s * 1e6), int(rf.distance_mm),
            float(imu.roll_deg), float(imu.pitch_deg), 1 if capture_zero else 0,
        )

    def feed_flow(self, flow: FlowPacket, imu: ImuSample) -> None:
        self._lib.mf_api_flow(
            self._h, int(flow.timestamp_s * 1e6), int(flow.motion_x), int(flow.motion_y),
            int(flow.quality_255 if flow.valid else 0),
            float(imu.roll_deg), float(imu.pitch_deg), float(imu.yaw_deg),
        )

    def cmd_takeoff(self, alt_cm: float, imu: ImuSample) -> bool:
        return bool(self._lib.mf_api_takeoff(self._h, alt_cm, imu.roll_deg, imu.pitch_deg, imu.yaw_deg))

    def cmd_hover(self) -> bool:
        return bool(self._lib.mf_api_hover(self._h))

    def cmd_move_rel(self, d_fwd_cm: float, d_right_cm: float, d_alt_cm: float = 0.0, vmax_cms: float = 0.0) -> bool:
        return bool(self._lib.mf_api_move_rel(self._h, d_fwd_cm, d_right_cm, d_alt_cm, vmax_cms))

    def cmd_move_enu(self, target_e_cm: float, target_n_cm: float, target_alt_cm: float, vmax_cms: float = 0.0) -> bool:
        return bool(self._lib.mf_api_move_enu(self._h, target_e_cm, target_n_cm, target_alt_cm, vmax_cms))

    def cmd_land(self) -> bool:
        return bool(self._lib.mf_api_land(self._h))

    def cmd_emerg_land(self) -> None:
        self._lib.mf_api_emerg_land(self._h)

    def step(self, t_s: float, dt_s: float, armed: bool, imu: ImuSample, acc_body_z_g: float) -> MfApiOutput:
        self._lib.mf_api_step(
            self._h, int(t_s * 1e6), dt_s, 1 if armed else 0,
            float(imu.roll_deg), float(imu.pitch_deg), float(imu.yaw_deg),
            float(imu.acc_enu_cmss[0]), float(imu.acc_enu_cmss[1]), float(imu.acc_enu_cmss[2]),
            float(acc_body_z_g), ctypes.byref(self._out),
        )
        return self._out

    def telemetry(self) -> MfApiTelemetry:
        self._lib.mf_api_get_telemetry(self._h, ctypes.byref(self._tel))
        return self._tel

    @property
    def phase_name(self) -> str:
        t = self.telemetry()
        return PHASE_NAMES[t.phase] if 0 <= t.phase < len(PHASE_NAMES) else "?"
