"""Decode GimbalSampleV1 frames. Feedback torque is already in Euler coordinates."""

from enum import IntFlag
import zlib

import numpy as np


class Flag(IntFlag):
    ACTIVE = 1
    PIT_SAT = 2
    YAW_SAT = 4
    PIT_LIMIT = 8
    MOTOR_OK = 16
    FAULT = 32
    MBC_PIT = 64
    MBC_YAW = 128
    HEARTBEAT_OK = 256


REQUEST_SCALE, FEEDBACK_SCALE, OMEGA_SCALE = 4000.0, 8000.0, 1000.0
SAMPLE = np.dtype([
    ("seq", "<u4"), ("control_us", "<u4"), ("imu_age_us", "<u2"), ("flags", "<u2"),
    ("pit_ref", "<f4"), ("yaw_ref", "<f4"), ("pit", "<f4"), ("yaw", "<f4"),
    ("gyro_y", "<f4"), ("gyro_z", "<f4"), ("u_pit_eff", "<f4"), ("u_yaw_eff", "<f4"),
    ("u_pit_req_q", "<i2"), ("u_yaw_req_q", "<i2"),
    ("pit_fb_torque_q", "<i2"), ("yaw_fb_torque_q", "<i2"),
    ("pit_enc_raw", "<u2"), ("yaw_enc_raw", "<u2"),
    ("pit_omega_motor_q", "<i2"), ("yaw_omega_motor_q", "<i2"),
    ("sample_dt_us", "<u2"), ("mode", "u1"), ("fault", "u1"),
])
assert SAMPLE.itemsize == 64


def decode(raw, crc32, decim=1):
    """Return raw structured frames, engineering units and indices after sequence gaps."""
    if not raw or len(raw) % SAMPLE.itemsize or not 1 <= decim <= 0xFFFFFFFF:
        raise ValueError("Invalid capture length or decimation")
    actual = zlib.crc32(raw)
    if actual != crc32:
        raise ValueError(f"Capture CRC32 {actual:#010x}, expected {crc32:#010x}")
    frames = np.frombuffer(raw, dtype=SAMPLE)
    # Unsigned differences preserve forward deltas across both 32-bit wraps.
    times = frames["control_us"]
    t_us = np.cumsum(np.diff(times, prepend=np.uint32(0)), dtype=np.uint64)
    gaps = np.flatnonzero(np.diff(frames["seq"]) != decim) + 1
    result = dict(frames=frames, t_us=t_us, gaps=gaps, decim=decim, crc32=actual)
    for axis in ("pit", "yaw"):
        for field, scale in ((f"u_{axis}_req", REQUEST_SCALE),
                             (f"{axis}_fb_torque", FEEDBACK_SCALE),
                             (f"{axis}_omega_motor", OMEGA_SCALE)):
            result[field] = frames[field + "_q"] / scale
    return result
