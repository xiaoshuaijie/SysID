"""Passive acquisition, integrity checks and fit_gimbal_mbc.py export."""

import csv
from pathlib import Path
import time

import numpy as np

from .decode import Flag, SAMPLE, decode
from .swd_mailbox import CaptureState, Opcode


def capture(mailbox, frames=512, decim=1, *, timeout=None, relax_only=False):
    if not 1 <= frames <= 4096 or not 1 <= decim <= 0xFFFFFFFF:
        raise ValueError("Invalid capture request")
    initial = mailbox.command(Opcode.CAPTURE_START, frames, decim)
    duration = frames * decim / 1000
    deadline = time.monotonic() + (duration + 3 if timeout is None else timeout)
    s = initial
    while s.capture_state == CaptureState.RECORDING:
        if time.monotonic() >= deadline:
            raise TimeoutError("Capture did not freeze")
        time.sleep(0.02)
        s = mailbox.status()
    if (s.capture_state != CaptureState.FROZEN or s.capture_id != initial.capture_id or
            s.capture_frames != frames or s.capture_decim != decim or s.capture_dropped):
        raise RuntimeError("Incomplete, dropped or replaced capture")
    start = time.perf_counter()
    raw = mailbox.client.dump_image(mailbox.capture_address, frames * SAMPLE.itemsize)
    elapsed = time.perf_counter() - start
    after = mailbox.status()
    if (after.capture_state != CaptureState.FROZEN or after.capture_id != s.capture_id or
            after.capture_crc32 != s.capture_crc32 or len(raw) != frames * SAMPLE.itemsize):
        raise RuntimeError("Capture changed during readout")
    data = decode(raw, s.capture_crc32, decim)
    if data["gaps"].size:
        raise ValueError(f'Sequence gaps at frames {data["gaps"].tolist()}')
    f = data["frames"]
    if relax_only:
        nonzero = any(np.any(f[k]) for k in ("mode", "fault", "u_pit_eff", "u_yaw_eff",
                                             "u_pit_req_q", "u_yaw_req_q"))
        if nonzero or np.any(f["flags"] & int(Flag.ACTIVE | Flag.FAULT)) or after.gimbal_mode:
            raise RuntimeError("Left RELAX, faulted or saw nonzero motor requests")
    data.update(capture_id=s.capture_id, kib_s=len(raw) / 1024 / elapsed)
    return data


def save_capture(data, prefix, torque="effective"):
    """Save lossless frames plus fitter columns. Feedback needs physical calibration."""
    if torque not in ("effective", "feedback"):
        raise ValueError("Unknown torque source")
    path = Path(prefix)
    path.parent.mkdir(parents=True, exist_ok=True)
    f = data["frames"]
    invalid = int(Flag.PIT_SAT | Flag.YAW_SAT | Flag.PIT_LIMIT | Flag.FAULT)
    active = ((f["flags"] & int(Flag.ACTIVE)) != 0) & ((f["flags"] & invalid) == 0)
    active[data["gaps"]] = False
    gyro_yaw = f["gyro_z"] / np.maximum(np.cos(f["pit"]), 0.2)
    pit, yaw = ((f["u_pit_eff"], f["u_yaw_eff"]) if torque == "effective" else
                (data["pit_fb_torque"], data["yaw_fb_torque"]))
    np.savez(str(path) + ".npz", **data, csv_torque=torque)
    with open(str(path) + ".csv", "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("t_us", "active", "pit", "yaw", "gyro_pit", "gyro_yaw", "u_pit", "u_yaw"))
        writer.writerows(zip(data["t_us"], active.astype(int), f["pit"], f["yaw"],
                             f["gyro_y"], gyro_yaw, pit, yaw))
