"""Capture alignment. Time is in seconds, inputs are effective driver requests."""
from dataclasses import dataclass
from pathlib import Path
import zlib

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import lsq_linear
from scipy.signal import butter, filtfilt, lfilter

from .decode import Flag


def project_yaw_rate(pit, gyro_z):
    return gyro_z / np.maximum(np.cos(pit), 0.2)


def integral(x, dt, width):
    """Sliding trapezoidal integral between samples i and i + width."""
    s = cumulative_trapezoid(x, dx=dt, initial=0)
    return s[width:] - s[:-width]


@dataclass
class Segment:
    t: np.ndarray
    dt_uniform: float
    pit: np.ndarray
    w_pit: np.ndarray
    w_yaw: np.ndarray
    u_pit: np.ndarray
    u_yaw: np.ndarray
    window: int

    def __post_init__(self):
        for axis in ("pit", "yaw"):
            w, u = getattr(self, "w_" + axis), getattr(self, "u_" + axis)
            setattr(self, "a_" + axis, np.gradient(w, self.dt_uniform))
            setattr(self, "dw_" + axis, w[self.window:] - w[:-self.window])
            setattr(self, "int_w_" + axis, integral(w, self.dt_uniform, self.window))
            setattr(self, "int_u_" + axis, integral(u, self.dt_uniform, self.window))


def _read(source):
    if isinstance(source, (str, Path)):
        if Path(source).suffix.lower() == ".csv":
            return np.genfromtxt(source, delimiter=",", names=True, ndmin=1), 1
        with np.load(source, allow_pickle=False) as data:
            return _read(data)
    if not isinstance(source, np.ndarray) and "frames" in source:
        frames = source["frames"]
        if "crc32" in source and zlib.crc32(frames.tobytes()) != int(source["crc32"]):
            raise ValueError("NPZ capture CRC32 mismatch")
        return frames, int(source.get("decim", 1))
    return source, 1


def load_segments(source, cutoff_hz=30., *, fs=None, dt_bounds=None, min_len=40,
                  window_s=.06):
    """Filter independently at each gap. Decimation must be explicitly declared.

    Legacy Stage 2 CSV already projects gyro_yaw and omits seq. Its row order
    and timestamp bounds are the only available continuity checks.
    """
    if isinstance(source, (list, tuple)):
        return [s for item in source for s in load_segments(
            item, cutoff_hz, fs=fs, dt_bounds=dt_bounds, min_len=min_len, window_s=window_s)]
    if isinstance(source, Segment):
        return [source]
    d, stride = _read(source)
    names = d.dtype.names if isinstance(d, np.ndarray) else d.keys()
    if stride < 1 or (fs is not None and fs <= 0) or cutoff_hz <= 0 or window_s <= 0:
        raise ValueError("Invalid sampling/filter settings")
    pit = d["pit"].astype(float)
    if "flags" in names:
        flags = d["flags"].astype(int)
        bad = Flag.PIT_SAT | Flag.YAW_SAT | Flag.PIT_LIMIT | Flag.FAULT
        valid = (flags & int(Flag.ACTIVE | bad)) == int(Flag.ACTIVE)
        if "fault" in names:
            valid &= d["fault"] == 0
    else:
        valid = d["active"] > .5
    if "active" in names:
        valid &= d["active"] > .5
    wy = project_yaw_rate(pit, d["gyro_z"]) if "gyro_z" in names else d["gyro_yaw"]
    cols = [pit, d["gyro_y"] if "gyro_y" in names else d["gyro_pit"], wy]
    cols.extend(d["u_" + a + "_eff"] if "u_" + a + "_eff" in names else d["u_" + a]
                for a in ("pit", "yaw"))
    valid &= np.isfinite(cols).all(axis=0)
    if "t_us" in names:
        us = d["t_us"].astype(float)
        valid &= np.isfinite(us)
        delta = np.diff(us)
    else:
        delta = np.diff(d["control_us"].astype(np.uint32)).astype(float)
    dt = delta * 1e-6
    lo, hi = dt_bounds or (.0005 * stride, .0015 * stride)
    contiguous = (dt >= lo) & (dt <= hi)
    if "seq" in names:
        seq = d["seq"]
        contiguous &= np.diff(seq) == stride
    if "sample_dt_us" in names and np.any(d["sample_dt_us"]):
        sample_dt = d["sample_dt_us"] * 1e-6
        valid &= (sample_dt >= lo / stride) & (sample_dt <= hi / stride)
    cuts = np.flatnonzero(~(valid[1:] & valid[:-1] & contiguous)) + 1
    result = []
    for idx in np.split(np.arange(len(pit)), cuts):
        if len(idx) < min_len or not valid[idx[0]]:
            continue
        times = np.r_[0., np.cumsum(dt[idx[:-1]])]
        step = 1 / fs if fs else float(np.median(dt[idx[:-1]]))
        grid = np.arange(int(times[-1] / step + 1e-7) + 1) * step
        if len(grid) < min_len:
            continue
        b, a = butter(3, min(.9, 2 * step * cutoff_hz))
        filtered = [filtfilt(b, a, np.interp(grid, times, c[idx])) for c in cols]
        width = min(max(1, round(window_s / step)), len(grid) // 4)
        result.append(Segment(grid, step, *filtered, width))
    if not result:
        raise ValueError("No sufficiently long active, continuous samples with valid dt")
    return result


def actuator(s, axis, delay_ms, tau_act_ms):
    y = getattr(s, "u_" + axis)
    if tau_act_ms:
        # Tustin discretization aligns the lag with the centered derivative.
        ratio = 2 * tau_act_ms / (s.dt_uniform * 1000)
        pole = (ratio - 1) / (ratio + 1)
        gain = 1 / (ratio + 1)
        y = lfilter([gain, gain], [1, -pole], y, zi=[(1-gain)*y[0]])[0]
    return np.interp(s.t - delay_ms * .001, s.t, y)


def interior(s):
    n = min(round(.1 / s.dt_uniform), len(s.t) // 6)
    return slice(n, len(s.t) - n)


def chronological(lengths):
    """Reserve the final fifth of every recording (including each pitch level)."""
    return np.concatenate([np.arange(n) < int(.8 * n) for n in lengths])


def constrained(x, y, lower):
    fit = lsq_linear(x, y, bounds=(lower, np.inf), method="bvls")
    if not fit.success:
        raise ValueError(fit.message)
    return fit.x


def estimate_delay_and_lag(segments, axis, *, search_lag=False, fric_eps=.15,
                           design=None, offsets=None, lower=None):
    """Return (delay_ms, tau_act_ms) minimizing held-out voltage RMSE.

    Project training targets onto a thin QR basis once. This preserves the
    constrained optimum and keeps the grid search small even for long sweeps.
    """
    if axis not in ("pit", "yaw"):
        raise ValueError("Unknown axis")
    if design is None:
        design = []
        for s in segments:
            w = getattr(s, "w_" + axis)
            design.append(np.column_stack((getattr(s, "a_" + axis), w, np.tanh(w / fric_eps))))
        lower = [1e-10, 0, 0]
    parts = [x[interior(s)] for x, s in zip(design, segments)]
    train = chronological(list(map(len, parts)))
    x = np.vstack(parts)
    q, r = np.linalg.qr(x[train], mode="reduced")
    valid = x[~train]
    bias = 0 if offsets is None else np.concatenate(
        [o[interior(s)] for o, s in zip(offsets, segments)])
    best = (np.inf, 0, 0)
    for tau in range(16 if search_lag else 1):
        signals = [actuator(s, axis, 0, tau) for s in segments]
        for delay in range(16):
            y = np.concatenate([np.interp(s.t[interior(s)] - .001 * delay, s.t, u)
                                for s, u in zip(segments, signals)]) - bias
            coef = constrained(r, np.einsum("ij,i->j", q, y[train]), lower)
            residual = y[~train] - valid @ coef
            best = min(best, (float(np.mean(residual**2)), delay, tau))
    return best[1:]
