"""Closed-loop trial scoring. All errors in radians, all times in seconds."""
import math

import numpy as np

from .decode import Flag
from .swd_mailbox import TrajKind


def _rms(x):
    return float(np.sqrt(np.mean(x*x))) if len(x) else 0.


def _steps(t, ref, actual, step):
    # A real edge dwarfs adjacent increments of a continuous trajectory.
    d = np.abs(np.diff(ref))
    edges = list(np.flatnonzero(d > max(1e-5, 6*np.median(d) if len(d) else 0)) + 1)
    if step and abs(actual[0]-ref[0]) > max(1e-5, .05*np.ptp(ref)):
        edges.insert(0, 0)
    rise, settling, overshoot, rings = [], [], [], []
    for i, end in zip(edges, edges[1:] + [len(ref)]):
        initial = ref[i-1] if i else actual[0]
        delta = ref[i] - initial
        if abs(delta) < 1e-6 or end-i < 2:
            continue
        y = (actual[i:end] - initial)/delta
        lo, hi = np.flatnonzero(y >= .1), np.flatnonzero(y >= .9)
        rise.append(float(t[i+hi[0]] - t[i+lo[0]]) if len(hi) else math.inf)
        outside = np.flatnonzero(abs(y-1) > .02)
        last = int(outside[-1])+1 if len(outside) else 0
        settling.append(float(t[i+last]-t[i]) if last < len(y) else math.inf)
        overshoot.append(100*max(0., float(y.max()-1)))
        sign = np.sign(y[abs(y-1) > .02]-1)
        rings.append(max(0, int(np.count_nonzero(np.diff(sign)))-1))
    return dict(rise_time_s=float(np.mean(rise)) if rise else None,
                settling_time_s=max(settling, default=None),
                overshoot_pct=max(overshoot, default=None),
                ringback_count=max(rings, default=0))


def compute_metrics(frames, axis, kind=None, *, aborted=False, guard_fault=False,
                    chatter_limit=.25):
    """Score active frames, retaining faults from inactive terminal frames.

    Step rise averages 10-90% crossings. Settling and overshoot use the worst
    edge. An unachieved crossing or 2% settling band has infinite time.
    """
    if axis not in ("pit", "yaw"):
        raise ValueError("Unknown axis")
    other = "yaw" if axis == "pit" else "pit"
    flags = frames["flags"]
    guard_fault = bool(guard_fault or np.any(frames["fault"]) or
                       np.any(flags & int(Flag.FAULT | Flag.PIT_LIMIT)))
    active = (flags & int(Flag.ACTIVE)) != 0
    f = frames[active]
    aborted = bool(aborted or guard_fault or not len(f) or not active.all())
    step = (kind if isinstance(kind, str) else TrajKind(kind or 0).name).upper().endswith("STEP")
    if len(f):
        t = np.r_[0., np.cumsum(np.diff(f["control_us"]), dtype=float)] * 1e-6
        if t[-1] == 0:
            t = np.arange(len(f))*.001
        ref = f[axis+"_ref"].astype(float)
        actual = f[axis].astype(float)
        cross = f[other].astype(float)-f[other+"_ref"]
        if axis == "yaw":
            ref = np.unwrap(ref)
            actual = ref + (actual-ref+np.pi) % (2*np.pi) - np.pi
        else:
            cross = (cross+np.pi) % (2*np.pi) - np.pi
        u = f["u_"+axis+"_eff"].astype(float)
        if not np.isfinite([actual, ref, cross, u]).all():
            return compute_metrics(frames[:0], axis, guard_fault=True)
        err = np.abs(actual-ref)
        sat_flag = Flag.PIT_SAT if axis == "pit" else Flag.YAW_SAT
        sat = float(np.mean((np.abs(u) >= 2.20) | ((f["flags"] & int(sat_flag)) != 0)))
        chatter = _rms(np.diff(u))
        step_stats = _steps(t, ref, actual, step)
        stats = dict(err_rms=_rms(err), err_p95=float(np.percentile(err, 95)),
                     err_max=float(err.max()), ss_err=float(err[-max(1,len(err)//10):].mean()),
                     sat_ratio=sat, u_rms=_rms(u), chatter_rms=chatter, cross_rms=_rms(cross),
                     **step_stats)
        # Sustained, appreciable residual zero crossings above 8 Hz.
        e = actual-ref
        signs = np.sign(e[np.abs(e) > max(.003, .15*np.ptp(ref))])
        oscillating = np.count_nonzero(np.diff(signs)) > max(6, 16*t[-1])
    else:
        stats = dict.fromkeys(("err_rms", "err_p95", "err_max", "ss_err", "sat_ratio",
                               "u_rms", "chatter_rms", "cross_rms", "rise_time_s",
                               "settling_time_s", "overshoot_pct"), None)
        stats["ringback_count"] = 0
        sat = chatter = 0.
        oscillating = False
    veto = dict(aborted=aborted, guard_fault=guard_fault, sat_veto=sat > .35,
                chatter_veto=chatter > chatter_limit,
                oscillation_veto=bool(oscillating or stats["ringback_count"] >= 4))
    cost = math.inf
    if not any(veto.values()):
        cost = (stats["err_rms"] + .25*stats["err_p95"] + .3*stats["ss_err"]
                + .5*stats["cross_rms"] + .001*stats["u_rms"] + .01*chatter
                + .02*sat + .0001*(stats["overshoot_pct"] or 0))
    return dict(**stats, **veto, cost=cost)
