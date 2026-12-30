"""Stepwise voltage-domain identification, following fit_gimbal_mbc.py."""
from dataclasses import asdict, dataclass
import math

import numpy as np

from .align import (actuator, chronological, constrained, estimate_delay_and_lag,
                    integral, interior, load_segments)


@dataclass
class Diagnostics:
    r2: float
    holdout_rmse: float
    cond: float
    n_samples: int
    warnings: list[str]


@dataclass
class GravityFitResult(Diagnostics):
    pit_lc: float
    pit_theta: float
    pit_b: float
    pit_tc: float


@dataclass
class Dynamics(Diagnostics):
    delay_ms: int
    tau_act_ms: int
    integral_rel_error: float


@dataclass
class PitchDynFitResult(Dynamics):
    j_pit: float
    pit_b: float
    pit_tc: float
    j_pit_integral: float


@dataclass
class YawDynFitResult(Dynamics):
    j_yaw0: float
    j_yaw_c2: float
    j_yaw_s2: float
    yaw_b: float
    yaw_tc: float
    j_yaw0_integral: float


@dataclass
class IdentModel:
    gravity: GravityFitResult
    pitch: PitchDynFitResult
    yaw: YawDynFitResult
    fric_eps: float = .15

    def to_dict(self):
        d = asdict(self)
        for key in ("gravity", "pitch", "yaw"):
            if not math.isfinite(d[key]["cond"]):
                d[key]["cond"] = None
        return d

    @classmethod
    def from_dict(cls, data):
        def restore(key, result):
            fields = data[key].copy()
            if fields["cond"] is None:
                fields["cond"] = math.inf
            return result(**fields)
        return cls(restore("gravity", GravityFitResult), restore("pitch", PitchDynFitResult),
                   restore("yaw", YawDynFitResult), data["fric_eps"])

    def yaml_fields(self):
        g, p, y = self.gravity, self.pitch, self.yaw
        return dict(pit_lc=g.pit_lc, pit_theta=g.pit_theta,
                    mbc=dict(j_pit=p.j_pit, j_yaw0=y.j_yaw0, j_yaw_c2=y.j_yaw_c2,
                             j_yaw_s2=y.j_yaw_s2, pit_b=p.pit_b, pit_tc=p.pit_tc,
                             yaw_b=y.yaw_b, yaw_tc=y.yaw_tc, fric_eps=self.fric_eps))

    def to_param(self, base=None):
        if base is None:
            from .sim import factory_params
            base = factory_params()
        fields = self.yaml_fields()
        fields.update({"mbc_" + k: v for k, v in fields.pop("mbc").items()})
        return base.copy(**fields)


def _condition(x):
    norms = np.linalg.norm(x, axis=0)
    if not np.all(norms):
        return math.inf
    return float(np.linalg.cond(x / norms))


def _solve(parts, targets, lower, names, warnings):
    x, y = np.vstack(parts), np.concatenate(targets)
    if len(y) < 2 * len(names):
        raise ValueError("Too few samples for regression")
    train = chronological(list(map(len, parts)))
    pred = x[~train] @ constrained(x[train], y[train], lower)
    rmse = float(np.sqrt(np.mean((y[~train] - pred)**2)))
    coef = constrained(x, y, lower)
    for name, value, bound in zip(names, coef, lower):
        if value <= bound + 1e-9:
            warnings.append(f"{name} at lower bound {bound:g}")
    ss = np.sum((y - y.mean())**2)
    r2 = float(1 - np.sum((y - x @ coef)**2) / ss) if ss else 0.
    cond = _condition(x)
    if cond > 50:
        warnings.append(f"Ill-conditioned normalized design (cond={cond:.2f})")
    return list(map(float, coef)), dict(r2=r2, holdout_rmse=rmse, cond=cond,
                                       n_samples=len(y), warnings=warnings)


def _friction(w, eps):
    if not eps > 0:
        raise ValueError("fric_eps must be positive")
    return np.tanh(w / eps)


def fit_pitch_gravity(sweep, fric_eps=.15, cutoff_hz=15.):
    parts, targets = [], []
    for s in load_segments(sweep, cutoff_hz):
        # Exclude turnarounds, where the quasi-static approximation breaks down.
        i = np.arange(len(s.t))[interior(s)]
        a = np.abs(s.a_pit[i])
        i = i[a <= max(.05, np.percentile(a, 60))]
        w, p = s.w_pit[i], s.pit[i]
        parts.append(np.column_stack([np.sin(p), np.cos(p), w, _friction(w, fric_eps)]))
        targets.append(s.u_pit[i])
    (cs, cc, b, tc), diag = _solve(parts, targets, [-np.inf, -np.inf, 0, 0],
                                   ["cs", "cc", "pit_b", "pit_tc"], [])
    return GravityFitResult(**diag, pit_lc=math.hypot(cs, cc), pit_theta=math.atan2(-cc, -cs),
                            pit_b=b, pit_tc=tc)


def _dynamics(segments, axis, gravity, eps, search_lag, cond_limit=50., constant=False,
              reason=None):
    yaw = axis == "yaw"
    varying = yaw and not constant
    names = ["j_yaw0" if yaw else "j_pit"]
    if varying:
        names.extend(["j_yaw_c2", "j_yaw_s2"])
    names.extend([axis + "_b", axis + "_tc"])
    lower = [1e-10] + [-np.inf] * (len(names) - 3) + [0, 0]
    design, offsets, windows, slices = [], [], [], []
    for s in segments:
        w, a = getattr(s, "w_" + axis), getattr(s, "a_" + axis)
        h, dt = s.window, s.dt_uniform
        drag = _friction(w, eps)
        cols = [a]
        ints = [getattr(s, "dw_" + axis)]
        if varying:
            for factor in (np.cos(2*s.pit), np.sin(2*s.pit)):
                cols.append(factor * a)
                # d(J*w)/dt includes the Coriolis term if pitch drifts.
                momentum = factor * w
                ints.append(momentum[h:] - momentum[:-h])
        design.append(np.column_stack([*cols, w, drag]))
        windows.append(np.column_stack([*ints, getattr(s, "int_w_" + axis), integral(drag, dt, h)]))
        offsets.append(np.zeros_like(w) if yaw else
                       -gravity.pit_lc * np.sin(s.pit + gravity.pit_theta))
        slices.append(interior(s))
    parts = [x[i] for x, i in zip(design, slices)]
    cond = _condition(np.vstack(parts))

    def fallback(message):
        result = _dynamics(segments, axis, gravity, eps, search_lag, cond_limit, True,
                           f"Constant yaw inertia fallback: {message} (full cond={cond:.3g})")
        result.cond = cond
        return result

    if varying and (cond > cond_limit or np.ptp(np.concatenate([s.pit for s in segments])) < .15):
        return fallback("collinearity or pitch spread below 0.15 rad")
    delay, tau = estimate_delay_and_lag(segments, axis, search_lag=search_lag,
                                        design=design, offsets=offsets, lower=lower)
    net = [actuator(s, axis, delay, tau) - o for s, o in zip(segments, offsets)]
    warnings = [reason] if reason else []
    coef, diag = _solve(parts, [u[i] for u, i in zip(net, slices)], lower, names, warnings)
    if varying and coef[0] <= math.hypot(*coef[1:3]):
        return fallback("non-positive inertia over the pitch range")
    wi = [slice(i.start, i.stop - s.window) for i, s in zip(slices, segments)]
    ix = np.vstack([x[i] for x, i in zip(windows, wi)])
    iy = np.concatenate([integral(u, s.dt_uniform, s.window)[i]
                         for u, s, i in zip(net, segments, wi)])
    ic = constrained(ix, iy, lower)
    for name, value, bound in zip(names, ic, lower):
        if value <= bound + 1e-9:
            warnings.append(f"Integral fit {name} at lower bound")
    error = float(abs(ic[0] - coef[0]) / coef[0])
    if error > .05:
        warnings.append(f"Integral inertia disagrees by {error:.1%}")
    diag.update(delay_ms=delay, tau_act_ms=tau, integral_rel_error=error,
                **dict(zip(names, coef)))
    if yaw:
        if constant:
            diag.update(j_yaw_c2=0., j_yaw_s2=0.)
        return YawDynFitResult(**diag, j_yaw0_integral=float(ic[0]))
    return PitchDynFitResult(**diag, j_pit_integral=float(ic[0]))


def fit_pitch_dynamics(sine, gravity, fric_eps=.15, cutoff_hz=30., *, search_lag=True):
    return _dynamics(load_segments(sine, cutoff_hz), "pit", gravity, fric_eps, search_lag)


def fit_yaw_dynamics(trap, fric_eps=.15, cutoff_hz=30., *, search_lag=True, cond_limit=50.):
    return _dynamics(load_segments(trap, cutoff_hz), "yaw", None, fric_eps, search_lag, cond_limit)


def fit_model(sweep, sine, trap, fric_eps=.15, *, search_lag=True):
    gravity = fit_pitch_gravity(sweep, fric_eps)
    return IdentModel(gravity, fit_pitch_dynamics(sine, gravity, fric_eps, search_lag=search_lag),
                      fit_yaw_dynamics(trap, fric_eps, search_lag=search_lag), fric_eps)
