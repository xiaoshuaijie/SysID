"""1 kHz fixed-base Helm simulator. Plant parameters use driver-request units."""
from collections import deque
from dataclasses import dataclass
from functools import lru_cache
import math
from pathlib import Path

import numpy as np
import yaml

from .decode import Flag, SAMPLE
from .swd_mailbox import (AbortReason, GimbalTuneParamV1, PARAM_FIELDS, TrajKind)

DT = .001
LIMIT = 2.223
WIRE_LIMIT = float(np.float32(LIMIT))
IDENT, DRY_RUN = 512, 1024


@dataclass(frozen=True)
class Plant:
    j_pit: float = .012
    j_yaw0: float = .022
    j_yaw_c2: float = .002
    j_yaw_s2: float = -.001
    pit_lc: float = .16
    pit_theta: float = .12
    pit_b: float = .035
    pit_tc: float = .012
    yaw_b: float = .045
    yaw_tc: float = .016
    fric_eps: float = .15
    delay_ms: int = 4
    tau_act_s: float = .003
    sensor_noise: float = 0.  # gyro rad/s, angle noise is 1/100 of this
    pit_yaw_acc: float = 0.

    def __post_init__(self):
        if (not all(map(math.isfinite, vars(self).values())) or self.j_pit <= 0 or
                self.j_yaw0 <= math.hypot(self.j_yaw_c2, self.j_yaw_s2) or
                self.fric_eps <= 0 or self.delay_ms < 0 or int(self.delay_ms) != self.delay_ms
                or self.tau_act_s < 0 or self.sensor_noise < 0):
            raise ValueError("Invalid plant")


@lru_cache
def _helm():
    path = Path(__file__).resolve().parents[3] / "User" / "helm_auto.yaml"
    modules = yaml.safe_load(path.read_text(encoding="utf-8"))["modules"]
    args = next(m["args"] for m in modules if m.get("id") == "gimbal")
    return next(a["param"] for a in args if "param" in a)


def factory_params():
    """Mirror InitFactory, including its reduction of both omega limits."""
    data = _helm()
    mbc = data["mbc"]
    def number(v):
        return float(str(v).rstrip("f"))
    flags = int(mbc["enable_pit"]) + 2*mbc["enable_yaw"] + 4*mbc["coupling"]
    p = GimbalTuneParamV1(flags=flags)
    for name in PARAM_FIELDS:
        if name.startswith("mbc_"):
            value = number(mbc[name[4:]])
        elif "_ang_" in name or "_omg_" in name:
            axis, loop, field = name.split("_", 2)
            key = "pid_" + axis + ("_angle" if loop == "ang" else "_omega")
            index = ["k", "p", "i", "d", "i_limit", "out_limit"].index(field)
            value = number(data[key].strip("{}").split(",")[index].strip())
            if name.endswith("_omg_out_limit"):
                value = min(LIMIT, value)
        else:
            value = number(data[name])
        setattr(p, name, value)
    return p


def validate_param(p):
    if (p.flags & ~7 or any(not math.isfinite(getattr(p, n)) for n in PARAM_FIELDS)
            or abs(p.pit_lc) > WIRE_LIMIT or min(p.j_pit, p.j_yaw, p.yaw_k) < 0):
        raise ValueError("Invalid controller fields")
    for axis, bit in (("pit", 1), ("yaw", 2)):
        pid = lambda k: getattr(p, axis + "_" + k)
        mb = lambda k: getattr(p, "mbc_" + axis + "_" + k)
        if (not 0 < pid("ang_out_limit") <= 20 or not 0 < pid("omg_out_limit") <= WIRE_LIMIT
                or min(pid(k) for k in ("ang_p", "omg_p", "omg_i", "omg_d", "omg_i_limit")) < 0
                or not 0 <= mb("wo") < 120 or not 0 <= mb("torque_max") <= WIRE_LIMIT):
            raise ValueError(f"Unsafe {axis} gains, limits or ESO bandwidth")
        if p.flags & bit and (min(mb("kp"), mb("b"), mb("tc"), p.mbc_base_tau) < 0 or
                              min(mb("torque_max"), mb("kd"), mb("wmax"), p.mbc_fric_eps) <= 0):
            raise ValueError(f"Invalid {axis} MBC")
    if p.flags & 1 and p.mbc_j_pit <= 0:
        raise ValueError("Invalid pitch inertia")
    if p.flags & 2 or p.flags & 1 and (p.flags & 4 or p.mbc_pit_yaw_acc):
        if p.mbc_j_yaw0 <= math.hypot(p.mbc_j_yaw_c2, p.mbc_j_yaw_s2):
            raise ValueError("Invalid yaw inertia")


def axis_for(kind):
    return "pit" if TrajKind(kind).name.startswith("PITCH") else "yaw"


def trajectory(c):
    """Return duration and an analytic (offset, rate, acceleration) sampler."""
    kind = TrajKind(c.kind)
    amp = c.pit_amp if axis_for(kind) == "pit" else c.yaw_amp
    if (not kind or not all(math.isfinite(getattr(c, k)) for k, _ in c._fields_)
            or not .001 <= amp or not 0 <= c.pit_amp <= .5 or not 0 <= c.yaw_amp <= 2
            or not 0 <= c.speed <= 6 or not 0 <= c.accel <= 40 or not 0 <= c.freq_hz <= 6
            or not 0 <= c.settle_s <= 5 or not 0 <= c.hold_s <= 5 or c.pit_margin_rad < .05
            or not 0 < c.max_duration_s <= 30 or not 0 < c.max_pit_err_rad <= .5
            or not 0 < c.max_yaw_err_rad <= 1 or not 1 <= c.cycles <= 20
            or not c.capture_decim or c.flags & ~3):
        raise ValueError("Invalid trajectory")
    if kind.name.endswith("SINE"):
        w = math.tau*c.freq_hz
        if c.freq_hz < .05 or w*amp > 6 or w*w*amp > 40:
            raise ValueError("Unsafe sine frequency, speed or acceleration")
        duration = c.cycles / c.freq_hz
        def sine(t):
            if t >= duration:
                return amp, 0., 0.
            q = amp*math.cos(w*t)
            return q, -amp*w*math.sin(w*t), -q*w*w
        return duration, sine
    if kind.name.endswith("STEP"):
        if c.hold_s < .01999999:
            raise ValueError("Step hold too short")
        duration = 3*c.cycles*c.hold_s
        def step(t):
            leg = int((t + 1e-7) / c.hold_s)
            return ((amp, -amp, 0.)[leg % 3] if leg < 3*c.cycles else 0.), 0., 0.
        return duration, step
    if c.speed < .00999999 or c.accel < .1:
        raise ValueError("Invalid trapezoid speed or acceleration")
    a = c.accel
    if kind == TrajKind.YAW_TRAP:
        if amp < .01999999:
            raise ValueError("Insufficient braking distance")
        dv = a*.015
        amp -= min(c.speed, math.sqrt(dv*dv + 2*a*(amp-.01))-dv)*.015 + .01
    legs, duration, start = [], 0., 0.
    for end in [amp, -amp]*c.cycles + [0.]:
        distance = abs(end-start)
        v = min(c.speed, math.sqrt(a*distance))
        ramp = v/a
        duration += distance/v + ramp
        legs.append((duration, start, end, ramp, v, 1 if end > start else -1))
        start = end

    def trap(t):
        prev = 0.
        for stop, start, end, ramp, v, sign in legs:
            if t < stop:
                local, left = t-prev, stop-t
                if local < ramp:
                    return start + sign*a*local**2/2, sign*a*local, sign*a
                if left <= ramp:
                    return end - sign*a*left**2/2, sign*a*left, -sign*a
                return start + sign*v*(local-ramp/2), sign*v, 0.
            prev = stop
        return 0., 0., 0.
    return duration, trap


def _clip(x, limit):
    return limit if x > limit else -limit if x < -limit else x


def _inertia(j0, jc, js, pitch):
    s, c = math.sin(2*pitch), math.cos(2*pitch)
    return j0 + jc*c + js*s, 2*(js*c - jc*s)


class _Axis:
    def __init__(self, p, axis):
        self.yaw = axis == "yaw"
        self.enabled = p.flags & (2 if self.yaw else 1)
        for k in PARAM_FIELDS:
            for prefix in (axis + "_", "mbc_" + axis + "_"):
                if k.startswith(prefix):
                    setattr(self, k[len(prefix):], getattr(p, k))
        self.j = getattr(p, "j_" + axis)
        self.eps = p.mbc_fric_eps
        self.integral = self.last_fb = self.last_sp = self.base = 0.
        self.z1 = None
        self.z2 = self.acc = 0.

    def drag(self, w):
        return self.b*w + self.tc*math.tanh(w/self.eps)

    def control(self, error, w, v, a, analytic, j, extra, friction_ff=False):
        if self.enabled:
            if self.z1 is None:
                self.z1 = w
            e = w - self.z1
            self.z1 += DT*(self.acc + self.z2 + 2*self.wo*e)
            self.z2 = _clip(self.z2 + DT*self.wo**2*e, 2*self.torque_max/j)
            sp = _clip(self.kp/self.kd*error, self.wmax) + v
            extra += self.drag(sp - self.base)
            req = _clip(j*(a + self.kd*(sp-w) - self.z2) + extra, self.torque_max)
            self.acc = (req - extra)/j
            return req, abs(req) >= self.torque_max

        sp = _clip(self.ang_p*error, self.ang_out_limit) + v
        stop = self.yaw and abs(sp) <= .01
        if stop or self.yaw and sp*self.last_sp < 0:
            self.integral = 0.
        prev = self.integral
        pd = self.omg_p*(sp-w) - self.omg_d*(w-self.last_fb)/DT
        ki, limit = self.omg_i, self.omg_out_limit
        if ki > 1e-6 and self.omg_i_limit > 1e-6:
            cand = _clip(prev + (sp-w)*DT, self.omg_i_limit)
            after = abs(pd + ki*cand)
            if after <= limit or after < abs(pd + ki*prev):
                self.integral = cand
        fb = _clip(pd + ki*self.integral, limit)
        if stop:
            self.integral = 0.
        ff = self.j*_clip(a if analytic else (sp-self.last_sp)/DT, 200.)
        if friction_ff:  # Offline ablation only. No PID friction field in Helm.
            ff += self.drag(sp)
        req = fb + ff + extra
        if abs(req) > LIMIT and req*(self.integral-prev) > 0:
            req += ki*(prev-self.integral)
            self.integral = prev
        self.last_fb, self.last_sp = w, sp
        return req, abs(fb) >= limit or abs(req) > LIMIT


def _quant(x, scale):
    return int(_clip(x*scale, 32767) + math.copysign(.5, x))


def simulate(config, params=None, plant=Plant(), *, seed=0, friction_ff=False,
             dry_run=False, safe_bounds=None):
    """Simulate a closed-loop trial. Set dry_run explicitly for a motor-free rehearsal.

    The simulated unit starts at the initial setpoint (center for steps), settles
    before capture and returns all requested samples without an SRAM size cap.
    """
    p = params or factory_params()
    validate_param(p)
    c = config
    duration, sample = trajectory(c)
    pitch = axis_for(c.kind) == "pit"
    analytic = not TrajKind(c.kind).name.endswith("STEP")
    x, y = _Axis(p, "pit"), _Axis(p, "yaw")
    m = plant
    delay = deque([(0., 0.)]*int(m.delay_ms))
    k = 1 - math.exp(-DT/m.tau_act_s) if m.tau_act_s else 1.
    q0 = sample(0)[0] if analytic else 0.
    pit, yaw = c.pit_center + (q0 if pitch else 0.), 0. if pitch else q0
    wp = wy = up = uy = 0.
    sat = 0
    start = round(c.settle_s/DT)
    count = min(math.ceil((duration+c.hold_s)/DT-1e-4), round(c.max_duration_s/DT)+1)
    noise = np.random.default_rng(seed).normal(0, m.sensor_noise, (count+start, 4)).tolist()
    frames = np.zeros(1 + (count-1)//c.capture_decim, dtype=SAMPLE)
    flags = int(Flag.MOTOR_OK | Flag.HEARTBEAT_OK) | IDENT | (DRY_RUN if dry_run else 1)
    flags |= (p.flags & 3) << 6
    written = 0
    last_pit = None
    helm = _helm()
    for i in range(-start, count):
        q, v, a = (q0, 0., 0.) if i < 0 else sample(i*DT)
        pr, yr = (c.pit_center + q, 0.) if pitch else (c.pit_center, q)
        n1, n2, n3, n4 = noise[i+start]
        pm, ym = pit + .01*n1, math.remainder(yaw + .01*n2, math.tau)
        gy, gz = wp+n3, wy*math.cos(pit)+n4
        wz = gz/max(.2, math.cos(pm))
        ep, ey = pr-pm, math.remainder(yr-ym, math.tau)
        fault = AbortReason.NONE
        if (i+start)*DT >= c.max_duration_s:
            fault = AbortReason.HARD_TIMEOUT
        elif not dry_run:
            if safe_bounds and not safe_bounds[0]-.02 <= pm <= safe_bounds[1]+.02:
                fault = AbortReason.SOFT_LIMIT
            elif sat >= 300:
                fault = AbortReason.SUSTAINED_SAT
            elif abs(ep) > c.max_pit_err_rad or abs(ey) > c.max_yaw_err_rad:
                fault = AbortReason.TRACKING_ERROR
        tick_flags = flags
        rp = ry = 0.
        if fault:
            tick_flags = (flags & ~1) | int(Flag.FAULT)
        elif not dry_run:
            jy, dj = _inertia(p.mbc_j_yaw0, p.mbc_j_yaw_c2, p.mbc_j_yaw_s2, pm)
            if p.mbc_base_tau > 0:
                alpha = DT/(p.mbc_base_tau+DT)
                joint = gy if last_pit is None else math.remainder(pit-last_pit, math.tau)/DT
                last_pit = pit
                x.base += alpha*(gy-joint-x.base)
                y.base += alpha*(wz-wy-y.base)
            coriolis = dj*gy*wz if p.flags & 4 else 0.
            ry, ys = y.control(ey, wz, 0. if pitch else v, 0. if pitch else a, analytic,
                               jy, coriolis if y.enabled else wy*p.yaw_k)
            extra = -p.pit_lc*math.sin(pm + p.pit_theta)
            if x.enabled:
                if p.flags & 4:
                    extra -= .5*dj*wz*wz
                if p.mbc_pit_yaw_acc:
                    ay = y.acc if y.enabled else (ry-y.drag(wz-y.base)-coriolis)/jy
                    extra += p.mbc_pit_yaw_acc*ay
            rp, ps = x.control(ep, gy, v if pitch else 0., a if pitch else 0., analytic,
                               p.mbc_j_pit, extra, friction_ff)
            tick_flags |= (2 if ps else 0) | (4 if ys else 0)
        pe, ye = _clip(rp, LIMIT), _clip(ry, LIMIT)
        if fault or (i >= 0 and i % c.capture_decim == 0):
            seq = max(i, 0)
            frames[written] = (seq, seq*1000, 0, tick_flags, pr, yr, pm, ym, gy, gz, pe, ye,
                               _quant(rp, 4000), _quant(ry, 4000), _quant(up, 8000),
                               _quant(uy, 8000), round((pit+helm["pit_zero"])*8192/math.tau) % 8192,
                               round((yaw+helm["yaw_zero"])*8192/math.tau) % 8192,
                               _quant(wp, 1000), _quant(wy, 1000), 1000,
                               int(not dry_run and not fault), int(fault))
            written += 1
        if fault:
            break
        if dry_run:
            continue
        sat = sat+1 if max(abs(pe), abs(ye)) >= 2.20 else 0
        delay.append((pe, ye))
        dp, dy = delay.popleft()
        up += k*(dp-up)
        uy += k*(dy-uy)
        jy, dj = _inertia(m.j_yaw0, m.j_yaw_c2, m.j_yaw_s2, pit)
        ay = (uy-dj*wp*wy-m.yaw_b*wy-m.yaw_tc*math.tanh(wy/m.fric_eps))/jy
        ap = (up + .5*dj*wy*wy - m.pit_yaw_acc*ay + m.pit_lc*math.sin(pit+m.pit_theta)
              - m.pit_b*wp - m.pit_tc*math.tanh(wp/m.fric_eps))/m.j_pit
        pit += DT*(wp + DT*ap/2)
        yaw += DT*(wy + DT*ay/2)
        wp += DT*ap
        wy += DT*ay
    return frames[:written]
