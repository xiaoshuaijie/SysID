"""Bounded coordinate search and transactional trial execution."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

import numpy as np

from .decode import Flag, SAMPLE, decode
from .dry_run_check import wait_heartbeat
from .metrics import compute_metrics
from .sim import (DRY_RUN, IDENT, Plant, axis_for, factory_params, simulate, trajectory,
                  validate_param)
from .swd_mailbox import (AbortReason, CaptureState, Heartbeat, IdentFlag, IdentState,
                          MASK32, Opcode, RcSwitch, Slot, TrajConfig, TrajKind)


def fields(obj):
    return {k: getattr(obj, k) for k, _ in obj._fields_}


def clean(value):
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [clean(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def save_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(clean(data), indent=2, allow_nan=False), encoding="utf-8")
    tmp.replace(path)


def benchmarks(center=0., conservative=False):
    return [TrajConfig(k, flags=2, pit_center=center, pit_amp=.025 if conservative else .05,
                       yaw_amp=.04 if conservative else .08, speed=.25, accel=2,
                       freq_hz=.6 if conservative else 1., hold_s=.4)
            for k in (TrajKind.PITCH_STEP, TrajKind.YAW_STEP, TrajKind.PITCH_SINE, TrajKind.YAW_SINE)]


def precheck(s, config=None):
    if (s.ident_state not in (IdentState.DISARMED, IdentState.CAPTURE_READY)
            or s.gimbal_mode or s.guard_fault or s.capture_state == CaptureState.RECORDING):
        raise RuntimeError("Need RELAX, healthy idle Ident and no running capture")
    if not (s.ident_flags & IdentFlag.RC_ONLINE and s.ident_flags & IdentFlag.STICKS_CENTERED
            and (s.rc_sw_l == s.rc_sw_r == RcSwitch.TOP or
                 s.rc_sw_l == RcSwitch.MID and 1 <= s.rc_sw_r <= 3)):
        raise RuntimeError("Check RC link, centered sticks and switches")
    lo, hi = s.safe_pit_lo, s.safe_pit_hi
    if not .1 < hi-lo < math.pi:
        raise RuntimeError("Invalid safe pitch bounds")
    if config is not None:
        c = config
        span = (c.pit_amp if axis_for(c.kind) == "pit" else 0.) + max(0., c.pit_margin_rad-.05)
        if not lo+span < c.pit_center < hi-span:
            raise ValueError("Trajectory outside safe pitch bounds")
        duration, _ = trajectory(c)
        if not c.flags & 2 or duration+c.hold_s > 4.096*c.capture_decim:
            raise ValueError("Enable capture and increase decimation to fit SRAM")
        if duration+c.hold_s+c.settle_s+.1 >= c.max_duration_s:
            raise ValueError("Trajectory exceeds timeout")


def hardware_capture(mailbox, c):
    """Execute a single guarded trial. Never retry motion after a link failure."""
    dry = bool(c.flags & 1)
    precheck(mailbox.status(), c)
    with Heartbeat(mailbox) as beat:
        initial = wait_heartbeat(mailbox)
        precheck(initial, c)
        if beat.error:
            raise RuntimeError("Heartbeat transport failed") from beat.error
        deadline = time.monotonic()+c.max_duration_s+2
        try:
            s = mailbox.start_trajectory(c)
            while True:
                if beat.error:
                    raise RuntimeError("Heartbeat transport failed") from beat.error
                if s.ident_abort_reason or s.ident_state == IdentState.FAULT_LATCHED:
                    raise RuntimeError("Ident abort " + AbortReason(s.ident_abort_reason).name)
                if (s.guard_fault or not s.heartbeat_alive or
                        bool(s.ident_flags & IdentFlag.DRY_RUN) != dry or
                        dry and (s.gimbal_mode or s.ident_flags & IdentFlag.TAKEOVER_ACTIVE)):
                    raise RuntimeError("Unsafe Ident or heartbeat state")
                if s.ident_state == IdentState.CAPTURE_READY:
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError("Trajectory did not finish")
                time.sleep(.02)
                s = mailbox.status()
        except BaseException:
            if IdentState.PRECHECK <= mailbox.status().ident_state <= IdentState.HOLD:
                mailbox.abort_trajectory()
            raise
    if beat.error:
        raise RuntimeError("Heartbeat transport failed") from beat.error
    if (s.gimbal_mode or s.capture_state != CaptureState.FROZEN or s.capture_dropped
            or s.capture_id != (initial.capture_id+1) & MASK32
            or s.capture_decim != c.capture_decim or not 1 <= s.capture_frames <= 4096):
        raise RuntimeError("Missing or damaged Ident capture")
    size = s.capture_frames*SAMPLE.itemsize
    raw = mailbox.client.dump_image(mailbox.capture_address, size)
    after = mailbox.status()
    if len(raw) != size or any(getattr(after, k) != getattr(s, k) for k in (
            "capture_state", "capture_id", "capture_crc32", "capture_frames", "active_slot",
            "ident_state", "guard_fault", "gimbal_mode", "ident_abort_reason")):
        raise RuntimeError("Capture changed during readout")
    data = decode(raw, s.capture_crc32, c.capture_decim)
    f = data["frames"]
    if data["gaps"].size or np.any((f["flags"] & IDENT) == 0):
        raise RuntimeError("Discontinuous or non-Ident capture")
    if dry:
        if (np.any(f["flags"] & int(Flag.ACTIVE)) or np.any((f["flags"] & DRY_RUN) == 0)
                or any(np.any(f[k]) for k in ("mode", "u_pit_req_q", "u_yaw_req_q",
                                             "u_pit_eff", "u_yaw_eff"))):
            raise RuntimeError("Dry-run output violation")
    elif np.any(f["flags"] & DRY_RUN):
        raise RuntimeError("Unexpected rehearsal frames")
    data["capture_id"] = s.capture_id
    return data


def score(frames, config):
    axis = axis_for(config.kind)
    m = compute_metrics(frames, axis, config.kind)
    other = compute_metrics(frames, "yaw" if axis == "pit" else "pit")
    if other["guard_fault"]:
        m.update(guard_fault=True, aborted=True, cost=math.inf)
    for key in ("sat_veto", "oscillation_veto", "chatter_veto"):
        if other[key]:
            m["cross_"+key] = True
            m["cost"] = math.inf
    return m


class TrialRunner:
    def __init__(self, output=None, prescreen=None):
        self.output = Path(output) if output else None
        self.history = []
        self.prescreen = prescreen
        self.best_cost = math.inf

    def _log(self, entry):
        self.history.append(entry)
        if self.output:
            save_json(self.output/"trials.json", self.history)
            save_json(self.output/"best.json", fields(self.last_good))

    def measure(self, configs):
        results = []
        for c in configs:
            frames = self.capture(c)
            result = score(frames, c)
            results.append(result)
            if not math.isfinite(result["cost"]):
                return math.inf, results
        return sum(r["cost"] for r in results)/len(results), results

    def run_trial(self, params, configs, label="candidate", *, baseline=False):
        if isinstance(configs, TrajConfig):
            configs = [configs]
        entry = dict(label=label, params=fields(params), configs=list(map(fields, configs)),
                     cost=math.inf, promoted=False, rolled_back=False)
        staged = False
        try:
            validate_param(params)
            if not configs or any(c.flags != 2 for c in configs):
                raise ValueError("Tuning requires closed-loop capture")
            if baseline:
                if bytes(self.read_active()) != bytes(params):
                    raise RuntimeError("Baseline readback mismatch")
            else:
                if self.prescreen:
                    preview = self.prescreen.run_trial(params, configs, "pre-screen")
                    if not math.isfinite(preview):
                        entry["rejected"] = "simulation veto"
                        return math.inf
                staged = True
                self.stage(params)
            cost, entry["metrics"] = self.measure(configs)
            entry["cost"] = cost
            if baseline:
                self.best_cost = cost
            elif cost < self.best_cost:
                self.promote(params)
                staged = False
                entry["promoted"] = True
                self.best_cost = cost
            return cost
        except BaseException as exc:
            entry["error"] = repr(exc)
            raise
        finally:
            try:
                if staged:
                    self.rollback()
                    entry["rolled_back"] = True
            except BaseException as exc:
                entry["rollback_error"] = repr(exc)
                raise
            finally:
                self._log(entry)


class SimTrialRunner(TrialRunner):
    def __init__(self, factory=None, plant=Plant(), output=None):
        super().__init__(output)
        self.plant = plant
        self.factory = (factory or factory_params()).copy()
        self.last_good = self.factory.copy()
        self.active_slot = Slot.FACTORY
        self.candidate = None

    def read_active(self):
        return (self.factory, self.last_good, self.candidate)[self.active_slot].copy()

    def stage(self, p):
        self.candidate = p.copy()
        self.active_slot = Slot.CANDIDATE

    def promote(self, p):
        self.last_good = p.copy()
        self.active_slot = Slot.LAST_GOOD

    def rollback(self):
        self.active_slot = Slot.LAST_GOOD

    def capture(self, c):
        return simulate(c, self.read_active(), self.plant)


class HardwareTrialRunner(TrialRunner):
    """Identify the actual rollback target before staging a new candidate."""
    def __init__(self, mailbox, output=None, prescreen=None):
        super().__init__(output, prescreen)
        self.mailbox = mailbox
        s = mailbox.status()
        precheck(s)
        if s.active_slot == Slot.CANDIDATE:
            raise RuntimeError("Existing candidate pending review")
        if s.active_slot == Slot.FACTORY:
            mailbox.command(Opcode.ROLLBACK_LAST_GOOD)
        self.last_good = self.read_active()
        self._verify(Slot.LAST_GOOD, self.last_good)

    def read_active(self):
        return self.mailbox.read_active()

    def _verify(self, slot, p):
        if self.mailbox.status().active_slot != slot or bytes(self.read_active()) != bytes(p):
            raise RuntimeError(f"Unverified {slot.name} slot or parameter readback")

    def stage(self, p):
        precheck(self.mailbox.status())
        self._verify(Slot.LAST_GOOD, self.last_good)
        self.mailbox.command(Opcode.APPLY_CANDIDATE, param=p)
        self._verify(Slot.CANDIDATE, p)

    def promote(self, p):
        precheck(self.mailbox.status())
        self._verify(Slot.CANDIDATE, p)
        self.mailbox.command(Opcode.PROMOTE_LAST_GOOD)
        self._verify(Slot.LAST_GOOD, p)
        self.last_good = p.copy()

    def rollback(self):
        mb = self.mailbox
        s = mb.status()
        if IdentState.PRECHECK <= s.ident_state <= IdentState.HOLD:
            mb.abort_trajectory()
            s = mb.status()
        if s.active_slot != Slot.LAST_GOOD:
            if s.gimbal_mode:
                raise RuntimeError("Rollback requires RELAX")
            if s.ident_state == IdentState.FAULT_LATCHED:
                # Slot writes are forbidden while latched. Leave recovery explicit.
                raise RuntimeError("Fault latched, inspect before apply-param --clear-fault --rollback")
            mb.command(Opcode.ROLLBACK_LAST_GOOD)
        self._verify(Slot.LAST_GOOD, self.last_good)

    def capture(self, c):
        return hardware_capture(self.mailbox, c)["frames"]


@dataclass
class TuneResult:
    params: object
    baseline_cost: float
    cost: float
    history: list


PID_BOUNDS = dict(omg_p=(.05, 1.6), omg_i=(0., 3.), ang_p=(2., 26.),
                  ang_out_limit=(.5, 12.))
MBC_BOUNDS = dict(wn=(8., 36.), zeta=(.55, 1.25), wmax=(1., 10.))


def _pattern(runner, configs, label, start, bounds, build, rounds, cost):
    point = dict(start)
    for k, (lo, hi) in bounds.items():
        if not 0 <= lo < hi or not math.isfinite(hi):
            raise ValueError(f"Bad bounds for {k}")
        point[k] = min(hi, max(lo, point[k]))
    if point != start:
        cost = runner.run_trial(build(point), configs, label + " bounded start")
    for n in range(rounds):
        for k, (lo, hi) in bounds.items():
            old = point[k]
            step = (hi-lo)*.25*(.65**n)
            for val in (min(hi, old+step), max(lo, old-step)):
                if val == old:
                    continue
                trial = dict(point, **{k: val})
                metric = runner.run_trial(build(trial), configs, f"{label} {k}")
                if metric < cost:
                    point, cost = trial, metric
                    break
    return point, cost


def _start(runner, configs, rounds):
    if rounds < 1:
        raise ValueError("Expected at least one search round")
    cost = runner.run_trial(runner.read_active(), configs, "baseline", baseline=True)
    if not math.isfinite(cost):
        raise RuntimeError("Unsafe baseline, tuning stopped")
    return cost


def tune_pid(runner, configs=None, *, axes=("pit", "yaw"), rounds=2, bounds=None):
    configs = configs or benchmarks()
    if runner.read_active().flags & 3:
        raise ValueError("Phase A requires a PID baseline")
    limits = {**PID_BOUNDS, **(bounds or {})}
    initial = _start(runner, configs, rounds)
    for loop in ("omg", "ang"):
        for axis in axes:
            p = runner.last_good
            space = {k: limits[k] for k in PID_BOUNDS if k.startswith(loop)}
            start = {k: getattr(p, axis+"_"+k) for k in space}
            def build(point):
                return p.copy(**{axis+"_"+k: v for k, v in point.items()})
            _pattern(runner, configs, axis+" "+loop, start, space, build, rounds, runner.best_cost)
    return TuneResult(runner.last_good.copy(), initial, runner.best_cost, runner.history)


def tune_mbc(runner, model, configs=None, *, axes=("pit", "yaw"), rounds=2, bounds=None):
    if not axes or len(set(axes)) != len(axes) or not set(axes) <= {"pit", "yaw"}:
        raise ValueError("Expected unique MBC axes pit and/or yaw")
    configs = configs or benchmarks()
    limits = {**MBC_BOUNDS, **(bounds or {})}
    initial = _start(runner, configs, rounds)
    flags = sum({"pit": 1, "yaw": 2}[a] for a in axes)
    if flags == 3:
        flags |= runner.last_good.MBC_COUPLING
    p = model.to_param(runner.last_good).copy(flags=flags, mbc_pit_wo=0, mbc_yaw_wo=0)
    cost = runner.run_trial(p, configs, "MBC wo=0")
    for axis in axes:
        prefix = "mbc_"+axis+"_"
        def build(point):
            wn = point["wn"]
            return p.copy(**{prefix+"kp": wn**2, prefix+"kd": 2*point["zeta"]*wn,
                             prefix+"wmax": point["wmax"]})
        wn = math.sqrt(getattr(p, prefix+"kp"))
        start = dict(wn=wn, zeta=getattr(p, prefix+"kd")/(2*wn) if wn else .8,
                     wmax=getattr(p, prefix+"wmax"))
        point, cost = _pattern(runner, configs, axis+" MBC", start, limits, build, rounds, cost)
        p = build(point)
    if runner.last_good.flags == flags and cost <= runner.best_cost:
        for wo in (10, 20, 30, 45, 60):
            trial = runner.last_good.copy(**{"mbc_"+a+"_wo": wo for a in axes})
            score_now = runner.run_trial(trial, configs, f"ESO wo={wo}")
            if score_now >= cost:
                break
            cost = score_now
    return TuneResult(runner.last_good.copy(), initial, runner.best_cost, runner.history)
