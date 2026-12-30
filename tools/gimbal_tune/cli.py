"""Guarded gimbal trials and offline identification. Hardware runs require a
secured rig, a warmed-up Ident target in RELAX and an operator at the remote.
Faults remain latched until explicitly cleared. Use --sim for offline trials.
"""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import zlib

import numpy as np

from . import autotune as tune
from .capture import save_capture
from .decode import decode
from .dry_run_check import status_line
from .fit_models import (GravityFitResult, IdentModel, fit_pitch_dynamics,
                         fit_pitch_gravity, fit_yaw_dynamics)
from .openocd_client import open_session, resolve_symbols
from .report import (load_group, load_param, read_json, render_ab_report, render_diagnostics,
                     render_helm_yaml_snippet, select_group)
from .sim import Plant, axis_for, factory_params, simulate, trajectory, validate_param
from .swd_mailbox import IdentState, Mailbox, Opcode, Slot, TrajConfig, TrajKind


def _parser():
    # Suppress subparser defaults so connection options work on either side of the verb.
    connection = argparse.ArgumentParser(add_help=False, argument_default=argparse.SUPPRESS)
    connection.add_argument("--elf")
    connection.add_argument("--nm")
    connection.add_argument("--host")
    connection.add_argument("--port", "--tcl-port", type=int)
    connection.add_argument("--openocd-cfg")
    connection.add_argument("--tcp", action="store_true")
    parser = argparse.ArgumentParser(description=__doc__, parents=[connection], allow_abbrev=False)
    commands = parser.add_subparsers(dest="command", required=True)

    def hardware(name, help_text):
        return commands.add_parser(name, parents=[connection], help=help_text, allow_abbrev=False)

    status = hardware("status", "show mailbox health, slot and controller parameters")
    apply = hardware("apply-param", "stage, promote or recover RAM parameters in RELAX")
    for p in (status, apply):
        p.add_argument("--clear-fault", action="store_true", help="explicitly clear a latched fault")
    action = apply.add_mutually_exclusive_group()
    action.add_argument("--from-json", type=Path, help="full controller parameters or summary")
    action.add_argument("--model-json", type=Path, help="overlay identified fields onto last_good")
    action.add_argument("--rollback", action="store_true")
    action.add_argument("--restore-factory", action="store_true")
    apply.add_argument("--gravity-only", action="store_true",
                       help="only overlay pit_lc and pit_theta onto last_good")
    apply.add_argument("--promote", action="store_true", help="commit the candidate to last_good")

    run = hardware("run-traj", "record one bounded trajectory")
    base = hardware("baseline", "record the four standard benchmarks")
    pid = hardware("tune-pid", "tune inner then outer PID loops")
    mbc = hardware("tune-mbc", "tune state feedback then increase ESO bandwidth")
    for p in (run, base, pid, mbc):
        p.add_argument("--sim", action="store_true", help="simulate without connecting")
        p.add_argument("--pit-center", type=float, help="radians, default safe midpoint (0 in sim)")
        p.add_argument("--output", required=True, type=Path, help="session directory")
        if p != run:
            p.add_argument("--conservative", action="store_true")
            p.add_argument("--label", help="group name, default output directory name")
        if p in (pid, mbc):
            p.add_argument("--axes", nargs="+", default=["pit", "yaw"], help="pit, yaw or both")
            p.add_argument("--rounds", type=int, default=2)
        else:
            p.add_argument("--param-json", type=Path, help="simulation controller parameters")
    pid.add_argument("--no-prescreen", action="store_true")
    mbc.set_defaults(no_prescreen=False)
    mbc.add_argument("--model", required=True, type=Path)
    run.add_argument("--kind", required=True, type=str.upper, choices=[k.name for k in TrajKind if k])
    run.add_argument("--dry-run", action="store_true", help="rehearse with zero motor output")
    run.add_argument("--cycles", type=int, default=1)
    run.add_argument("--decim", type=int, help="capture every Nth frame (default 5 for sweep, else 1)")
    for name, default in (("amp", None), ("pit-amp", None), ("yaw-amp", None),
                          ("speed", None), ("accel", 5.), ("freq-hz", 1.), ("settle-s", .3),
                          ("hold-s", .3), ("max-duration-s", 30.), ("pit-margin", .05),
                          ("max-pit-err", .2), ("max-yaw-err", .4)):
        run.add_argument("--" + name, type=float, default=default)

    fit = commands.add_parser("fit", help="fit gravity, then optional pitch and yaw dynamics")
    gravity = fit.add_mutually_exclusive_group(required=True)
    gravity.add_argument("--sweep", type=Path, nargs="+", action="extend",
                         help="pitch sweeps (use NPZ to retain CRC and decimation)")
    gravity.add_argument("--gravity-json", type=Path)
    for name in ("sine", "trap"):
        fit.add_argument("--" + name, type=Path, nargs="+", action="extend")
    fit.add_argument("--fric-eps", type=float)
    fit.add_argument("--no-search-lag", action="store_true")
    fit.add_argument("--output", type=Path, required=True)

    ab = commands.add_parser("ab-report", help="compare two or more benchmark sessions")
    ab.add_argument("paths", nargs="*", type=Path)
    ab.add_argument("--group", action="append", default=[], metavar="LABEL=PATH")
    ab.add_argument("--model", type=Path)
    ab.add_argument("--trials", type=Path, action="append")
    ab.add_argument("--selected", help="group label, default lowest eligible cost")
    ab.add_argument("--output", type=Path, help="Markdown file (default stdout)")
    ab.add_argument("--yaml-out", type=Path)
    return parser


def _write(path, text):
    configs = Path(__file__).resolve().parents[3] / "User"
    if path.resolve() in (configs / "helm.yaml", configs / "helm_auto.yaml"):
        raise ValueError("Choose a separate export file to preserve both Helm configurations")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def _gravity(data):
    values = data.get("gravity", data).copy()
    values.pop("fric_eps", None)
    if values["cond"] is None:
        values["cond"] = math.inf
    return GravityFitResult(**values)


def _fit(args):
    saved = read_json(args.gravity_json) if args.gravity_json else {}
    eps = args.fric_eps if args.fric_eps is not None else saved.get("fric_eps", .15)
    if not math.isfinite(eps) or eps <= 0:
        raise ValueError("Expected a finite positive --fric-eps")
    gravity = fit_pitch_gravity(args.sweep, eps) if args.sweep else _gravity(saved)
    data = dict(gravity=asdict(gravity), fric_eps=eps)
    out = args.output
    tune.save_json(out / "gravity.json", data)
    if args.sine:
        data["pitch"] = asdict(fit_pitch_dynamics(args.sine, gravity, eps,
                                                  search_lag=not args.no_search_lag))
    if args.trap:
        data["yaw"] = asdict(fit_yaw_dynamics(args.trap, eps, search_lag=not args.no_search_lag))
    tune.save_json(out / "model.json", data)
    report = render_diagnostics(data)
    _write(out / "fit_report.md", "# Gimbal identification\n\n" + report + "\n")
    print(report)
    if args.sine and args.trap:
        model = IdentModel.from_dict(data)
        _write(out / "helm_snippet.yaml", render_helm_yaml_snippet(factory_params(), model))


def _report(args):
    groups = []
    for spec in args.group:
        label, sep, path = spec.partition("=")
        if not (label and sep and path):
            raise ValueError("Expected --group LABEL=PATH")
        groups.append(load_group(path, label))
    groups.extend(load_group(path) for path in args.paths)
    model = read_json(args.model) if args.model else None
    trials = [t for path in args.trials for t in read_json(path)] if args.trials else None
    report = render_ab_report(groups, model=model, trials=trials, selected_group=args.selected)
    if args.output:
        _write(args.output, report)
    else:
        print(report, end="")
    if args.yaml_out:
        selected = select_group(groups, args.selected)
        _write(args.yaml_out, render_helm_yaml_snippet(selected["params"]))


def _status(mb):
    s = mb.status()
    print(status_line(s), "active_slot=" + Slot(s.active_slot).name)
    print(json.dumps(tune.fields(mb.read_active()), indent=2))


def _stage(args, mb):
    if args.gravity_only:
        data = read_json(args.model_json or args.from_json)
        gravity = data.get("gravity", data.get("params", data))
        updates = {k: gravity[k] for k in ("pit_lc", "pit_theta")}
        runner = tune.HardwareTrialRunner(mb)
        param = runner.last_good.copy(**updates)
    elif args.from_json:
        param = load_param(args.from_json)
        runner = tune.HardwareTrialRunner(mb)
    else:
        model = IdentModel.from_dict(read_json(args.model_json))
        runner = tune.HardwareTrialRunner(mb)
        param = model.to_param(runner.last_good)
    validate_param(param)
    try:
        runner.stage(param)
        if args.promote:
            runner.promote(param)
    except BaseException:
        runner.rollback()
        raise


def _apply(args, mb):
    s = mb.status()
    tune.precheck(s)
    if args.rollback or args.restore_factory:
        slot = Slot.FACTORY if args.restore_factory else Slot.LAST_GOOD
        mb.command(Opcode.RESTORE_FACTORY if args.restore_factory else Opcode.ROLLBACK_LAST_GOOD)
        if mb.status().active_slot != slot:
            raise RuntimeError(f"Expected {slot.name} after slot recovery")
        validate_param(mb.read_active())
    elif args.from_json or args.model_json:
        _stage(args, mb)
    elif args.promote:
        if s.active_slot != Slot.CANDIDATE:
            raise RuntimeError("No active candidate to promote")
        p = mb.read_active()
        validate_param(p)
        tune.precheck(mb.status())
        mb.command(Opcode.PROMOTE_LAST_GOOD)
        if mb.status().active_slot != Slot.LAST_GOOD or bytes(mb.read_active()) != bytes(p):
            raise RuntimeError("Promotion readback failed")


def _config(args, center):
    kind = TrajKind[args.kind]
    sweep = kind == TrajKind.PITCH_SWEEP
    amps = {"pit": args.pit_amp, "yaw": args.yaw_amp}
    axis = axis_for(kind)
    if args.amp is not None:
        if amps[axis] is not None:
            raise ValueError(f"Choose either --amp or --{axis}-amp")
        amps[axis] = args.amp
    return TrajConfig(kind, cycles=args.cycles, flags=2 | int(args.dry_run),
                      capture_decim=args.decim if args.decim is not None else (5 if sweep else 1),
                      pit_center=center, pit_amp=.05 if amps["pit"] is None else amps["pit"],
                      yaw_amp=.1 if amps["yaw"] is None else amps["yaw"],
                      speed=args.speed if args.speed is not None else (.07 if sweep else .5),
                      accel=args.accel, freq_hz=args.freq_hz, hold_s=args.hold_s,
                      settle_s=args.settle_s, max_duration_s=args.max_duration_s,
                      pit_margin_rad=args.pit_margin, max_pit_err_rad=args.max_pit_err,
                      max_yaw_err_rad=args.max_yaw_err)


def _record(mb, param, config, output):
    dry = bool(config.flags & TrajConfig.FLAG_DRY_RUN)
    name = TrajKind(config.kind).name
    if mb is None:
        raw = simulate(config, param, dry_run=dry).tobytes()
        data = decode(raw, zlib.crc32(raw), config.capture_decim)
    else:
        if bytes(mb.read_active()) != bytes(param):
            raise RuntimeError("Parameters changed before capture")
        data = tune.hardware_capture(mb, config)
    save_capture(data, output / name)
    f = data["frames"]
    dt, torque = f["sample_dt_us"], data["pit_fb_torque"]
    print(f"{name} frames={len(f)} sample_dt_us min/median/max="
          f"{dt.min()}/{np.median(dt):g}/{dt.max()} "
          f"max |u_pit_eff|={abs(f['u_pit_eff']).max():.6g} "
          f"max |u_yaw_eff|={abs(f['u_yaw_eff']).max():.6g} "
          f"pit_fb_torque=[{torque.min():.6g}, {torque.max():.6g}]")
    metrics = (dict(dry_run=True, cost=None, aborted=bool(np.any(f["fault"])))
               if dry else tune.score(f, config))
    print(json.dumps(tune.clean(metrics)))
    return metrics


def _plant(model):
    pitch, yaw = model.pitch, model.yaw
    # The simulator has one transport and actuator lag shared by both axes.
    return Plant(**model.yaml_fields()["mbc"], pit_lc=model.gravity.pit_lc,
                 pit_theta=model.gravity.pit_theta, delay_ms=round((pitch.delay_ms + yaw.delay_ms)/2),
                 tau_act_s=(pitch.tau_act_ms + yaw.tau_act_ms)/2000)


def _tune(args, mb, configs):
    axes = tuple(a.strip() for value in args.axes for a in value.lower().split(","))
    if axes == ("both",):
        axes = ("pit", "yaw")
    if len(set(axes)) != len(axes) or not set(axes) <= {"pit", "yaw"} or args.rounds < 1:
        raise ValueError("Choose unique axes pit and/or yaw and positive rounds")
    model = IdentModel.from_dict(read_json(args.model)) if args.command == "tune-mbc" else None
    preview = None
    if not args.no_prescreen:
        preview = tune.SimTrialRunner(plant=_plant(model) if model else Plant())
    if mb is None:
        runner = tune.SimTrialRunner(output=args.output)
        runner.prescreen = preview
    else:
        runner = tune.HardwareTrialRunner(mb, output=args.output, prescreen=preview)
    options = dict(configs=configs, axes=axes, rounds=args.rounds)
    result = tune.tune_mbc(runner, model, **options) if model else tune.tune_pid(runner, **options)
    print(f"Baseline cost={result.baseline_cost:.6g} best cost={result.cost:.6g}")
    return result.params


def _motion(args, mb=None):
    center = args.pit_center
    if center is None:
        if mb is None:
            center = 0.
        else:
            status = mb.status()
            center = (status.safe_pit_lo + status.safe_pit_hi) / 2
    single = args.command == "run-traj"
    configs = [_config(args, center)] if single else tune.benchmarks(center, args.conservative)
    for c in configs:
        if mb is None:
            trajectory(c)
        else:
            tune.precheck(mb.status(), c)
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    if args.command.startswith("tune-"):
        params = _tune(args, mb, configs)
    elif mb is None:
        params = load_param(args.param_json) if args.param_json else factory_params()
    else:
        params = mb.read_active()
    validate_param(params)
    if single:
        tune.save_json(out / "config.json", tune.fields(configs[0]))
        metrics = _record(mb, params, configs[0], out)
        tune.save_json(out / "metrics.json", metrics)
        if metrics["aborted"] or not args.dry_run and not math.isfinite(metrics["cost"]):
            raise RuntimeError("Trajectory aborted or vetoed")
        return

    results = []
    for c in configs:
        result = _record(mb, params, c, out)
        results.append(result)
        if not math.isfinite(result["cost"]):
            break
    cost = sum(r["cost"] for r in results) / len(results)
    # Preserve the planned comparison even when a veto stops the session early.
    results.extend(dict(not_run=True, cost=None) for _ in configs[len(results):])
    summary = dict(label=args.label or out.resolve().name, sim=args.sim,
                   params=tune.fields(params), configs=list(map(tune.fields, configs)),
                   results=results, cost=cost)
    tune.save_json(out / "summary.json", summary)
    if not math.isfinite(cost):
        raise RuntimeError("Benchmark vetoed, stopping session")
    print(f"Benchmark cost={cost:.6g}")


def main(argv=None):
    args = _parser().parse_args(argv)
    if args.command == "fit":
        _fit(args)
    elif args.command == "ab-report":
        _report(args)
    elif getattr(args, "sim", False):
        _motion(args)
    else:
        if args.command == "apply-param":
            if args.gravity_only and not (args.model_json or args.from_json):
                raise ValueError("--gravity-only requires --model-json or --from-json")
            if args.promote and (args.rollback or args.restore_factory):
                raise ValueError("Cannot promote while recovering a slot")
            if not any((args.model_json, args.from_json, args.promote, args.rollback,
                        args.restore_factory, args.clear_fault)):
                raise ValueError("Specify a parameter source or slot action")
        if getattr(args, "param_json", None):
            raise ValueError("--param-json requires --sim")
        defaults = dict(elf="build/Ident/CtrBoard-H7_ALL.elf", nm="arm-none-eabi-nm",
                        host="127.0.0.1", port=6666, openocd_cfg=None, tcp=False)
        args = argparse.Namespace(**{**defaults, **vars(args)})
        symbols = resolve_symbols(args.elf, args.nm)
        with open_session(args) as client:
            mb = Mailbox(client, symbols["g_gimbal_tune_mailbox"], symbols["g_gimbal_capture_buf"])
            if args.command in ("status", "apply-param"):
                if args.clear_fault:
                    s = mb.status()
                    if s.ident_state == IdentState.FAULT_LATCHED:
                        if s.gimbal_mode:
                            raise RuntimeError("Clearing a fault requires RELAX")
                        mb.clear_fault()
                if args.command == "apply-param":
                    _apply(args, mb)
                _status(mb)
            else:
                _motion(args, mb)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, TypeError, KeyError, RuntimeError, OSError) as error:
        sys.exit(f"gimbal_tune: {error}")
