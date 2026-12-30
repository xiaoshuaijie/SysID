"""Stage 4 desktop regression tests. All mailbox interactions use a fake target."""
import contextlib
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import zlib

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.gimbal_tune import autotune as tune, cli, report, sim
from tools.gimbal_tune.align import estimate_delay_and_lag, load_segments
from tools.gimbal_tune.capture import save_capture
from tools.gimbal_tune.decode import Flag, SAMPLE, decode
from tools.gimbal_tune.fit_models import IdentModel, fit_model, fit_yaw_dynamics
from tools.gimbal_tune.metrics import compute_metrics
from tools.gimbal_tune.swd_mailbox import (GimbalTuneMailboxV1, IdentFlag, IdentState, Opcode,
                                           RcSwitch, Slot, TrajConfig, TrajKind)


def setUpModule():
    # A standalone checkout has no parent product YAML. Use the checked-in
    # gimbal settings for this test module only, never for device commands.
    root = Path(__file__).resolve().parents[2]
    if not (root.parent / "User/helm_auto.yaml").is_file():
        config = yaml.safe_load((root / "ports/helm/helm_auto_ident.yaml").read_bytes())
        args = next(m["args"] for m in config["modules"] if m.get("id") == "gimbal")
        params = next(a["param"] for a in args if "param" in a)
        unittest.enterModuleContext(patch.object(sim, "_helm", return_value=params))


def frames(n=200):
    data = np.zeros(n, dtype=SAMPLE)
    data["seq"] = np.arange(n)
    data["control_us"] = data["seq"] * 1000
    data["sample_dt_us"] = 1000
    data["flags"] = Flag.ACTIVE
    return data


def capture(kind, plant, **kw):
    cfg = TrajConfig(kind, flags=2, **kw)
    raw = sim.simulate(cfg, plant=plant).tobytes()
    return decode(raw, zlib.crc32(raw), cfg.capture_decim)


class Alignment(unittest.TestCase):
    def test_segment_on_sequence_time_saturation_and_faults(self):
        f = frames(600)
        f["seq"][100:] += 1
        f["control_us"][200:] += 3000
        f["flags"][300] |= int(Flag.PIT_SAT)
        f["flags"][400] |= int(Flag.FAULT)
        f["fault"][500] = 1
        segments = load_segments(f)
        self.assertEqual([len(s.t) for s in segments], [100, 100, 100, 99, 99, 99])
        self.assertTrue(all(s.t[0] == 0 for s in segments))

    def test_npz_crc_and_decimation(self):
        data = capture(TrajKind.PITCH_SWEEP, sim.Plant(), capture_decim=5, speed=.07)
        with tempfile.TemporaryDirectory() as tmp:
            save_capture(data, Path(tmp, "sweep"))
            path = Path(tmp, "sweep.npz")
            self.assertAlmostEqual(load_segments(path)[0].dt_uniform, .005)
            with self.assertRaisesRegex(ValueError, "continuous"):
                load_segments(data["frames"])
            damaged = data["frames"].copy()
            damaged["pit"][0] += .01
            np.savez(path, frames=damaged, decim=5, crc32=data["crc32"])
            with self.assertRaisesRegex(ValueError, "CRC32"):
                load_segments(path)


class ClosedLoop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plant = m = sim.Plant(sensor_noise=.0005, delay_ms=4, tau_act_s=.003)
        cls.sweeps = [capture(TrajKind.PITCH_SWEEP, m, pit_amp=.21, speed=v, accel=1,
                              capture_decim=5, pit_center=-.09) for v in (.06, .14)]
        cls.sines = [capture(TrajKind.PITCH_SINE, m, pit_amp=.12, freq_hz=f, cycles=n,
                             pit_center=-.09) for f, n in ((.8, 2), (1.5, 4), (2.5, 7))]
        cls.traps = [capture(TrajKind.YAW_TRAP, m, yaw_amp=.55, speed=1.5, accel=8,
                             pit_center=p) for p in (-.32, -.09, .14)]
        cls.model = fit_model(cls.sweeps, cls.sines, cls.traps)

    def test_delay_lag_and_single_pitch_fallback(self):
        one = self.traps[0]
        self.assertEqual(estimate_delay_and_lag(load_segments(one), "yaw", search_lag=True),
                         (4, 3))
        yaw = fit_yaw_dynamics(one)
        self.assertEqual((yaw.j_yaw_c2, yaw.j_yaw_s2), (0., 0.))
        self.assertAlmostEqual(yaw.j_yaw0, .0242, delta=.0003)
        self.assertIn("fallback", " ".join(yaw.warnings))
        self.assertGreater(yaw.cond, 50)

    def test_noisy_model_and_round_trip(self):
        m = self.model
        self.assertEqual(IdentModel.from_dict(json.loads(json.dumps(m.to_dict()))), m)
        for result in (m.gravity, m.pitch, m.yaw):
            self.assertGreater(result.r2, .90)
            self.assertLess(result.holdout_rmse, .002)
            self.assertFalse(result.warnings)
        self.assertAlmostEqual(m.gravity.pit_theta, self.plant.pit_theta, delta=.005)
        for fit, names in ((m.gravity, ("pit_lc",)), (m.pitch, ("j_pit", "pit_b", "pit_tc")),
                           (m.yaw, ("j_yaw0", "j_yaw_c2", "j_yaw_s2", "yaw_b", "yaw_tc"))):
            for key in names:
                with self.subTest(key=key):
                    self.assertLess(abs(getattr(fit, key) / getattr(self.plant, key) - 1), .05)
        for fit in (m.pitch, m.yaw):
            self.assertEqual((fit.delay_ms, fit.tau_act_ms), (4, 3))
            self.assertLess(fit.integral_rel_error, .01)
        self.assertEqual(cli._plant(m).tau_act_s, .003)

    def test_pid_improvement_and_unstable_rollback(self):
        start = sim.factory_params().copy(pit_ang_p=3, yaw_ang_p=3, pit_omg_p=.12, yaw_omg_p=.12)
        runner = tune.SimTrialRunner(start)
        result = tune.tune_pid(runner, rounds=2)
        self.assertLess(result.cost, result.baseline_cost * .75)
        promoted = [r["cost"] for r in result.history if r["promoted"]]
        self.assertTrue(all(a > b for a, b in zip(promoted, promoted[1:])))
        self.assertEqual(promoted[-1], result.cost)
        unstable = result.params.copy(pit_omg_p=5, pit_ang_p=25)
        self.assertTrue(math.isinf(runner.run_trial(unstable, tune.benchmarks()[0])))
        self.assertTrue(runner.history[-1]["rolled_back"])
        self.assertEqual(runner.active_slot, Slot.LAST_GOOD)
        self.assertEqual(bytes(result.params), bytes(runner.read_active()))

    def test_mbc_progressive_eso(self):
        runner = tune.SimTrialRunner(plant=self.plant)
        result = tune.tune_mbc(runner, self.model, rounds=1)
        self.assertLess(result.cost, result.baseline_cost * .8)
        self.assertEqual(result.params.flags, 7)
        self.assertEqual(result.history[1]["label"], "MBC wo=0")
        eso = [x for x in result.history if x["label"].startswith("ESO")]
        self.assertTrue(eso)
        for i, trial in enumerate(eso):
            for axis in ("pit", "yaw"):
                wo = trial["params"][f"mbc_{axis}_wo"]
                self.assertEqual(wo, (10, 20, 30, 45, 60)[i])
                self.assertLess(wo, 120)
            if not trial["promoted"]:
                self.assertTrue(trial["rolled_back"])
                self.assertEqual(i, len(eso)-1)
        self.assertEqual(bytes(runner.read_active()), bytes(result.params))

    def test_single_axis_mbc_without_coupling(self):
        runner = tune.SimTrialRunner()
        with self.assertRaises(ValueError):
            tune.tune_mbc(runner, self.model, axes=("pit", "pit"))
        self.assertFalse(runner.history)
        for axis, bit in (("pit", 1), ("yaw", 2)):
            result = tune.tune_mbc(tune.SimTrialRunner(), self.model,
                                   [tune.benchmarks()[bit-1]], axes=(axis,), rounds=1)
            for trial in result.history[1:]:
                self.assertEqual(trial["params"]["flags"], bit)

    def test_helm_round_trip(self):
        p = self.model.to_param().copy(flags=7, pit_omg_d=.0001, j_pit=.004)
        snippet = report.render_helm_yaml_snippet(tune.fields(p))
        for name in ("reverse", "reverse_flag", "pit_zero", "yaw_zero", "pit_max_angle",
                     "pit_min_angle"):
            self.assertNotIn(name, snippet)
        self.assertIn("pid_yaw_angle: '{1.0f, 5.0f, 0.0f, 0.0f, 0.0f, 5.0f, true}'", snippet)
        parsed = yaml.safe_load(snippet)
        for key, value in parsed.items():
            if key.startswith("pid_"):
                self.assertIn(f"{key}: '{value}'", snippet)
                self.assertTrue(value.endswith("true}" if key == "pid_yaw_angle" else "false}"))
                self.assertEqual(value.count("f,"), 6)
            elif key != "mbc":
                self.assertTrue(value.endswith("f"))
        for value in parsed["mbc"].values():
            self.assertTrue(isinstance(value, bool) or value.endswith("f"))
        with patch.object(sim, "_helm", return_value=parsed):
            self.assertEqual(bytes(sim.factory_params()), bytes(p))

    def test_four_groups_and_failed_trials(self):
        configs = tune.benchmarks()
        groups = []
        for i, label in enumerate(("Original PID", "Tuned PID", "PID + FF", "MBC + ESO")):
            params = sim.factory_params().copy(pit_ang_p=8+i)
            results = [tune.score(sim.simulate(c, params), c) for c in configs]
            groups.append(dict(label=label, configs=list(map(tune.fields, configs)),
                               params=tune.fields(params), results=results, cost=4-i))
        trials = [dict(promoted=True), dict(rolled_back=True, metrics=[dict(sat_veto=True)]),
                  dict(rejected="simulation veto"), dict(error="link")]
        md = report.render_ab_report(groups, model=self.model, trials=trials)
        for text in ("Aggregate", "PITCH_STEP", "YAW_STEP", "PITCH_SINE", "YAW_SINE",
                     "Original PID", "Tuned PID", "PID + FF", "Selected group — MBC + ESO",
                     "(-3, -75.0%)", "cross_rms", "chatter_rms", "err_p95", "ringback_count",
                     "Veto / abort", "holdout_rmse", "integral_rel_error", "tau_act_ms",
                     "| 4 | 1 | 1 | 2 | 1 |", report.render_helm_yaml_snippet(groups[-1]["params"])):
            self.assertIn(text, md)
        groups[-1]["results"][0]["sat_veto"] = True
        self.assertIs(report.select_group(groups), groups[2])
        groups[-1]["configs"][0]["pit_amp"] += .01
        with self.assertRaisesRegex(ValueError, "identical"):
            report.render_ab_report(groups)

    def test_cli_fit_tune_and_compare(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()), \
                patch.object(cli, "open_session", side_effect=AssertionError("hardware access")):
            root = Path(tmp)

            def run(*args):
                self.assertEqual(cli.main(list(map(str, args))), 0)

            def save_series(name, series):
                paths = []
                for i, data in enumerate(series):
                    prefix = root / f"{name}{i}"
                    save_capture(data, prefix)
                    paths.append(prefix.with_suffix(".npz"))
                return paths

            sweeps = save_series("sweep", self.sweeps)
            sines = save_series("sine", self.sines)
            traps = save_series("trap", self.traps)
            run("fit", "--sweep", *sweeps, "--output", root / "partial")
            gravity = root / "partial/gravity.json"
            self.assertEqual(report.read_json(gravity)["gravity"]["pit_lc"], self.model.gravity.pit_lc)
            run("fit", "--gravity-json", gravity, "--sine", *sines, "--trap", *traps,
                "--output", root / "full")
            model = root / "full/model.json"
            self.assertEqual(IdentModel.from_dict(report.read_json(model)), self.model)
            self.assertIn("delay_ms", (root / "full/fit_report.md").read_text(encoding="utf-8"))
            self.assertIn("mbc:", (root / "full/helm_snippet.yaml").read_text(encoding="utf-8"))
            run("fit", "--sweep", *sweeps, "--trap", *traps, "--no-search-lag",
                "--output", root / "yaw")
            self.assertEqual(report.read_json(root / "yaw/model.json")["yaw"]["tau_act_ms"], 0)
            base, pid, mbc = root / "base", root / "pid", root / "mbc"
            tune.save_json(root / "param.json", tune.fields(sim.factory_params().copy(pit_ang_p=6)))
            run("baseline", "--sim", "--param-json", root / "param.json", "--output", base)
            self.assertEqual(report.load_group(base)["params"]["pit_ang_p"], 6)
            run("tune-pid", "--sim", "--axes", "pit", "--rounds", 1, "--output", pid)
            run("tune-mbc", "--sim", "--model", model, "--rounds", 1, "--output", mbc)
            for path in (base, pid, mbc):
                summary = report.load_group(path)
                self.assertEqual(len(summary["results"]), 4)
                self.assertEqual(len(list(path.glob("*.npz"))), 4)
                self.assertEqual(len(list(path.glob("*.csv"))), 4)
                if path != base:
                    self.assertEqual(bytes(report.load_param(path / "best.json")),
                                     bytes(report.load_param(summary)))
            run("ab-report", "--group", f"Original={base}", "--group", f"PID={pid}/summary.json",
                "--group", f"MBC={mbc}", "--model", model, "--trials", mbc / "trials.json",
                "--selected", "PID", "--output", root / "ab.md", "--yaml-out", root / "ab.yaml")
            md = (root / "ab.md").read_text(encoding="utf-8")
            self.assertIn("Selected group — PID", md)
            self.assertIn("PID (simulation)", md)
            snippet = (root / "ab.yaml").read_text(encoding="utf-8")
            self.assertEqual(snippet, report.render_helm_yaml_snippet(report.load_param(pid / "best.json")))
            self.assertIn(snippet, md)
            run("ab-report", base, pid)


class Metrics(unittest.TestCase):
    def test_rise_settle_overshoot_and_yaw_wrap(self):
        f = frames()
        f["pit_ref"][10:] = 1
        f["pit"][10:15] = [0, .15, .4, .95, 1.125]
        f["pit"][15:] = 1
        m = compute_metrics(f, "pit", TrajKind.PITCH_STEP)
        self.assertAlmostEqual(m["rise_time_s"], .002)
        self.assertAlmostEqual(m["settling_time_s"], .005)
        self.assertAlmostEqual(m["overshoot_pct"], 12.5)
        self.assertEqual(m["ss_err"], 0)
        f["yaw_ref"] = math.pi - .01
        f["yaw"] = -math.pi + .01
        self.assertAlmostEqual(compute_metrics(f, "yaw")["err_rms"], .02, places=6)
        self.assertAlmostEqual(compute_metrics(f, "pit")["cross_rms"], .02, places=6)

    def test_vetoes_and_cross_axis(self):
        alternating = (-1.) ** np.arange(200)
        for field, value, key in (("u_pit_eff", 2.22, "sat_veto"),
                                  ("u_pit_eff", alternating, "chatter_veto"),
                                  ("pit", alternating * .02, "oscillation_veto"),
                                  ("flags", 0, "aborted"), ("fault", 1, "guard_fault"),
                                  ("u_yaw_eff", np.nan, "guard_fault"),
                                  ("u_yaw_eff", alternating, "cross_chatter_veto"),
                                  ("yaw", alternating * .02, "cross_oscillation_veto"),
                                  ("u_yaw_eff", 2.22, "cross_sat_veto")):
            with self.subTest(key=key):
                f = frames()
                f[field] = value
                m = tune.score(f, tune.benchmarks()[0])
                self.assertTrue(m[key])
                self.assertTrue(math.isinf(m["cost"]))


class HardwareSafety(unittest.TestCase):
    def setUp(self):
        self.status = GimbalTuneMailboxV1(
            ident_flags=IdentFlag.RC_ONLINE | IdentFlag.STICKS_CENTERED,
            rc_sw_l=RcSwitch.TOP, rc_sw_r=RcSwitch.TOP, safe_pit_lo=-.34, safe_pit_hi=.16,
            active_slot=Slot.LAST_GOOD)
        self.good = sim.factory_params().copy(yaw_ang_p=7)
        self.active = self.good.copy()
        self.mb = Mock()
        self.mb.status.return_value = self.status
        self.mb.command.side_effect = self.command
        self.mb.read_active.side_effect = lambda: self.active.copy()
        self.mb.clear_fault.side_effect = lambda: setattr(self.status, "ident_state", IdentState.DISARMED)
        self.enterContext(contextlib.redirect_stdout(io.StringIO()))

    def command(self, opcode, param=None):
        if opcode == Opcode.APPLY_CANDIDATE:
            self.status.active_slot = Slot.CANDIDATE
            self.active = param.copy()
        elif opcode == Opcode.PROMOTE_LAST_GOOD:
            self.status.active_slot = Slot.LAST_GOOD
            self.good = self.active.copy()
        elif opcode == Opcode.ROLLBACK_LAST_GOOD:
            self.status.active_slot = Slot.LAST_GOOD
            self.active = self.good.copy()
        elif opcode == Opcode.RESTORE_FACTORY:
            self.status.active_slot = Slot.FACTORY
            self.active = sim.factory_params()
        else:
            self.fail(f"Unexpected opcode {opcode}")

    def test_transaction_veto_and_readback(self):
        runner = tune.HardwareTrialRunner(self.mb)
        f = frames()
        f["flags"][-1] = Flag.FAULT
        runner.capture = Mock(return_value=f)
        p = self.good.copy(pit_ang_p=10)
        self.assertTrue(math.isinf(runner.run_trial(p, tune.benchmarks()[0])))
        self.assertEqual([c.args[0] for c in self.mb.command.call_args_list],
                         [Opcode.APPLY_CANDIDATE, Opcode.ROLLBACK_LAST_GOOD])
        self.assertTrue(runner.history[-1]["rolled_back"])
        self.assertEqual(bytes(self.active), bytes(self.good))
        self.mb.read_active.side_effect = [self.good, p, p]
        with self.assertRaisesRegex(RuntimeError, "readback"):
            runner.run_trial(p, tune.benchmarks()[0])
        self.assertIn("rollback_error", runner.history[-1])

    def test_latched_and_link_failure_no_retry(self):
        runner = tune.HardwareTrialRunner(self.mb)
        def disconnect(c):
            self.status.ident_state = IdentState.FAULT_LATCHED
            raise ConnectionError("lost link")
        runner.capture = Mock(side_effect=disconnect)
        with self.assertRaisesRegex(RuntimeError, "latched"):
            runner.run_trial(self.good.copy(pit_ang_p=9), tune.benchmarks())
        runner.capture.assert_called_once()
        self.mb.clear_fault.assert_not_called()
        self.assertIn("lost link", runner.history[-1]["error"])
        self.assertFalse(runner.history[-1]["rolled_back"])

    def test_precheck_before_motion(self):
        for c in (TrajConfig(TrajKind.PITCH_SINE, pit_center=.14),
                  TrajConfig(TrajKind.PITCH_SWEEP, pit_amp=.2, speed=.07),
                  TrajConfig(TrajKind.PITCH_STEP, max_duration_s=1)):
            with self.assertRaises(ValueError):
                tune.hardware_capture(self.mb, c)
        self.mb.start_trajectory.assert_not_called()

    def test_heartbeat_failure_stops_before_start(self):
        self.status.heartbeat_alive = 1
        with patch.object(tune, "Heartbeat") as heartbeat:
            heartbeat.return_value.__enter__.return_value.error = ConnectionError()
            with self.assertRaisesRegex(RuntimeError, "Heartbeat"):
                tune.hardware_capture(self.mb, tune.benchmarks()[0])
        self.mb.start_trajectory.assert_not_called()

    def test_benchmark_stops_on_first_veto(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(cli, "_record") as record:
            args = cli._parser().parse_args(["baseline", "--output", tmp])
            record.return_value = dict(cost=math.inf, sat_veto=True)
            with self.assertRaisesRegex(RuntimeError, "vetoed"):
                cli._motion(args, self.mb)
            record.assert_called_once()
            failed = report.load_group(tmp)
            self.assertAlmostEqual(failed["configs"][0]["pit_center"], -.09)
            self.assertTrue(failed["results"][0]["sat_veto"])
            self.assertTrue(all(r["not_run"] for r in failed["results"][1:]))
            good = dict(failed, label="normal", cost=1., results=[dict(cost=1.)] * 4)
            md = report.render_ab_report([good, failed])
            self.assertIn("sat_veto", md)
            self.assertIn("not_run", md)

    def test_cli_requires_explicit_fault_option(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            cli._parser().parse_args(["status", "--clear"])

    def test_cli_slot_actions_and_fault_clear(self):
        self.enterContext(patch.object(cli, "resolve_symbols",
                                       return_value=dict(g_gimbal_tune_mailbox=0, g_gimbal_capture_buf=0)))
        session = self.enterContext(patch.object(cli, "open_session"))
        self.enterContext(patch.object(cli, "Mailbox", return_value=self.mb))
        self.status.ident_state = IdentState.FAULT_LATCHED
        cli.main(["--host", "localhost", "status", "--tcl-port", "7777"])
        self.assertEqual(session.call_args.args[0].port, 7777)
        self.mb.clear_fault.assert_not_called()
        cli.main(["apply-param", "--clear-fault", "--rollback"])
        self.mb.clear_fault.assert_called_once()
        self.status.gimbal_mode = 1
        with self.assertRaisesRegex(RuntimeError, "RELAX"):
            cli.main(["apply-param", "--restore-factory"])
        self.status.gimbal_mode = 0
        cli.main(["apply-param", "--restore-factory"])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "gravity.json")
            tune.save_json(path, dict(pit_lc=.16, pit_theta=.12, pit_b=.01, pit_tc=.02,
                                      r2=.99, holdout_rmse=.001, cond=15, n_samples=500, warnings=[]))
            cli.main(["apply-param", "--gravity-only", "--model-json", str(path)])
            self.assertEqual(bytes(self.active), bytes(self.good.copy(pit_lc=.16, pit_theta=.12)))
            cli.main(["apply-param", "--promote"])
            self.assertEqual(bytes(self.good), bytes(self.active))
            self.assertEqual(self.status.active_slot, Slot.LAST_GOOD)
            tune.save_json(path, tune.fields(self.good.copy(pit_omg_p=-1)))
            with self.assertRaises(ValueError):
                cli.main(["apply-param", "--from-json", str(path)])


class TrajectoryCLI(unittest.TestCase):
    def test_sim_capture_and_dry_run(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()) as log, \
                patch.object(cli, "open_session", side_effect=AssertionError("hardware access")):
            out = Path(tmp)
            cli.main(["run-traj", "--sim", "--kind", "PITCH_SWEEP", "--amp", ".18", "--speed",
                      ".07", "--decim", "5", "--output", tmp])
            self.assertAlmostEqual(report.read_json(out / "config.json")["pit_amp"], .18)
            self.assertFalse(report.read_json(out / "metrics.json")["aborted"])
            self.assertTrue((out / "PITCH_SWEEP.csv").exists())
            self.assertAlmostEqual(load_segments(out / "PITCH_SWEEP.npz")[0].dt_uniform, .005)
            for key in ("frames=", "sample_dt_us min/median/max", "max |u_pit_eff|",
                        "max |u_yaw_eff|", "pit_fb_torque"):
                self.assertIn(key, log.getvalue())
            cli.main(["run-traj", "--sim", "--dry-run", "--kind", "YAW_STEP", "--amp", ".08",
                      "--output", tmp])
            self.assertAlmostEqual(report.read_json(out / "config.json")["yaw_amp"], .08)
            with np.load(out / "YAW_STEP.npz") as data:
                for axis in ("pit", "yaw"):
                    self.assertFalse(data["frames"][f"u_{axis}_eff"].any())
            self.assertTrue(report.read_json(out / "metrics.json")["dry_run"])


if __name__ == "__main__":
    unittest.main()
