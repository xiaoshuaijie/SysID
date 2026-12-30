"""Replay synthetic DR16 frames through Helm's C++ receiver, entirely on the PC."""
from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from tools import host_cxx

MODULES = HERE.parents[2] / "Modules" / "QDU-Robomaster"
SW = {"TOP": 1, "BOT": 2, "MID": 3, "INVALID": 0}  # DBUS codes, not event IDs
CENTER = 1024
DEADBAND = 33  # simulation assumption: 5% of the 660-count half-range
TICK_MS = 10
HEARTBEAT_TIMEOUT_MS = 200  # demonstration value only
DR16_TIMEOUT_MS = 100  # DR16::CheckoutOffline uses a strict '>' comparison


@dataclass(frozen=True)
class Remote:
    left: str = "TOP"
    right: str = "TOP"
    rx: int = CENTER
    ry: int = CENTER
    lx: int = CENTER
    ly: int = CENTER
    wheel: int = CENTER
    keys: int = 0
    mouse_x: int = 0

    def frame(self) -> bytes:
        channels = self.rx, self.ry, self.lx, self.ly
        if not all(0 <= c <= 2047 for c in channels):
            raise ValueError("Channel outside 11-bit range")
        bits = sum(c << (11 * i) for i, c in enumerate(channels))
        bits |= SW[self.right] << 44 | SW[self.left] << 46
        return bits.to_bytes(6, "little") + struct.pack(
            "<hhhBBHH", self.mouse_x, 0, 0, 0, 0, self.keys, self.wheel)


@dataclass(frozen=True)
class Tick:
    remote: Remote | None
    pc: str = "-"
    vt13: bool = False
    heartbeat: bool = True


@dataclass(frozen=True)
class Sample:
    accepted: int
    dr16_online: int
    cmd_online: int
    left: int
    right: int
    rx: int
    ry: int
    lx: int
    ly: int
    wheel: int
    keyboard_mouse: int

    def centered(self):
        return not self.keyboard_mouse and all(
            abs(ch - CENTER) <= DEADBAND for ch in (self.rx, self.ry, self.lx, self.ly, self.wheel))


def build(folder: Path) -> Path:
    # Access private snapshots only in the host build.
    for header in ("libxr_def", "event", "message", "mutex", "thread", "timebase", "uart"):
        (folder / (header + ".hpp")).write_text('#include "host.hpp"\n', encoding="ascii")
    exe = folder / ("receiver.exe" if os.name == "nt" else "receiver")
    subprocess.run([host_cxx(), "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", "-fno-access-control", "-I", str(folder), "-I", str(HERE),
                    "-I", str(MODULES / "DR16"), "-isystem", str(MODULES / "CMD"),
                    str(HERE / "receiver.cpp"), "-o", str(exe)], check=True, timeout=60)
    return exe


def decode(exe: Path, ticks: list[Tick]) -> list[Sample]:
    wire = "".join(f"{i*TICK_MS} {int(t.vt13)} {t.remote.frame().hex() if t.remote else '-'}\n"
                   for i, t in enumerate(ticks, 1))
    result = subprocess.run([str(exe)], input=wire, text=True, stdout=subprocess.PIPE,
                            check=True, timeout=10)
    samples = [Sample(*map(int, line.split())) for line in result.stdout.splitlines()]
    if len(samples) != len(ticks):
        raise AssertionError("Receiver lost frames")
    for t, s in zip(ticks, samples):
        r = t.remote
        if s.accepted:
            if not r or (s.left, s.right, s.rx, s.ry, s.lx, s.ly, s.wheel, s.keyboard_mouse) != (
                    SW[r.left], SW[r.right], r.rx, r.ry, r.lx, r.ly, r.wheel, bool(r.mouse_x or r.keys)):
                raise AssertionError(f"DBUS round-trip mismatch: {r} -> {s}")
    return samples


@dataclass
class Session:
    """Host model of the proposed authorization flow. No motor or device interface."""
    state: str = "IDLE"
    reason: str = ""
    starts: int = 0
    retries: int = 0
    last_beat: int = 0
    last_frame: int = 0
    prepared: int = 0

    def stop(self, why):
        self.state, self.reason = "STOPPED", why

    def step(self, ms: int, tick: Tick, s: Sample):
        if self.state in ("DONE", "STOPPED"):
            return  # a recovered link or repeated command cannot restart this session
        if self.state == "IDLE":
            if tick.pc != "prepare":
                return
            if not tick.heartbeat or not s.accepted or not s.centered() or (
                    s.left, s.right) != (SW["TOP"], SW["TOP"]):
                return self.stop("PREPARE_DENIED")
            self.state, self.last_beat, self.last_frame = "WAIT_MID", ms, ms
            self.prepared = ms
            return

        # Revocation has priority over all simulated phase transitions.
        # An arriving frame must not hide an expired gap just before confirmation.
        if not s.dr16_online or ms - self.last_frame > DR16_TIMEOUT_MS:
            return self.stop("DR16_OFFLINE")
        if ms - self.last_beat > HEARTBEAT_TIMEOUT_MS:
            return self.stop("HEARTBEAT_TIMEOUT")
        if tick.heartbeat:
            self.last_beat = ms
        if not s.accepted:
            if tick.remote is not None:
                return self.stop("INVALID_FRAME")
            return  # no fresh confirmation or phase change during a gap
        self.last_frame = ms
        if not s.centered():
            return self.stop("INPUT_INTERVENTION")
        if s.right != SW["TOP"] or s.left == SW["BOT"]:
            return self.stop("SWITCH_CHANGED")
        if self.state == "WAIT_MID":
            if ms-self.prepared > 5000:
                return self.stop("CONFIRM_TIMEOUT")
            if s.left == SW["MID"]:
                self.state, self.starts = "T14", self.starts + 1
            return
        if self.state == "WAIT_MANUAL_STOP" and s.left == SW["TOP"]:
            self.state = "STOPPING"
            return
        if self.state == "STOPPING":
            if s.left != SW["TOP"] or tick.pc not in ("-", "stopped"):
                return self.stop("INVALID_TRANSITION")
            if tick.pc == "stopped":
                self.state = "DONE"
            return
        if s.left != SW["MID"]:
            return self.stop("SWITCH_CHANGED")
        if tick.pc == "-":
            return
        if self.state == "READ15" and tick.pc == "short":
            if self.retries:
                return self.stop("T15_INSUFFICIENT")
            self.retries += 1
            self.state = "T15"
            return
        # Stage names stand for synthetic PC results, never real measurements.
        target = {("T14", "freeze"): "READ14", ("READ14", "ok"): "T15",
                  ("T15", "freeze"): "READ15", ("READ15", "ok"): "T16",
                  ("T16", "finish"): "RETURNING",
                  ("RETURNING", "returned"): "WAIT_MANUAL_STOP"}.get((self.state, tick.pc))
        if not target:
            return self.stop("INVALID_TRANSITION")
        self.state = target


def cases():
    top = Remote()
    mid = replace(top, left="MID")
    wait = [Tick(top), Tick(top, "prepare"), Tick(top)]
    start = wait + [Tick(mid)]
    read14 = start + [Tick(mid, "freeze")]
    # Keep receiving DR16 and PC heartbeats for 1.6 s of virtual readback time.
    read15 = read14 + [Tick(mid)] * 160 + [Tick(mid, "ok"), Tick(mid, "freeze")]
    retry = read15 + [Tick(mid, "short"), Tick(mid, "freeze")]
    last = [Tick(mid, "ok"), Tick(mid, "finish")]
    returned = last + [Tick(mid, "returned")]
    finish = returned + [Tick(top), Tick(top, "stopped")]
    yield "return_pending", read15+last, ("RETURNING", 1, 0)
    yield "manual_pending", read15+returned, ("WAIT_MANUAL_STOP", 1, 0)
    yield "stop_pending", read15+returned+[Tick(top)], ("STOPPING", 1, 0)
    yield "lost_holding", read15+returned+[Tick(None)]*11, ("DR16_OFFLINE", 1, 0)
    yield "return_revoked", read15+last+[Tick(top, "returned")], ("SWITCH_CHANGED", 1, 0)
    yield "read_abort", read14+[Tick(top),Tick(mid, "ok")], ("SWITCH_CHANGED", 1, 0)
    yield "late_confirm", wait+[Tick(top)]*501+[Tick(mid)], ("CONFIRM_TIMEOUT", 0, 0)
    yield "hold_heartbeat", read15+returned+[Tick(mid, heartbeat=False)]*21, ("HEARTBEAT_TIMEOUT",1,0)
    # Expected result, number of starts, number of T15 retries.
    yield "normal", read15 + finish, ("DONE", 1, 0)
    yield "retry_once", retry + finish, ("DONE", 1, 1)
    yield "retry_limit", retry + [Tick(mid, "short")] + finish, ("T15_INSUFFICIENT", 1, 1)
    yield "mid_before_pc", [Tick(mid), Tick(mid, "prepare"), Tick(mid)], ("PREPARE_DENIED", 0, 0)
    yield "no_pc", [Tick(top), Tick(mid)], ("IDLE", 0, 0)
    yield "no_edge", wait + [Tick(top)] * 4, ("WAIT_MID", 0, 0)
    yield "late_edge", wait + [Tick(None)] * 10 + [Tick(mid)], ("DR16_OFFLINE", 0, 0)
    yield "vt13_only", [Tick(None, "prepare", vt13=True), Tick(mid)], ("PREPARE_DENIED", 0, 0)
    yield "not_centered", wait + [Tick(replace(mid, ly=900))], ("INPUT_INTERVENTION", 0, 0)
    yield "left_top", start + [Tick(top), Tick(mid)], ("SWITCH_CHANGED", 1, 0)
    yield "right_switch", read14 + [Tick(replace(mid, right="BOT"))], ("SWITCH_CHANGED", 1, 0)
    yield "left_bottom", wait + [Tick(replace(mid, left="BOT"))], ("SWITCH_CHANGED", 0, 0)
    for field in ("rx", "ry", "lx", "ly", "wheel", "keys", "mouse_x"):
        value = 1 if field in ("keys", "mouse_x") else CENTER + DEADBAND + 1
        intervention = Tick(replace(mid, **{field: value}), "short")
        yield field, read15 + [intervention, Tick(mid)], ("INPUT_INTERVENTION", 1, 0)
    yield "bad_switch", start + [Tick(replace(mid, right="INVALID"))], ("INVALID_FRAME", 1, 0)
    yield "bad_channel", start + [Tick(replace(mid, ly=363))], ("INVALID_FRAME", 1, 0)
    yield "gap_100ms", start + [Tick(None)] * 10, ("T14", 1, 0)
    yield "offline_reconnect", start + [Tick(None)] * 11 + [Tick(mid)], ("DR16_OFFLINE", 1, 0)
    yield "vt13_fallback", read14 + [Tick(None, vt13=True)] * 11, ("DR16_OFFLINE", 1, 0)
    yield "heartbeat", read14 + [Tick(mid, heartbeat=False)] * 21, ("HEARTBEAT_TIMEOUT", 1, 0)
    yield "retry_revoked", read15 + [Tick(top, "short")], ("SWITCH_CHANGED", 1, 0)
    yield "stale_retry", retry + [Tick(mid, "ok"), Tick(mid, "short")], ("INVALID_TRANSITION", 1, 1)


def read_script(path: Path):
    """Read a list of synthetic frames. Each step specifies a full remote snapshot."""
    ticks = []
    for step in json.loads(path.read_text(encoding="utf-8-sig")):
        repeat = step.pop("repeat", 1)
        if not isinstance(repeat, int) or repeat < 1 or len(ticks) + repeat > 100_000:
            raise ValueError("Expected 1..100000 ticks per replay")
        rc = step.pop("remote")
        if rc is not None and (not isinstance(rc, dict) or
                               any(not isinstance(v, int) for k, v in rc.items()
                                   if k not in ("left", "right"))):
            raise ValueError("Expected a remote object with integer channels, or null")
        t = Tick(Remote(**rc) if rc is not None else None, **step)
        if not isinstance(t.vt13, bool) or not isinstance(t.heartbeat, bool):
            raise ValueError("vt13 and heartbeat must be booleans")
        if t.pc not in ("-", "prepare", "freeze", "ok", "short", "finish", "returned", "stopped"):
            raise ValueError(f"Unknown simulated PC event: {t.pc}")
        if repeat != 1 and t.pc != "-":
            raise ValueError("PC events are one-shot. Repeat only the remote input.")
        ticks.extend([t] * repeat)
    if not ticks:
        raise ValueError("Empty simulation")
    return path.stem, ticks, None


def replay(exe, name, ticks, expected, trace):
    session = Session()
    samples = decode(exe, ticks)
    changes = []
    for i, (t, s) in enumerate(zip(ticks, samples), 1):
        ms = i * TICK_MS
        before = session.state
        session.step(ms, t, s)
        if i == 1 or before != session.state or samples[i-2] != s or ticks[i-2] != t:
            switches = f"{t.remote.left}/{t.remote.right}" if t.remote else "gap"
            changes.append(dict(ms=ms, pc=t.pc, switches=switches, accepted=s.accepted,
                                state=session.state, dr16=s.dr16_online, cmd=s.cmd_online,
                                reason=session.reason))
            if trace:
                print(f"  {ms:4d} ms  PC={t.pc:7} L/R={switches:11} "
                      f"DR16={s.dr16_online} CMD={s.cmd_online}  "
                      f"{session.state} {session.reason}")
    actual = session.reason or session.state, session.starts, session.retries
    if expected is not None and actual != expected:
        raise AssertionError(f"{name}: expected {expected}, got {actual}")
    if expected and name == "vt13_fallback" and (samples[-1].dr16_online or not samples[-1].cmd_online):
        raise AssertionError("Backup input did not preserve CMD online")
    if expected and name == "offline_reconnect" and not samples[-1].dr16_online:
        raise AssertionError("DR16 did not reconnect")
    label = "PASS" if expected else "REPLAY"
    print(f"{label} {name:19} {actual[0]:19} starts={actual[1]} retries={actual[2]}")
    return dict(scenario=name, result=actual[0], starts=session.starts, retries=session.retries,
                ticks=len(ticks), changes=changes)


def main():
    scenarios = list(cases())
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--scenario", choices=[c[0] for c in scenarios])
    source.add_argument("--script", type=Path, help="Replay a local JSON input sequence")
    parser.add_argument("--trace", action="store_true", help="Show state changes")
    parser.add_argument("--report", type=Path, help="Save an offline JSON report")
    args = parser.parse_args()
    if args.script:
        try:
            scenarios = [read_script(args.script)]
            for tick in scenarios[0][1]:
                if tick.remote:
                    tick.remote.frame()
        except (OSError, ValueError, TypeError, AttributeError, KeyError, struct.error) as err:
            parser.error(f"Invalid simulation script: {err}")
        if args.report and args.report.resolve() == args.script.resolve():
            parser.error("Report and input must be different paths")
    with tempfile.TemporaryDirectory(prefix="helm-dr16-") as tmp:
        exe = build(Path(tmp))
        results = [replay(exe, *case, args.trace) for case in scenarios
                   if not args.scenario or case[0] == args.scenario]
    passed = len(results) if not args.script else 0
    if passed:
        print(f"PASS {passed} offline scenarios. No hardware connected by the simulator.")
    if args.report:
        args.report.parent.mkdir(exist_ok=True, parents=True)
        args.report.write_text(json.dumps(dict(mode="host_only", passed=passed,
            scenarios=results), indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
