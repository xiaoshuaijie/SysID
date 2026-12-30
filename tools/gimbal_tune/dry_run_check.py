"""Stage 3 Level 7. Attach to an existing Tcl server with the matching Ident ELF.

python -m SysID.tools.gimbal_tune.dry_run_check --mode status
python -m SysID.tools.gimbal_tune.dry_run_check --mode run-dry
python -m SysID.tools.gimbal_tune.dry_run_check --mode watch-abort --expect SWITCH_CHANGED
python -m SysID.tools.gimbal_tune.dry_run_check --mode watch-abort --inject heartbeat

Wait for RUNNING before manual intervention. Switches still operate other modules.
Secure the chassis and launcher. Faults stay latched until explicitly cleared.
"""

import argparse
import time

import numpy as np

from .decode import Flag, SAMPLE, decode
from .openocd_client import open_session, resolve_symbols
from .swd_mailbox import (AbortReason, CaptureState, Heartbeat, IdentFlag, IdentState,
                          Mailbox, MASK32, RcSwitch, TrajConfig, TrajKind)


def status_line(s):
    flags = IdentFlag(s.ident_flags)
    return (f"rc_online={int(bool(flags & IdentFlag.RC_ONLINE))} "
            f"rc_sw_l={RcSwitch(s.rc_sw_l).name} rc_sw_r={RcSwitch(s.rc_sw_r).name} "
            f"sticks_centered={int(bool(flags & IdentFlag.STICKS_CENTERED))} "
            f"ident_state={IdentState(s.ident_state).name} "
            f"abort_reason={AbortReason(s.ident_abort_reason).name} "
            f"safe_pit_lo={s.safe_pit_lo:.4f} safe_pit_hi={s.safe_pit_hi:.4f} "
            f"mode={s.gimbal_mode} dry_run={int(bool(flags & IdentFlag.DRY_RUN))} "
            f"heartbeat={s.heartbeat_alive} guard={s.guard_fault} frames={s.capture_frames}")


def verify_capture(mailbox, s, previous_id, decim):
    if (s.capture_state != CaptureState.FROZEN or
            s.capture_id != (previous_id + 1) & MASK32 or s.capture_dropped or
            not 1 <= s.capture_frames <= 4096 or s.capture_decim != decim):
        raise RuntimeError("No fresh intact frozen capture. Intervene only after RUNNING.")
    length = s.capture_frames * SAMPLE.itemsize
    raw = mailbox.client.dump_image(mailbox.capture_address, length)
    after = mailbox.status()
    if (len(raw) != length or after.capture_state != CaptureState.FROZEN or
            after.capture_id != s.capture_id or after.capture_crc32 != s.capture_crc32 or
            after.ident_state != s.ident_state or after.gimbal_mode):
        raise RuntimeError("Capture or ident state changed during readout")
    data = decode(raw, s.capture_crc32, decim)
    if data["gaps"].size:
        raise RuntimeError("Capture sequence gap")
    f = data["frames"]
    pit, yaw = (np.max(np.abs(f[k])) for k in ("u_pit_eff", "u_yaw_eff"))
    print(f"frames={len(f)} max |u_pit_eff| = {pit} max |u_yaw_eff| = {yaw}")
    # Frame flags 9 and 10 identify dry-run ident samples independently of status.
    if (pit != 0 or yaw != 0 or np.any(f["mode"]) or np.any(f["flags"] & int(Flag.ACTIVE))
            or np.any((f["flags"] & 0x600) != 0x600)
            or np.any(f["u_pit_req_q"]) or np.any(f["u_yaw_req_q"])):
        raise RuntimeError("Dry-run zero-output verification failed")
    return data


def wait_heartbeat(mailbox):
    deadline = time.monotonic() + 1
    while True:
        s = mailbox.status()
        if s.heartbeat_alive:
            return s
        if time.monotonic() >= deadline:
            raise TimeoutError("MCU did not see a heartbeat")
        time.sleep(0.01)


def run_dry(mailbox, *, watch=False, inject=None, expect=None, kind=TrajKind.PITCH_SINE):
    initial = mailbox.status()
    print(status_line(initial), flush=True)
    if initial.ident_state not in (IdentState.DISARMED, IdentState.CAPTURE_READY):
        raise RuntimeError("Ident busy or fault latched. Inspect before clearing explicitly.")
    if initial.capture_state == CaptureState.RECORDING:
        raise RuntimeError("Capture already in progress")
    if not (initial.ident_flags & IdentFlag.RC_ONLINE and
            initial.ident_flags & IdentFlag.STICKS_CENTERED and
            (initial.rc_sw_l == RcSwitch.MID and initial.rc_sw_r != RcSwitch.UNKNOWN or
             initial.rc_sw_l == initial.rc_sw_r == RcSwitch.TOP)):
        raise RuntimeError("Need online RC, both switches TOP or left MID, and centered sticks")
    if not initial.safe_pit_hi - initial.safe_pit_lo > 0.1:
        raise RuntimeError("Insufficient safe pitch range")
    cfg = TrajConfig(kind, cycles=10 if watch else 1,
                     flags=TrajConfig.FLAG_DRY_RUN | TrajConfig.FLAG_CAPTURE_ENABLE,
                     capture_decim=8 if watch else 1,
                     pit_center=(initial.safe_pit_lo + initial.safe_pit_hi) / 2,
                     yaw_amp=0.15, speed=0.5)
    if inject:
        expect = {"heartbeat": AbortReason.HEARTBEAT_TIMEOUT,
                  "host": AbortReason.HOST_ABORT}[inject]
    with Heartbeat(mailbox) as beat:
        wait_heartbeat(mailbox)
        try:
            s = mailbox.start_trajectory(cfg)
        except RuntimeError:
            print(status_line(mailbox.status()))
            raise
        deadline = time.monotonic() + cfg.max_duration_s + 2
        next_print = 0
        last_state = None
        injected = False
        try:
            while True:
                state = IdentState(s.ident_state)
                if state != last_state or time.monotonic() >= next_print:
                    print(status_line(s), flush=True)
                    last_state = state
                    next_print = time.monotonic() + 0.5
                if (s.gimbal_mode or not s.ident_flags & IdentFlag.DRY_RUN or
                        s.ident_flags & IdentFlag.TAKEOVER_ACTIVE):
                    raise RuntimeError("MCU did not stay in dry-run RELAX")
                if state in (IdentState.CAPTURE_READY, IdentState.FAULT_LATCHED):
                    break
                if state == IdentState.RUNNING and s.capture_frames and inject and not injected:
                    if inject == "heartbeat":
                        beat.pause()
                    else:
                        mailbox.abort_trajectory()
                    injected = True
                if time.monotonic() >= deadline:
                    raise TimeoutError("Ident failed to finish")
                time.sleep(0.025)
                s = mailbox.status()
        except BaseException:
            mailbox.abort_trajectory()
            raise
        if beat.error:
            raise RuntimeError("Heartbeat transport failed") from beat.error
        if inject == "heartbeat" and injected:
            beat.resume()
            if wait_heartbeat(mailbox).ident_state != IdentState.FAULT_LATCHED:
                raise RuntimeError("Heartbeat recovery did not preserve the fault latch")
    data = verify_capture(mailbox, s, initial.capture_id, cfg.capture_decim)
    if watch:
        if (state != IdentState.FAULT_LATCHED or not s.ident_abort_reason or
                (expect is not None and s.ident_abort_reason != expect) or
                (inject and not injected)):
            raise RuntimeError("Expected abort was not observed")
    elif state != IdentState.CAPTURE_READY or s.ident_abort_reason:
        raise RuntimeError("Dry run aborted")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mode", choices=("status", "run-dry", "watch-abort"), default="status")
    parser.add_argument("--elf", default="build/Ident/CtrBoard-H7_ALL.elf")
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", "--tcl-port", type=int, default=6666)
    parser.set_defaults(openocd_cfg=None, tcp=False)
    parser.add_argument("--kind", choices=[k.name for k in TrajKind if k], default="PITCH_SINE")
    parser.add_argument("--clear-fault", action="store_true",
                        help="Explicitly disarm a latched fault before the selected operation")
    abort = parser.add_mutually_exclusive_group()
    abort.add_argument("--inject", choices=("heartbeat", "host"))
    abort.add_argument("--expect", choices=[r.name for r in AbortReason if r])
    args = parser.parse_args()
    if (args.inject or args.expect) and args.mode != "watch-abort":
        parser.error("--inject and --expect require watch-abort")
    symbols = resolve_symbols(args.elf, args.nm)
    with open_session(args) as client:
        mailbox = Mailbox(client, symbols["g_gimbal_tune_mailbox"],
                          symbols["g_gimbal_capture_buf"])
        if args.clear_fault:
            mailbox.clear_fault()
        if args.mode == "status":
            print(status_line(mailbox.status()))
        else:
            run_dry(mailbox, watch=args.mode == "watch-abort", inject=args.inject,
                    expect=AbortReason[args.expect] if args.expect else None,
                    kind=TrajKind[args.kind])
            print("Dry-run verification passed")


if __name__ == "__main__":
    main()
