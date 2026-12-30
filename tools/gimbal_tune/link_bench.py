"""Stage 2 Level 7. Run only with Helm held in RELAX and a matching Ident ELF.

Attach to the local Tcl port of .vscode/xrdap-rtt.ps1 (USB or -Tcp):
    python -m SysID.tools.gimbal_tune.link_bench --output build/helm_link
Or supply --openocd-cfg INTERFACE.cfg or -Tcp to start a dedicated local server.
"""

import argparse
import statistics
import time

from .capture import capture, save_capture
from .openocd_client import open_session, resolve_symbols
from .swd_mailbox import Ack, CaptureState, Heartbeat, Mailbox, MASK32, Opcode, Slot


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def relaxed(mailbox, slot=None):
    s = mailbox.status()
    require(s.gimbal_mode == 0 and s.guard_fault == 0, "Keep Helm in fault-free RELAX")
    if slot is not None:
        require(s.active_slot == slot, f"Expected slot {slot.name}, got {s.active_slot}")
    return s


def wait_alive(mailbox):
    deadline = time.monotonic() + 1.0
    while True:
        s = relaxed(mailbox)
        if s.heartbeat_alive == 1 and s.heartbeat_age_ms < 200:
            return s
        if time.monotonic() >= deadline:
            raise TimeoutError("MCU did not see the heartbeat")
        time.sleep(0.01)


def check_slots(mailbox):
    """Exercise rollback without replacing the operator's stored last-good gains."""
    relaxed(mailbox, Slot.FACTORY)
    factory = mailbox.read_active()
    try:
        mailbox.command(Opcode.APPLY_CANDIDATE, param=factory, corrupt=True,
                        expected=Ack.ERR_BAD_CRC)
        mailbox.command(Opcode.APPLY_CANDIDATE, param=factory.copy(pit_omg_out_limit=5),
                        expected=Ack.ERR_INVALID_PARAM)
        # Helm ships with disabled MBC and zero inertia. Enable a complete pitch model
        # so the rejected field is the observer bandwidth.
        bad_eso = factory.copy(flags=factory.ENABLE_MBC_PIT, mbc_j_pit=0.01,
                               mbc_pit_yaw_acc=0, mbc_pit_wo=200)
        mailbox.command(Opcode.APPLY_CANDIDATE, param=bad_eso, expected=Ack.ERR_INVALID_PARAM)
        relaxed(mailbox, Slot.FACTORY)
        require(bytes(mailbox.read_active()) == bytes(factory), "Rejected write changed factory")
        print("CRC, torque and ESO rejections passed")

        mailbox.command(Opcode.ROLLBACK_LAST_GOOD)
        good = mailbox.read_active()
        mailbox.command(Opcode.APPLY_CANDIDATE, param=good)
        relaxed(mailbox, Slot.CANDIDATE)
        mailbox.command(Opcode.PROMOTE_LAST_GOOD)
        relaxed(mailbox, Slot.LAST_GOOD)
        # Exercise a distinct candidate, never change mode, references or motor output.
        candidate = good.copy(pit_ang_p=good.pit_ang_p * 0.99 if good.pit_ang_p else 0.01)
        mailbox.command(Opcode.APPLY_CANDIDATE, param=candidate)
        require(bytes(mailbox.read_active()) == bytes(candidate), "Candidate readback failed")
        mailbox.command(Opcode.ROLLBACK_LAST_GOOD)
        relaxed(mailbox, Slot.LAST_GOOD)
        require(bytes(mailbox.read_active()) == bytes(good), "Rollback readback failed")
    finally:
        mailbox.command(Opcode.RESTORE_FACTORY)
    relaxed(mailbox, Slot.FACTORY)
    require(bytes(mailbox.read_active()) == bytes(factory), "Factory readback failed")
    print("Candidate, promotion, rollback and factory readback passed")


def benchmark(mailbox, iterations=50, output=None, torque="effective"):
    require(iterations > 0, "Provide a positive iteration count")
    magic, version, size, buf, capacity, sample = mailbox.verify_header()
    print(f"GIMT {magic:#x} v{version} size={size} buffer={buf:#010x} {capacity} x {sample} B")
    initial = relaxed(mailbox, Slot.FACTORY)
    require(initial.capture_state != CaptureState.RECORDING, "Capture already in progress")
    with Heartbeat(mailbox) as beat:
        wait_alive(mailbox)
        latencies = []
        for _ in range(iterations):
            start = time.perf_counter()
            s = mailbox.command(Opcode.PING)
            latencies.append((time.perf_counter() - start) * 1000)
            require(s.gimbal_mode == 0, "Left RELAX")
        print(f"PING n={iterations} median={statistics.median(latencies):.2f} ms "
              f"max={max(latencies):.2f} ms rate={1000 / statistics.mean(latencies):.1f}/s")

        deadline = time.monotonic() + 2.0
        maximum = 0
        while time.monotonic() < deadline:
            s = relaxed(mailbox)
            maximum = max(maximum, s.heartbeat_age_ms)
            require(s.heartbeat_alive == 1 and maximum < 200 and
                    s.heartbeat_timeout_count == initial.heartbeat_timeout_count,
                    "Unstable heartbeat")
            time.sleep(0.05)
        print(f"Heartbeat stable for 2 s, maximum sampled age={maximum} ms")
        check_slots(mailbox)
        data = capture(mailbox, 512, 1, relax_only=True)
        f = data["frames"]
        dt = f["sample_dt_us"]
        print(f'Frozen {len(f)} frames, CRC32={data["crc32"]:#010x}, gaps=0, '
              f'{data["kib_s"]:.1f} KiB/s, dt min/mean/max='
              f'{dt.min()}/{dt.mean():.1f}/{dt.max()} us, max IMU age={f["imu_age_us"].max()} us')
        if output:
            save_capture(data, output, torque)
            print(f"Saved {output}.npz and {output}.csv ({torque} torque)")
        before = relaxed(mailbox)
        require(before.heartbeat_alive and
                before.heartbeat_timeout_count == initial.heartbeat_timeout_count,
                "Heartbeat lost before disconnect test")
        beat.pause()
        time.sleep(0.4)
        lost = relaxed(mailbox)
        require(not lost.heartbeat_alive and lost.heartbeat_timeout_count ==
                (before.heartbeat_timeout_count + 1) & MASK32, "Missing heartbeat timeout")
        beat.resume()
        recovered = wait_alive(mailbox)
        require(recovered.heartbeat_timeout_count == lost.heartbeat_timeout_count,
                "Repeated timeout")
        mailbox.command(Opcode.PING)
        relaxed(mailbox, Slot.FACTORY)
        require(beat.error is None, f"Heartbeat transport failure: {beat.error}")
        print("Heartbeat disconnect, recovery and final PING passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--elf", default="build/Ident/CtrBoard-H7_ALL.elf")
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--host", default="127.0.0.1", help="Tcl host sharing the dump directory")
    parser.add_argument("--port", "--tcl-port", type=int, default=6666)
    interface = parser.add_mutually_exclusive_group()
    interface.add_argument("--openocd-cfg", help="Start local OpenOCD with this interface cfg")
    interface.add_argument("-Tcp", "--tcp", action="store_true",
                           help="Start local OpenOCD with .vscode/cmsis-dap-tcp.cfg")
    parser.add_argument("--iterations", type=int, default=50)
    parser.add_argument("--output", help="Optional NPZ and CSV path prefix")
    parser.add_argument("--torque", choices=["effective", "feedback"], default="effective")
    args = parser.parse_args()
    symbols = resolve_symbols(args.elf, args.nm)
    with open_session(args) as client:
        mailbox = Mailbox(client, symbols["g_gimbal_tune_mailbox"],
                          symbols["g_gimbal_capture_buf"])
        benchmark(mailbox, args.iterations, args.output, args.torque)
    print("Stage 2 Level 7 passed")


if __name__ == "__main__":
    main()
