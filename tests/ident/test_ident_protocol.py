"""SIZ0 fault injection against the host build of the C++ firmware session."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import zlib

SYS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SYS))
import sysid_cli as cli
from zero_protocol import IDENTITY, Link, NAMES, STATUS, verify
from tools.ident.simulator import Simulator


class Wire(Simulator):
    """Modify real protocol traffic only. No synthetic successful acknowledgements."""
    def __init__(self):
        super().__init__()
        self.fault = ""
        self.writes = []
        self.commits = []
        self.chunks = 0
        self.cut = None
        self.missed = 0

    def write_bytes(self, addr, data):
        self.writes.append((addr, data))
        if addr == 64 and self.fault == "half-body":
            data = data[:20]
            self.cut = len(self.writes)
        if addr == 108:
            self.commits.append(int.from_bytes(data, "little"))
            if self.fault == "lost-commit-reply" and len(self.commits) == 2:
                super().write_bytes(addr, data)
                self.rpc("tick", 0, 4)
                self.cut = len(self.writes)
                raise ConnectionError("lost write reply")
        super().write_bytes(addr, data)

    def read_bytes(self, addr, count):
        raw = super().read_bytes(addr, count)
        if addr == 0 and count == 64:
            fields = list(IDENTITY.unpack(raw))
            if self.fault == "reset" and self.chunks:
                fields[4] += 1
                self.cut = len(self.writes)
            if self.fault == "old-version":
                fields[1] = 1
            if self.fault == "old-gimt":
                fields[0] = 0x544d4947
            if self.fault == "wrong-board":
                fields[14] += 1
            if self.fault == "wrong-elf":
                fields[3] += 1
            return IDENTITY.pack(*fields)
        if addr != 128 or count != STATUS.size:
            return raw
        s = dict(zip(NAMES, STATUS.unpack(raw), strict=True))
        if self.fault == "torn":
            s["mirror"] -= 2
        if s["ack"] == 2:
            if (self.fault == "miss-once" and not self.missed) or self.fault == "lost-ack":
                self.missed += 1
                s["ack"] = 1
            if self.fault == "wrong-ack":
                s["ack_crc"] ^= 1
                self.cut = len(self.writes)
        if s["capture"] == 3:
            if self.fault == "old":
                s["number"] += 1
                self.cut = len(self.writes)
            if self.fault == "changed" and self.chunks:
                s["attempt"] += 1
                self.cut = len(self.writes)
            if self.fault == "other-session":
                s["session"] += 1
                self.cut = len(self.writes)
        return STATUS.pack(*s.values())

    def dump_image(self, addr, count):
        self.chunks += 1
        raw = super().dump_image(addr, count)
        if self.chunks == 2:
            if self.fault == "disconnect":
                self.cut = len(self.writes)
                raise ConnectionError("disconnected")
            if self.fault == "short":
                self.cut = len(self.writes)
                return raw[:-1]
            if self.fault == "crc":
                return bytes([raw[0] ^ 1]) + raw[1:]
        return raw


class SessionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.board = Wire()
        self.addCleanup(self.board.close)
        self.enterContext(redirect_stderr(io.StringIO()))

    def run_fault(self, fault):
        self.board.fault = fault
        link = Link(self.board)
        link.ack_timeout = .03 if fault == "lost-ack" else 4
        with self.assertRaises((OSError, ValueError)):
            cli.rehearse(link, self.folder, sim=True, frames=64)
        report = json.loads((self.folder/"failure.json").read_bytes())
        self.assertFalse(report["deployable"])
        if fault != "crc":
            self.assertEqual(report["final"]["state"], "UNKNOWN")
            count = len(self.board.writes)
            if self.board.cut is not None:
                self.assertEqual(self.board.cut, count)
            for action in (link.pulse, link.stop):
                with self.assertRaises(ConnectionError):
                    action()
            self.assertEqual(len(self.board.writes), count)
        return report

    def test_closed_and_fresh_session(self):
        a = cli.rehearse(Link(self.board), self.folder, sim=True, retry=True, frames=4)
        end = a["final"]
        self.assertEqual((end["state"], end["retries"], end["released"]), ("CLOSED", 1, 4))
        self.assertEqual(self.board.commits, list(range(1, 10)))
        for item in a["captures"]:
            file = self.folder / f'capture-{item["number"]}.bin'
            check = verify(json.loads(file.with_suffix(".json").read_bytes()), file.read_bytes())
            self.assertEqual(item["crc32"], check["crc32"])
        n = len(self.board.writes)
        with self.assertRaises(RuntimeError):
            cli.rehearse(Link(self.board), self.folder, sim=True)
        self.assertEqual(n, len(self.board.writes))
        result = cli.clear_session(Link(self.board), self.folder, end["boot"], end["session"])
        self.assertEqual(result["final"]["state"], "IDLE")
        self.assertEqual([addr for addr, data in self.board.writes[n:]], [64, 108])
        new = self.folder/"next"
        new.mkdir()
        b = cli.rehearse(Link(self.board), new, sim=True, frames=4)["final"]
        self.assertGreater(b["session"], end["session"])
        self.assertEqual((b["serial"], b["grants"], b["returns"], b["nonzero"]), (2, 1, 1, 0))

    def test_disconnect_then_read_only_reconnect(self):
        self.run_fault("disconnect")
        self.assertEqual((self.folder/"capture-1.partial").stat().st_size, 4096)
        self.assertEqual(self.board.commits, [1, 2])
        self.board.fault = ""
        self.board.rpc("tick", 0, 250)
        writes = len(self.board.writes)
        s = Link(self.board).status()
        self.assertEqual((s["reason"], s["stopped"], s["capture"]), ("HEARTBEAT", 3, 3))
        args = ["--elf", "unused", "--uid", "unused", "--output", str(self.folder)]
        # Separate CLI invocations share only the simulated MCU.
        with patch.object(cli, "open_probe", return_value=self.board), \
             patch.object(self.board, "close"), redirect_stdout(io.StringIO()):
            cli.main(["status", *args])
            cli.main(["dump-sysid", *args, "--boot", str(s["boot"]), "--session",
                      str(s["session"]), "--number", "1"])
            with self.assertRaises(SystemExit):
                cli.main(["identify", "--dry-run", "--axis", "pitch", *args])
        self.assertEqual(len(self.board.writes), writes)
        raw = next(self.folder.glob("*/capture-1.bin")).read_bytes()
        self.assertEqual(zlib.crc32(raw), s["crc"])
        self.assertEqual(Link(self.board).status()["released"], 0)

    def test_corrupt_record_is_not_released(self):
        report = self.run_fault("crc")
        self.assertEqual(report["final"]["reason"], "CANCELLED")
        self.assertEqual(self.board.commits, [1, 2])
        self.assertEqual(self.board.writes[-1][0], 120)
        self.assertTrue((self.folder/"capture-1.bin").exists())
        self.assertEqual(report["final"]["capture"], 3)

    def test_short_chunk(self):
        self.run_fault("short")
        self.assertEqual((self.folder/"capture-1.partial").stat().st_size, 4096)

    def test_reset_during_dump(self):
        self.run_fault("reset")
        self.assertEqual(self.board.chunks, 1)

    def test_stale_record(self):
        self.run_fault("old")
        self.assertEqual(self.board.chunks, 0)

    def test_changed_descriptor(self):
        self.run_fault("changed")
        self.assertEqual(self.board.commits, [1, 2])

    def test_wrong_session(self):
        self.run_fault("other-session")
        self.assertEqual(self.board.chunks, 0)

    def test_partial_write_never_committed(self):
        self.run_fault("half-body")
        self.assertFalse(self.board.commits)
        self.assertEqual(Link(self.board).status()["grants"], 0)

    def test_pending_commit_blocks_first_heartbeat(self):
        self.board.write_bytes(108, struct.pack("<I", 1))
        with self.assertRaisesRegex(ConnectionError, "pending"):
            cli.rehearse(Link(self.board), self.folder, sim=True)
        self.assertEqual([a for a, _ in self.board.writes], [108])

    def test_crc_alone_cannot_hide_damaged_frames(self):
        result = cli.rehearse(Link(self.board), self.folder, sim=True, frames=4)
        s = result["events"][1]
        for offset, value in [(128, 8), (116, 1), (28, 0), (124, 3), (32, 0x7fc00000)]:
            data = bytearray((self.folder/"capture-1.bin").read_bytes())
            struct.pack_into("<I", data, offset, value)
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                verify(dict(s, crc=zlib.crc32(data)), data)

    def test_lost_commit_response(self):
        self.run_fault("lost-commit-reply")
        self.assertEqual(self.board.commits, [1, 2])
        self.assertEqual(Link(self.board).status()["accepted"], 2)

    def test_missing_ack_no_replay(self):
        self.run_fault("lost-ack")
        self.assertEqual(self.board.commits, [1, 2])
        self.assertGreater(self.board.missed, 1)

    def test_ack_identity_mismatch(self):
        self.run_fault("wrong-ack")
        self.assertEqual(self.board.commits, [1, 2])

    def test_missed_observation_is_polled_not_recommitted(self):
        self.board.fault = "miss-once"
        end = cli.rehearse(Link(self.board), self.folder, sim=True, frames=4)["final"]
        self.assertEqual(self.board.missed, 1)
        self.assertEqual(self.board.commits, list(range(1, 8)))
        self.assertEqual((end["accepted"], end["returns"]), (7, 1))

    def test_unknown_protocol_torn_snapshot_and_wrong_build_never_write(self):
        for bad in ("old-version", "old-gimt", "torn", "wrong-elf", "wrong-board"):
            self.board.fault = bad
            with self.subTest(bad=bad), self.assertRaises((ValueError, ConnectionError)):
                Link(self.board)
        self.assertFalse(self.board.writes)

    def test_ctrl_c_requests_confirmed_stop(self):
        with patch.object(cli, "capture", side_effect=KeyboardInterrupt), \
             self.assertRaises(KeyboardInterrupt):
            cli.rehearse(Link(self.board), self.folder, sim=True, frames=4)
        final = json.loads((self.folder/"failure.json").read_bytes())["final"]
        self.assertEqual((final["reason"], final["stopped"], final["owner"]), ("CANCELLED", 3, 0))
        self.assertEqual(self.board.writes[-1][0], 120)

    def test_cancelled_partial_requires_explicit_number_before_clear(self):
        link = Link(self.board)
        link.session = 71
        link.pulse()
        link.send(cli.PREPARE)
        link.wait(lambda s: s["phase"] == 3)
        link.send(cli.START, 1, 1, frames=100)
        stopped = link.stop()
        self.assertGreater(stopped["count"], 0)
        self.assertLess(stopped["count"], 100)
        writes = len(self.board.writes)
        for boot, session, number in [(456, 71, None), (456, 71, 2), (455, 71, 1), (456, 70, 1)]:
            with self.assertRaises(ValueError):
                cli.clear_session(Link(self.board), self.folder, boot, session, number)
        self.assertEqual(writes, len(self.board.writes))
        result = cli.clear_session(Link(self.board), self.folder, 456, 71, 1)
        self.assertFalse(result["archived"]["complete"])
        self.assertEqual(result["final"]["state"], "IDLE")
        with self.assertRaises(ValueError):
            verify(stopped, (self.folder/"capture-1.bin").read_bytes())

    def test_heartbeat_during_processing(self):
        original = cli.capture
        def process(*args):
            record = original(*args)
            if record["number"] == 1:
                before = sum(a == 112 for a, _ in self.board.writes)
                time.sleep(.15)
                self.assertGreater(sum(a == 112 for a, _ in self.board.writes), before)
            return record
        with patch.object(cli, "capture", process):
            result = cli.rehearse(Link(self.board), self.folder, sim=True, frames=4)
        self.assertEqual(result["final"]["state"], "CLOSED")


if __name__ == "__main__":
    unittest.main()
