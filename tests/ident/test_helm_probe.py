"""Helm OpenOCD integration with simulated Tcl and SIZ0 device memory."""
from contextlib import redirect_stderr, redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import re
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import sysid_cli as cli
from zero_protocol import IDENTITY
from tools.ident.audit_session import audit
from tools.ident.transport import Probe, layout, task_report

if __package__:
    from .test_ident_protocol import Wire
else:
    from test_ident_protocol import Wire


BASE, TASKS = 0x20001000, 0x24042000
UID = "000000010000000200000003"


def watermark(boot, session):
    row = struct.pack("<II16s", 7, 320, b"sysid_zero")
    head = struct.pack("<7I", 0x314d5748, boot, session, 1, 12345, 2345, 3456)
    return (head + struct.pack("<I", zlib.crc32(head + row)) + row).ljust(1568, b"\0")


class TclSocket:
    """Only the test process handles the client socket, Tcl and dump files."""
    def __init__(self, board):
        self.board = board
        self.target = "stm32h7x.cpu0"
        self.state = "running"
        self.commands = []
        self.closed = False
        self.reply = b""

    def setsockopt(self, *args):
        pass

    def close(self):
        self.closed = True

    def recv(self, size):
        result, self.reply = self.reply[:size], self.reply[size:]
        return result

    def sendall(self, data):
        assert data.endswith(b"\x1a") and not self.closed
        cmd = data[:-1].decode()
        self.commands.append(cmd)
        if cmd == "target current":
            reply = self.target
        elif cmd == "stm32h7x.cpu0 curstate":
            reply = self.state
        elif cmd.startswith("read_memory "):
            addr, bits, n = [int(v, 0) for v in cmd.split()[1:]]
            assert bits == 32
            if addr == 0x1ff1e800:
                raw = struct.pack("<3I", *self.board.uid)
            elif addr >= TASKS:
                session = int.from_bytes(self.board.read_bytes(136, 4), "little")
                raw = watermark(456, session)[addr-TASKS:addr-TASKS+n*4]
            else:
                raw = self.board.read_bytes(addr-BASE, n*4)
                if addr == BASE:
                    fields = list(IDENTITY.unpack(raw))
                    fields[8], fields[9], fields[14], fields[15] = 3, 0x24002000, Probe.board, TASKS
                    raw = IDENTITY.pack(*fields)
            reply = " ".join(map(hex, struct.unpack(f"<{n}I", raw)))
        elif cmd.startswith("write_memory "):
            _, addr, bits, values = cmd.split(maxsplit=3)
            assert bits == "32"
            payload = b"".join(struct.pack("<I", int(v, 0)) for v in values.strip("{}").split())
            self.board.write_bytes(int(addr, 0)-BASE, payload)
            reply = ""
        elif cmd.startswith("dump_image "):
            path, addr, n = re.fullmatch(r"dump_image \{([^}]+)\} (\S+) (\d+)", cmd).groups()
            Path(path).write_bytes(self.board.dump_image(self.board.data + int(addr, 0) - 0x24002000, int(n)))
            reply = ""
        else:
            raise AssertionError(cmd)
        self.reply = reply.encode() + b"\x1a"


class ProbeTests(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.elf = self.folder/"test.elf"
        self.elf.write_bytes(b"host-only fixture")
        self.elf.with_suffix(".ident.json").write_text(json.dumps(dict(
            build=123, sha256=hashlib.sha256(self.elf.read_bytes()).hexdigest())))
        self.board = Wire()
        self.addCleanup(self.board.close)
        self.nm = self.enterContext(patch("tools.ident.transport.subprocess.check_output",
            return_value="20001000 160 B g_sysid_mailbox\n24002000 40000 B g_sysid_frames\n"
                         "24042000 620 B g_sysid_tasks\n"))
        self.sock = TclSocket(self.board)
        self.connect = self.enterContext(patch("socket.create_connection", return_value=self.sock))

    def test_wrong_service_halted_busy_and_wrong_uid(self):
        for target, state, uid in [("not OpenOCD", "running", UID),
                                   ("stm32h7x.cpu0", "halted", UID),
                                   ("stm32h7x.cpu0", "running", "0"*24)]:
            sock = TclSocket(self.board)
            sock.target, sock.state = target, state
            self.connect.return_value = sock
            with self.subTest(target=target, state=state), self.assertRaises((ConnectionError,ValueError)):
                Probe(self.elf, uid, 6666)
            self.assertTrue(sock.closed)
            self.assertFalse(any("write" in cmd for cmd in sock.commands))
        self.connect.side_effect = ConnectionRefusedError("busy")
        with self.assertRaises(ConnectionRefusedError):
            Probe(self.elf, UID, 6666)
        self.assertEqual(self.connect.call_count, 4)
        self.assertFalse(self.board.writes)

    def test_wrong_elf_or_overlapping_symbols_prevent_connect(self):
        self.nm.return_value = self.nm.return_value.replace("24042000", "24002020")
        with self.assertRaisesRegex(ValueError, "unsafe"):
            Probe(self.elf, UID, 6666)
        self.nm.return_value = ""
        with self.assertRaisesRegex(ValueError, "missing"):
            layout(self.elf)
        self.elf.write_bytes(b"modified")
        with self.assertRaisesRegex(ValueError, "digest"):
            Probe(self.elf, UID, 6666)
        self.connect.assert_not_called()

    def test_tcl_dry_run_end_to_end(self):
        out = io.StringIO()
        with patch.object(Probe, "poll", self.board.poll), redirect_stdout(out), \
             redirect_stderr(io.StringIO()):
            cli.main(["identify", "--dry-run", "--axis", "pitch", "--elf", str(self.elf),
                      "--uid", UID, "--output", str(self.folder), "--json"])
        result = json.loads(out.getvalue())
        self.assertEqual(result["final"]["state"], "CLOSED")
        self.assertEqual(result["resources"]["tasks"][0]["min_stack_bytes"], 320)
        folder = Path(result["directory"])
        self.assertEqual(audit(folder)["frames"], 192)
        first = folder / "capture-1.bin"
        first.write_bytes((folder/"capture-2.bin").read_bytes())
        with self.assertRaisesRegex(ValueError, "CRC"):
            audit(folder)
        self.assertEqual(self.board.chunks, 6)
        self.assertEqual(self.board.commits, list(range(1, 8)))
        self.assertTrue(self.sock.closed)
        self.connect.assert_called_once()

    def test_tcl_disconnect_does_not_reconnect(self):
        probe = Probe(self.elf, UID, 6666)
        self.addCleanup(probe.close)
        self.sock.recv = lambda n: b""
        for _ in range(2):
            with self.assertRaises(ConnectionError):
                probe.check()
        self.connect.assert_called_once()
        self.assertTrue(self.sock.closed)
        self.assertFalse(self.board.writes)

    def test_task_report_rejects_stale_or_torn_data(self):
        raw = watermark(456, 71)
        for bad in (watermark(456, 70), watermark(455, 71), raw[:48], raw[:32]+bytes(24)):
            with self.assertRaises(ValueError):
                task_report(bad, 456, 71)
        report = task_report(raw, 456, 71)
        self.assertEqual((report["largest_start"], report["min_heap"]), (12345, 2345))


if __name__ == "__main__":
    unittest.main()
