"""Host-only protocol tests. The loopback server is an in-memory Tcl/MCU model."""

import contextlib
import ctypes as ct
import io
from pathlib import Path
import re
import socket
import socketserver
import shutil
import subprocess
import struct
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import zlib

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.gimbal_tune.capture import capture, save_capture
from tools.gimbal_tune.decode import SAMPLE, Flag, decode
from tools.gimbal_tune.link_bench import benchmark
from tools.gimbal_tune.openocd_client import OpenOCDClient, resolve_symbols
from tools.gimbal_tune.swd_mailbox import (
    Ack, CaptureState, GimbalTuneMailboxV1 as M, GimbalTuneParamV1 as Param,
    MAGIC, Mailbox, Opcode, Slot, TrajConfig, command_payload,
)

BASE, BUFFER = 0x20001000, 0x24002000


class LayoutTests(unittest.TestCase):
    def test_layout(self):
        self.assertEqual((SAMPLE.itemsize, ct.sizeof(Param), ct.sizeof(M)), (64, 164, 440))
        self.assertEqual([SAMPLE.fields[k][1] for k in SAMPLE.names],
                         [0, 4, 8, 10, 12, 16, 20, 24, 28, 32, 36, 40, 44, 46, 48,
                          50, 52, 54, 56, 58, 60, 62, 63])
        self.assertEqual([getattr(M, k).offset for k, _ in M._fields_],
                         [0, 4, 6, 8, 12, 16, 20, 24, 28, 30, 32, 36, 40, 44,
                          208, 212, 214, 216, 220, 224, 228, 232, 233, 234, 235,
                          236, 240, 244, 248, 252, 256, 257, 258, 259, 260, 261, 264,
                          268, 272, 276])
        self.assertEqual(ct.sizeof(TrajConfig), 52)
        self.assertEqual([getattr(TrajConfig, k).offset for k, _ in TrajConfig._fields_],
                         [0, 1, 2, 3, *range(4, 52, 4)])
        self.assertEqual([getattr(Param, k).offset for k, _ in Param._fields_],
                         list(range(0, 164, 4)))
        self.assertEqual(Param.mbc_j_pit.offset, 80)
        self.assertEqual(Param.mbc_pit_wo.offset, 104)
        self.assertEqual(Param.mbc_yaw_torque_max.offset, 152)

    @unittest.skipUnless(shutil.which("arm-none-eabi-gdb") and
                         Path("build/Ident/CtrBoard-H7_ALL.elf").is_file(),
                         "Offline ABI comparison needs the Ident ELF and ARM GDB")
    def test_ident_elf_layout(self):
        # Resolve sizeof and each offset from debug info. No target connection.
        types = {"GimbalSampleV1": (SAMPLE.itemsize,
                                    {k: v[1] for k, v in SAMPLE.fields.items()})}
        for t in (Param, M, TrajConfig):
            name = "GimbalTrajConfigV1" if t is TrajConfig else t.__name__
            types[name] = (ct.sizeof(t), {k: getattr(t, k).offset for k, _ in t._fields_})
        for name, (size, fields) in types.items():
            with self.subTest(name=name):
                cmd = ["arm-none-eabi-gdb", "-nx", "-batch", "build/Ident/CtrBoard-H7_ALL.elf",
                       "-ex", f"p/d sizeof({name})"]
                for k in fields:
                    cmd += ["-ex", f"p/d (unsigned)&(({name}*)0)->{k}"]
                output = subprocess.check_output(cmd, text=True)
                values = list(map(int, re.findall(r"\$\d+ = (\d+)", output)))
                self.assertEqual(values, [size, *fields.values()])

    def test_crc(self):
        self.assertEqual(zlib.crc32(b"123456789"), 0xCBF43926)
        p = Param(5, *range(1, 41))
        payload = command_payload(Opcode.APPLY_CANDIDATE, 42, 99, p, flags=3)
        self.assertEqual(payload, struct.pack("<HHIIII40f", 2, 3, 42, 99,
                                              0xE1A9BB1C, 5, *range(1, 41)))

    def test_decode_and_export(self):
        def frame(seq, stamp, flags):
            return struct.pack("<IIHH8f4h2H2hHBB", seq, stamp, 100, flags,
                               0, 0, np.pi / 3, 0.5, 1, 2, 0.25, -0.25,
                               -4938, 4000, -4000, 2000, 4096, 6144, -3125, 1000, 1000, 1, 0)
        raw = (frame(0xFFFFFFFE, 0xFFFFFF00, Flag.ACTIVE | Flag.MOTOR_OK) +
               frame(0, 1744, Flag.ACTIVE | Flag.PIT_SAT) + frame(4, 5744, Flag.ACTIVE))
        data = decode(raw, zlib.crc32(raw), 2)
        np.testing.assert_array_equal(data["t_us"], [0xFFFFFF00, 2**32 + 1744, 2**32 + 5744])
        np.testing.assert_array_equal(data["gaps"], [2])
        self.assertAlmostEqual(data["u_pit_req"][0], -1.2345)
        self.assertEqual(data["pit_fb_torque"][0], -0.5)
        self.assertEqual(data["yaw_fb_torque"][0], 0.25)
        self.assertEqual(data["pit_omega_motor"][0], -3.125)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "trial")
            save_capture(data, path)
            with np.load(path.with_suffix(".npz")) as npz:
                self.assertEqual(npz["frames"].tobytes(), raw)
                self.assertEqual(npz["crc32"], zlib.crc32(raw))
            csv = np.genfromtxt(path.with_suffix(".csv"), names=True, delimiter=",")
            self.assertEqual(csv.dtype.names, ("t_us", "active", "pit", "yaw",
                                                "gyro_pit", "gyro_yaw", "u_pit", "u_yaw"))
            np.testing.assert_array_equal(csv["active"], [1, 0, 0])
            self.assertAlmostEqual(csv["gyro_yaw"][0], 4, places=5)
            self.assertEqual(csv["u_pit"][0], 0.25)
            save_capture(data, path, "feedback")
            csv = np.genfromtxt(path.with_suffix(".csv"), names=True, delimiter=",")
            self.assertEqual(csv["u_pit"][0], -0.5)

    def test_invalid_data(self):
        for bad in (b"", b"x", bytes(64)):
            with self.assertRaises(ValueError):
                decode(bad, 0)
        with self.assertRaises(ValueError):
            Param().copy(unknown_gain=3)

    def test_nm(self):
        with patch("subprocess.check_output", return_value=(
                "20001000 B g_gimbal_tune_mailbox\n24002000 B g_gimbal_capture_buf\n")):
            self.assertEqual(resolve_symbols("ident.elf"),
                             {"g_gimbal_tune_mailbox": BASE, "g_gimbal_capture_buf": BUFFER})
        with patch("subprocess.check_output", return_value=""):
            with self.assertRaises(ValueError):
                resolve_symbols("release.elf")


class Board:
    def __init__(self):
        self.memory = bytearray(512)
        self.m = M.from_buffer(self.memory)
        self.m.magic, self.m.version, self.m.struct_size = MAGIC, 2, 440
        self.m.capture_buf_addr, self.m.capture_capacity_frames, self.m.sample_size = BUFFER, 4096, 64
        self.factory = Param(pit_ang_p=8, pit_omg_out_limit=2.223, mbc_pit_wo=30)
        self.active = self.factory
        self.good = self.factory.copy(pit_ang_p=7)
        self.writes = []
        self.beat = None
        self.drop_connection = self.tear_status = self.corrupt_dump = False

    def tick(self):
        m = self.m
        m.mcu_tick_count += 1
        m.status_seq = 2 * m.mcu_tick_count
        if self.beat is not None:
            m.heartbeat_age_ms = int((time.monotonic() - self.beat) * 1000)
            if m.heartbeat_alive and m.heartbeat_age_ms >= 200:
                m.heartbeat_timeout_count += 1
                m.heartbeat_alive = 0

    def execute(self):
        m = self.m
        m.ack_seq, m.ack_status = m.cmd_seq, Ack.OK
        op, p = m.cmd_opcode, m.cmd_param
        if zlib.crc32(self.memory[28:40] + self.memory[44:208]) != m.cmd_crc32:
            m.ack_status = Ack.ERR_BAD_CRC
        elif 2 <= op <= 5 and m.gimbal_mode:
            m.ack_status = Ack.ERR_INVALID_STATE
        elif op == Opcode.APPLY_CANDIDATE:
            if p.pit_omg_out_limit > 2.2231 or (p.flags & 1 and p.mbc_pit_wo >= 120):
                m.ack_status = Ack.ERR_INVALID_PARAM
            else:
                self.active, m.active_slot = p.copy(), Slot.CANDIDATE
        elif op == Opcode.PROMOTE_LAST_GOOD:
            self.good, m.active_slot = self.active, Slot.LAST_GOOD
        elif op == Opcode.ROLLBACK_LAST_GOOD:
            self.active, m.active_slot = self.good, Slot.LAST_GOOD
        elif op == Opcode.RESTORE_FACTORY:
            self.active, m.active_slot = self.factory, Slot.FACTORY
        elif op == Opcode.READ_ACTIVE_PARAM:
            m.active_param = self.active
        elif op == Opcode.CAPTURE_START:
            m.capture_state = CaptureState.FROZEN
            m.capture_id += 1
            m.capture_frames, m.capture_decim = m.cmd_arg0, m.cmd_arg1
            f = np.zeros(m.capture_frames, dtype=SAMPLE)
            f["seq"] = np.arange(len(f)) * m.capture_decim
            f["control_us"] = f["seq"] * 1000
            f["sample_dt_us"] = 1000
            self.raw = f.tobytes()
            m.capture_crc32 = zlib.crc32(self.raw)
            if self.corrupt_dump:
                self.raw = b"x" + self.raw[1:]

    def rpc(self, cmd):
        self.tick()
        if cmd.startswith("dump_image"):
            path, addr, n = re.fullmatch(r"dump_image \{(.+)\} (0x\w+) (\d+)", cmd).groups()
            i = int(addr, 0) - BUFFER
            Path(path).write_bytes(self.raw[i:i + int(n)])
            return "dumped"
        action, addr, width, values = cmd.split(maxsplit=3)
        i, w = int(addr, 0) - BASE, int(width) // 8
        if action == "read_memory":
            if self.tear_status and i == 208:
                self.tear_status = False
                self.m.status_seq |= 1
            return " ".join(hex(int.from_bytes(self.memory[j:j+w], "little"))
                            for j in range(i, i + w * int(values), w))
        assert action == "write_memory"
        data = b"".join(int(v, 0).to_bytes(w, "little") for v in values.strip("{}").split())
        self.writes.append((i, len(data)))
        self.memory[i:i+len(data)] = data
        if i == 20:
            self.beat = time.monotonic()
            self.m.heartbeat_alive = 1
        if i == 24:
            self.execute()
        return ""


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        command = bytearray()
        board = self.server.board
        while byte := self.rfile.read(1):
            if byte != b"\x1a":
                command.extend(byte)
                continue
            reply = board.rpc(command.decode()).encode()
            command.clear()
            if board.drop_connection:
                board.drop_connection = False
                return
            if reply:
                self.wfile.write(reply)
            self.wfile.write(b"\x1a")


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        server = socketserver.TCPServer(("127.0.0.1", 0), Handler)
        self.board = server.board = Board()
        thread = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.client = OpenOCDClient(*server.server_address)
        self.addCleanup(self.client.close)
        self.mailbox = Mailbox(self.client, BASE, BUFFER, timeout=0.3)

    def test_header_before_writes(self):
        for addr in (BUFFER + 1, 0x24020000, 0):
            with self.assertRaises(ValueError):
                Mailbox(self.client, BASE, addr)
        self.board.m.magic = 0
        with self.assertRaises(ValueError):
            self.mailbox.verify_header()
        self.assertEqual(self.board.writes, [])

    def test_transport_and_reconnect(self):
        self.client.write_bytes(BASE + 451, b"\x1a\x00\xff")
        self.board.drop_connection = True
        self.assertEqual(self.client.read_bytes(BASE + 451, 3), b"\x1a\x00\xff")
        self.board.drop_connection = True
        with self.assertRaises(ConnectionError):
            self.client.write_u32(BASE + 448, 9)
        self.assertEqual(self.client.read_u32(BASE + 448), 9)
        self.assertEqual(self.board.writes.count((448, 4)), 1)
        self.board.tear_status = True
        s = self.mailbox.status()
        self.assertEqual(s.status_seq, 2 * s.mcu_tick_count)

    def test_atomic_command_and_wrap(self):
        self.board.m.cmd_seq = self.board.m.ack_seq = 0xFFFFFFFF
        s = self.mailbox.command(Opcode.PING)
        self.assertEqual(s.ack_seq, 0)
        self.assertEqual(self.board.writes, [(28, 180), (24, 4)])
        self.mailbox.command(Opcode.PING, corrupt=True, expected=Ack.ERR_BAD_CRC)
        self.board.m.gimbal_mode = 1
        self.mailbox.command(Opcode.RESTORE_FACTORY, expected=Ack.ERR_INVALID_STATE)
        with self.assertRaises(RuntimeError):
            self.mailbox.command(Opcode.APPLY_CANDIDATE)

    def test_outstanding_transaction(self):
        self.board.m.cmd_seq = 4
        self.mailbox.timeout = 0.02
        with self.assertRaises(TimeoutError):
            self.mailbox.command(Opcode.PING)
        self.assertFalse(self.board.writes)

    def test_dump(self):
        data = capture(self.mailbox, 130, 3)
        self.assertEqual(data["frames"].tobytes(), self.board.raw)
        self.board.corrupt_dump = True
        with self.assertRaisesRegex(ValueError, "CRC32"):
            capture(self.mailbox, 32)

    def test_level7_rollback_disconnect_recovery(self):
        original = bytes(self.board.good)
        with contextlib.redirect_stdout(io.StringIO()), tempfile.TemporaryDirectory() as tmp:
            benchmark(self.mailbox, output=Path(tmp, "bench"))
            self.assertTrue(Path(tmp, "bench.csv").is_file())
            self.assertTrue(Path(tmp, "bench.npz").is_file())
        self.assertEqual(bytes(self.board.good), original)
        self.assertEqual(bytes(self.board.active), bytes(self.board.factory))
        self.assertEqual(self.board.m.heartbeat_timeout_count, 1)
        self.assertEqual(self.board.m.heartbeat_alive, 1)
        self.assertEqual(self.board.m.cmd_opcode, Opcode.PING)
        self.assertGreater(self.board.writes.count((20, 4)), 10)

    def test_bench_rejects_active(self):
        self.board.m.gimbal_mode = 1
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, "RELAX"):
            benchmark(self.mailbox)
        self.assertFalse(self.board.writes)


if __name__ == "__main__":
    unittest.main()
