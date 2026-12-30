"""Offline mailbox and CLI tests with a simulated MCU. No hardware access."""

import contextlib
import ctypes as ct
import io
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock
import zlib

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.gimbal_tune.decode import SAMPLE
from tools.gimbal_tune.dry_run_check import run_dry, status_line, verify_capture
from tools.gimbal_tune.swd_mailbox import (AbortReason, CaptureState, GimbalTuneMailboxV1 as M,
                                           IdentFlag, IdentState, MAGIC, Mailbox, Opcode,
                                           RcSwitch, TrajConfig, TrajKind, VERSION,
                                           command_payload)


class Sim:
    address = 0x20001000
    capture_address = 0x24001000

    def __init__(self):
        self.m = M(magic=MAGIC, version=VERSION, struct_size=ct.sizeof(M),
                   capture_buf_addr=self.capture_address, capture_capacity_frames=4096,
                   sample_size=64, ident_flags=3, rc_sw_l=RcSwitch.TOP, rc_sw_r=RcSwitch.TOP,
                   safe_pit_lo=-0.3, safe_pit_hi=0.2)
        self.frames = np.zeros(4, dtype=SAMPLE)
        self.frames["flags"] = 0x600
        self.ops = []
        self.ticks = 0
        self.freeze = True

    def read_bytes(self, address, size):
        offset = address - self.address
        m = self.m
        if offset == M.ack_seq.offset and m.ident_state == IdentState.RUNNING:
            self.ticks += 1
            if self.ticks >= 3:
                if self.freeze:
                    m.ident_state = IdentState.CAPTURE_READY
                    m.capture_state = CaptureState.FROZEN
                elif not m.heartbeat_alive:
                    self.abort(AbortReason.HEARTBEAT_TIMEOUT)
            if self.ticks == 4 and not self.freeze:
                m.heartbeat_alive = 0
        return bytes(m)[offset:offset + size]

    def read_u32(self, addr):
        return struct.unpack("<I", self.read_bytes(addr, 4))[0]

    def write_bytes(self, addr, payload):
        assert addr == self.address + M.cmd_opcode.offset
        assert len(payload) == 180
        assert zlib.crc32(payload[:12] + payload[16:]) == struct.unpack_from("<I", payload, 12)[0]
        ct.memmove(ct.addressof(self.m) + M.cmd_opcode.offset, payload, len(payload))

    def write_u32(self, addr, value):
        m = self.m
        if addr == self.address + M.host_heartbeat_seq.offset:
            m.host_heartbeat_seq = value
            m.heartbeat_alive = 1
            return
        assert addr == self.address + M.cmd_seq.offset
        m.cmd_seq = m.ack_seq = value
        self.ops.append(m.cmd_opcode)
        if m.cmd_opcode == Opcode.TRAJ_START:
            cfg = TrajConfig.from_buffer_copy(m.cmd_param)
            assert cfg.flags == 3
            m.ident_flags |= IdentFlag.DRY_RUN
            m.ident_state = IdentState.RUNNING
            m.capture_state = CaptureState.RECORDING
            m.capture_id += 1
            m.capture_decim = cfg.capture_decim
            m.capture_frames = len(self.frames)
            self.frames["seq"] = np.arange(len(self.frames)) * m.capture_decim
            m.capture_crc32 = zlib.crc32(self.frames.tobytes())
        elif m.cmd_opcode == Opcode.TRAJ_ABORT:
            self.abort(AbortReason.HOST_ABORT)
        elif m.cmd_opcode == Opcode.IDENT_CLEAR_FAULT:
            m.ident_state = IdentState.DISARMED
            m.ident_abort_reason = AbortReason.NONE

    def abort(self, reason):
        self.m.ident_state = IdentState.FAULT_LATCHED
        self.m.ident_abort_reason = reason
        self.m.capture_state = CaptureState.FROZEN

    def dump_image(self, addr, size):
        assert addr == self.capture_address and size == self.frames.nbytes
        return self.frames.tobytes()


class Stage3(unittest.TestCase):
    def setUp(self):
        self.sim = Sim()
        self.mb = Mailbox(self.sim, self.sim.address, self.sim.capture_address)
        self.log = io.StringIO()
        self.enterContext(contextlib.redirect_stdout(self.log))

    def test_payload(self):
        for k in range(1, 7):
            cfg = TrajConfig(TrajKind(k), cycles=2, pit_center=-0.1)
            wire = command_payload(Opcode.TRAJ_START, param=cfg)
            prefix = struct.pack("<HHII", 16, 0, 0, 0)
            body = struct.pack("<4B12f112x", k, 2, 3, 1, -0.1, 0.05, 0.3, 0.5, 5, 1,
                               0.3, 0.3, 30, 0.05, 0.2, 0.4)
            self.assertEqual(wire, prefix + struct.pack("<I", zlib.crc32(prefix + body)) + body)
        with self.assertRaises(TypeError):
            command_payload(Opcode.TRAJ_START)
        with self.assertRaises(TypeError):
            command_payload(Opcode.APPLY_CANDIDATE, param=cfg)
        with self.assertRaises(ValueError):
            TrajConfig(flags=256)

    def test_status_and_v1_rejection(self):
        line = status_line(self.mb.status())
        for field in ("rc_online=1", "rc_sw_l=TOP", "rc_sw_r=TOP", "sticks_centered=1",
                      "ident_state=DISARMED", "abort_reason=NONE", "safe_pit_lo=-0.3000",
                      "safe_pit_hi=0.2000"):
            self.assertIn(field, line)
        self.sim.m.version = 1
        with self.assertRaises(ValueError):
            self.mb.verify_header()
        self.assertFalse(self.sim.ops)

    def test_run_dry(self):
        data = run_dry(self.mb)
        self.assertEqual(len(data["frames"]), 4)
        self.assertIn("max |u_pit_eff| = 0.0 max |u_yaw_eff| = 0.0", self.log.getvalue())
        self.assertEqual(self.sim.ops, [16])

    def test_host_abort(self):
        run_dry(self.mb, watch=True, inject="host")
        self.assertEqual(self.mb.status().ident_abort_reason, AbortReason.HOST_ABORT)
        with self.assertRaisesRegex(RuntimeError, "fault latched"):
            run_dry(self.mb)
        self.assertEqual(self.mb.clear_fault().ident_state, IdentState.DISARMED)
        self.assertEqual(self.sim.ops, [16, 17, 18])

    def test_heartbeat_abort(self):
        self.sim.freeze = False
        run_dry(self.mb, watch=True, inject="heartbeat")
        self.assertTrue(self.mb.status().heartbeat_alive)
        self.assertEqual(self.mb.status().ident_abort_reason, AbortReason.HEARTBEAT_TIMEOUT)
        self.assertEqual(self.sim.ops, [16])

    def test_requires_abort(self):
        with self.assertRaisesRegex(RuntimeError, "Expected abort"):
            run_dry(self.mb, watch=True)

    def test_precheck(self):
        self.sim.m.rc_sw_r = RcSwitch.MID
        with self.assertRaisesRegex(RuntimeError, "online RC"):
            run_dry(self.mb)
        self.assertFalse(self.sim.ops)
        self.assertEqual(self.sim.m.host_heartbeat_seq, 0)

    def test_zero_output_and_integrity(self):
        run_dry(self.mb)
        s = self.mb.status()
        for field, value in (("u_pit_eff", 1e-8), ("u_yaw_eff", np.nan), ("mode", 1),
                             ("u_pit_req_q", -1), ("flags", 0x601), ("flags", 0)):
            with self.subTest(field=field, value=value):
                frame = self.sim.frames.copy()
                frame[field][2] = value
                s.capture_crc32 = self.sim.m.capture_crc32 = zlib.crc32(frame.tobytes())
                self.sim.dump_image = Mock(return_value=frame.tobytes())
                with self.assertRaisesRegex(RuntimeError, "zero-output"):
                    verify_capture(self.mb, s, 0, 1)
        with self.assertRaisesRegex(RuntimeError, "fresh"):
            verify_capture(self.mb, s, 1, 1)
        self.sim.dump_image = Mock(return_value=bytes(256))
        with self.assertRaisesRegex(ValueError, "CRC32"):
            verify_capture(self.mb, s, 0, 1)


if __name__ == "__main__":
    unittest.main()
