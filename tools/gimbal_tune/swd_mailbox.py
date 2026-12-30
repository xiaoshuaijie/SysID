"""Little-endian GIMT v2. A single host publishes at most one unacknowledged command."""

import ctypes as ct
from enum import IntEnum, IntFlag
import struct
import threading
import time
import zlib

U8, U16, U32 = ct.c_uint8, ct.c_uint16, ct.c_uint32
VERSION = 2
MAGIC = 0x544D4947
MASK32 = 0xFFFFFFFF


class Opcode(IntEnum):
    NOP = 0
    PING = 1
    APPLY_CANDIDATE = 2
    PROMOTE_LAST_GOOD = 3
    ROLLBACK_LAST_GOOD = 4
    RESTORE_FACTORY = 5
    CAPTURE_START = 6
    CAPTURE_STOP = 7
    CAPTURE_CLEAR = 8
    READ_ACTIVE_PARAM = 9
    TRAJ_START = 16
    TRAJ_ABORT = 17
    IDENT_CLEAR_FAULT = 18


class TrajKind(IntEnum):
    NONE = 0
    PITCH_SWEEP = 1
    PITCH_SINE = 2
    YAW_TRAP = 3
    PITCH_STEP = 4
    YAW_STEP = 5
    YAW_SINE = 6


class IdentState(IntEnum):
    DISARMED = 0
    PRECHECK = 1
    MOVE_TO_START = 2
    SETTLING = 3
    RUNNING = 4
    BRAKING = 5
    HOLD = 6
    CAPTURE_READY = 7
    FAULT_LATCHED = 8


class AbortReason(IntEnum):
    NONE = 0
    INVALID_CONFIG = 1
    RC_OFFLINE = 2
    SWITCH_UNSAFE = 3
    STICK_INTERVENTION = 4
    HEARTBEAT_TIMEOUT = 5
    SENSOR_GUARD = 6
    SOFT_LIMIT = 7
    TRACKING_ERROR = 8
    SUSTAINED_SAT = 9
    HARD_TIMEOUT = 10
    HOST_ABORT = 11
    SWITCH_CHANGED = 12


class RcSwitch(IntEnum):
    UNKNOWN = 0
    TOP = 1
    MID = 2
    BOT = 3


class IdentFlag(IntFlag):
    RC_ONLINE = 1
    STICKS_CENTERED = 2
    DRY_RUN = 4
    TAKEOVER_ACTIVE = 8
    AUTO_ROLLED_BACK = 16


class TrajConfig(ct.LittleEndianStructure):
    FLAG_DRY_RUN = 1
    FLAG_CAPTURE_ENABLE = 2
    _fields_ = [(k, U8) for k in ("kind", "cycles", "flags", "capture_decim")] + [
        (k, ct.c_float) for k in (
            "pit_center", "pit_amp", "yaw_amp", "speed", "accel", "freq_hz",
            "settle_s", "hold_s", "max_duration_s", "pit_margin_rad",
            "max_pit_err_rad", "max_yaw_err_rad")]

    def __init__(self, kind=TrajKind.NONE, cycles=1, flags=3, capture_decim=1,
                 pit_center=0, pit_amp=0.05, yaw_amp=0.3, speed=0.5, accel=5, freq_hz=1,
                 settle_s=0.3, hold_s=0.3, max_duration_s=30, pit_margin_rad=0.05,
                 max_pit_err_rad=0.2, max_yaw_err_rad=0.4):
        if not (1 <= cycles <= 20 and 0 <= flags <= 3 and 1 <= capture_decim <= 255):
            raise ValueError("Invalid cycles, flags or decimation")
        super().__init__(TrajKind(kind), cycles, flags, capture_decim,
                         pit_center, pit_amp, yaw_amp, speed, accel, freq_hz,
                         settle_s, hold_s, max_duration_s, pit_margin_rad,
                         max_pit_err_rad, max_yaw_err_rad)


class Ack(IntEnum):
    OK = 0
    ERR_BAD_CRC = 1
    ERR_INVALID_PARAM = 2
    ERR_INVALID_STATE = 3
    ERR_UNKNOWN_OPCODE = 4
    ERR_BUSY = 5


class Slot(IntEnum):
    FACTORY = 0
    LAST_GOOD = 1
    CANDIDATE = 2


class CaptureState(IntEnum):
    IDLE = 0
    RECORDING = 1
    FROZEN = 2


PARAM_FIELDS = """
pit_ang_p pit_ang_out_limit pit_omg_p pit_omg_i pit_omg_d pit_omg_i_limit pit_omg_out_limit
yaw_ang_p yaw_ang_out_limit yaw_omg_p yaw_omg_i yaw_omg_d yaw_omg_i_limit yaw_omg_out_limit
pit_lc pit_theta yaw_k j_pit j_yaw
mbc_j_pit mbc_j_yaw0 mbc_j_yaw_c2 mbc_j_yaw_s2
mbc_pit_kp mbc_pit_kd mbc_pit_wo mbc_pit_wmax
mbc_yaw_kp mbc_yaw_kd mbc_yaw_wo mbc_yaw_wmax
mbc_pit_b mbc_pit_tc mbc_yaw_b mbc_yaw_tc mbc_fric_eps
mbc_pit_torque_max mbc_yaw_torque_max mbc_pit_yaw_acc mbc_base_tau
""".split()


class GimbalTuneParamV1(ct.LittleEndianStructure):
    ENABLE_MBC_PIT = 1
    ENABLE_MBC_YAW = 2
    MBC_COUPLING = 4
    _fields_ = [("flags", U32)] + [(name, ct.c_float) for name in PARAM_FIELDS]

    def copy(self, **updates):
        result = type(self).from_buffer_copy(self)
        for name, value in updates.items():
            if name != "flags" and name not in PARAM_FIELDS:
                raise ValueError(f"Unknown parameter {name}")
            setattr(result, name, value)
        return result


class GimbalTuneMailboxV1(ct.LittleEndianStructure):
    VERSION = VERSION
    _fields_ = [
        ("magic", U32), ("version", U16), ("struct_size", U16),
        ("capture_buf_addr", U32), ("capture_capacity_frames", U32), ("sample_size", U32),
        ("host_heartbeat_seq", U32), ("cmd_seq", U32), ("cmd_opcode", U16),
        ("cmd_flags", U16), ("cmd_arg0", U32), ("cmd_arg1", U32), ("cmd_crc32", U32),
        ("cmd_param", GimbalTuneParamV1),
        ("ack_seq", U32), ("ack_status", U16), ("active_slot", U16),
        ("mcu_tick_count", U32), ("mcu_time_us", U32), ("heartbeat_age_ms", U32),
        ("heartbeat_timeout_count", U32), ("heartbeat_alive", U8), ("gimbal_mode", U8),
        ("guard_fault", U8), ("capture_state", U8), ("capture_id", U32),
        ("capture_frames", U32), ("capture_decim", U32), ("capture_dropped", U32),
        ("capture_crc32", U32), ("ident_state", U8), ("ident_abort_reason", U8),
        ("rc_sw_l", U8), ("rc_sw_r", U8), ("ident_flags", U8), ("reserved_u8", U8 * 3),
        ("safe_pit_lo", ct.c_float), ("safe_pit_hi", ct.c_float),
        ("status_seq", U32), ("active_param", GimbalTuneParamV1),
    ]


M = GimbalTuneMailboxV1
PARAM_SIZE = ct.sizeof(GimbalTuneParamV1)
MAILBOX_SIZE = ct.sizeof(M)
assert (PARAM_SIZE, MAILBOX_SIZE) == (164, 440)
assert ct.sizeof(TrajConfig) == 52


def command_payload(opcode, arg0=0, arg1=0, param=None, flags=0, corrupt=False):
    prefix = struct.pack("<HHII", opcode, flags, arg0, arg1)
    if opcode == Opcode.TRAJ_START:
        if not isinstance(param, TrajConfig):
            raise TypeError("Expected TrajConfig")
    elif param is not None and not isinstance(param, GimbalTuneParamV1):
        raise TypeError("Expected GimbalTuneParamV1")
    body = bytes(PARAM_SIZE) if param is None else bytes(param).ljust(PARAM_SIZE, b"\0")
    crc = zlib.crc32(prefix + body) ^ int(corrupt)
    return prefix + struct.pack("<I", crc) + body


class Mailbox:
    def __init__(self, client, address, capture_address, timeout=2.0):
        if address % 4 or not 0x20000000 <= address <= 0x20020000 - MAILBOX_SIZE:
            raise ValueError("Mailbox outside DTCM")
        self.client = client
        self.address = address
        self.capture_address = capture_address
        self.timeout = timeout
        self._lock = threading.RLock()
        self.verify_header()

    def verify_header(self):
        header = self.client.read_bytes(self.address, M.host_heartbeat_seq.offset)
        fields = struct.unpack("<IHHIII", header)
        buf = self.capture_address
        if (fields != (MAGIC, VERSION, MAILBOX_SIZE, buf, 4096, 64) or buf % 32 or
                not 0x24000000 <= buf <= 0x24050000 - 4096 * 64):
            raise ValueError(f"Invalid GIMT header or mismatched ELF: {fields}")
        return fields

    def status(self):
        """Use tick_count and status_seq as bookends within one SWD burst."""
        deadline = time.monotonic() + self.timeout
        start, end = M.ack_seq.offset, M.active_param.offset
        while True:
            raw = self.client.read_bytes(self.address + start, end - start)
            s = M.from_buffer_copy(bytes(start) + raw + bytes(PARAM_SIZE))
            if s.status_seq == ((2 * s.mcu_tick_count) & MASK32):
                return s
            if time.monotonic() >= deadline:
                raise TimeoutError("No coherent MCU status")

    def _wait_ack(self, seq):
        deadline = time.monotonic() + self.timeout
        while True:
            status = self.status()
            if status.ack_seq == seq:
                return status
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Waiting for ack_seq={seq}, received {status.ack_seq}")
            time.sleep(0.001)

    def command(self, opcode, arg0=0, arg1=0, param=None, *, flags=0, corrupt=False,
                expected=Ack.OK):
        payload = command_payload(opcode, arg0, arg1, param, flags, corrupt)
        with self._lock:
            seq_addr = self.address + M.cmd_seq.offset
            previous = self.client.read_u32(seq_addr)
            self._wait_ack(previous)
            seq = (previous + 1) & MASK32
            self.client.write_bytes(self.address + M.cmd_opcode.offset, payload)
            self.client.write_u32(seq_addr, seq)
            s = self._wait_ack(seq)
            if s.ack_status != expected:
                raise RuntimeError(f"{Opcode(opcode).name} seq={seq}: "
                                   f"{Ack(s.ack_status).name}, expected {expected.name}")
            return s

    def start_trajectory(self, config):
        return self.command(Opcode.TRAJ_START, param=config)

    def abort_trajectory(self):
        return self.command(Opcode.TRAJ_ABORT)

    def clear_fault(self):
        return self.command(Opcode.IDENT_CLEAR_FAULT)

    def read_active(self):
        with self._lock:
            self.command(Opcode.READ_ACTIVE_PARAM)
            raw = self.client.read_bytes(self.address + M.active_param.offset, PARAM_SIZE)
            return GimbalTuneParamV1.from_buffer_copy(raw)


class Heartbeat:
    """One heartbeat writer. pause() waits for any in-flight write to finish."""

    def __init__(self, mailbox, period=0.050):
        self._client = mailbox.client
        self._address = mailbox.address + M.host_heartbeat_seq.offset
        if period <= 0:
            raise ValueError("Heartbeat period must be positive")
        self._period = period
        self._seq = self._client.read_u32(self._address)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._paused = True
        self._thread = threading.Thread(target=self._run, name="GIMT heartbeat", daemon=True)
        self.error = None

    def _beat(self):
        self._seq = (self._seq + 1) & MASK32
        self._client.write_u32(self._address, self._seq)

    def _run(self):
        deadline = time.monotonic() + self._period
        while not self._stop.wait(max(0.0, deadline - time.monotonic())):
            # Schedule start to start so Tcl write latency does not accumulate.
            deadline = time.monotonic() + self._period
            with self._lock:
                if not self._paused:
                    try:
                        self._beat()
                    except OSError as exc:
                        self.error = exc  # Transport reconnects on the next RPC.

    def pause(self):
        with self._lock:
            self._paused = True

    def resume(self):
        with self._lock:
            self._beat()
            self._paused = False

    def __enter__(self):
        self.resume()
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()
