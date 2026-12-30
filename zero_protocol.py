"""SIZ0 v2. Little endian, exact bounds and read-only checks before writes."""
from contextlib import contextmanager
import math
import struct
import threading
import time
import zlib

IDENTITY = struct.Struct("<16I")
STATUS = struct.Struct("<56I")
FRAME = struct.Struct("<8I21f2iI")
assert FRAME.size == 128
NAMES = """generation boot session phase owner lease serial fault stopped segment attempt retries
ack result accepted capture number count bytes first last dropped crc max_heartbeat
rc_seq rc_age grants returns auto_pit auto_yaw sys_pit nonzero pit_code yaw_code heap_min
largest_before auto_stack sys_stack auto_period sys_period auto_cost sys_cost auto_missed
sys_missed ack_session ack_op ack_segment ack_attempt ack_number ack_crc planned released
pit_stamp yaw_stamp returned_pitch_bits mirror""".split()
PHASES = "IDLE WAIT_CONFIRM ACQUIRING HOLD_READY RUNNING HOLD_READ RETURNING WAIT_MANUAL_STOP STOPPING CLOSED FAULT_LATCHED".split()
FAULTS = "OK REMOTE_LOST INTERVENTION HEARTBEAT TIMEOUT FEEDBACK TX_FAILED CANCELLED CONFLICT FROZEN_GYRO DRIFT PERIOD OVERFLOW".split()
MASK = 0xffffffff
VERSION = 2
PREPARE, START, RELEASE, RETRY, CLEAR = range(1, 6)


def descriptor(s):
    return tuple(s[k] for k in "boot session segment attempt number count bytes first last dropped crc planned".split())


def verify(s, raw, *, diagnostic=False):
    partial = s["count"] < s["planned"]
    if (s["capture"] != 3 or not 2 <= s["planned"] <= 2048 or
            not 0 <= s["count"] <= s["planned"] or
            (partial and not (diagnostic and s["phase"] == 10 and s["fault"])) or
            not all(s[k] for k in ("boot", "session", "number")) or
            s["segment"] not in (1, 2, 3) or
            (s["attempt"] != 1 and (s["segment"], s["attempt"]) != (2, 2)) or
            s["bytes"] != 128*s["count"] or len(raw) != s["bytes"] or
            s["dropped"] or zlib.crc32(raw) != s["crc"]):
        raise ValueError("incomplete capture or CRC mismatch")
    last = None
    for index, row in enumerate(FRAME.iter_unpack(raw)):
        stamp = row[1]
        if row[0] != index or row[-1] != s["segment"] or row[7] != 3:
            raise ValueError("sequence, segment or queue mismatch")
        if (any(row[25:31]) or not all(map(math.isfinite,row[8:29])) or
                any(((stamp-x)&MASK) > lim for x,lim in zip(row[2:7],
                    (50000,50000,20000,50000,100000)))):
            raise ValueError("nonzero command or invalid feedback")
        if last is None:
            if stamp != s["first"]:
                raise ValueError("wrong first timestamp")
        elif not 0 < (stamp-last)&MASK <= 20000:
            raise ValueError("invalid interval")
        last = stamp
    if (last is None and (s["first"] or s["last"])) or (last is not None and last != s["last"]):
        raise ValueError("wrong last timestamp")
    return {"frames":s["count"], "crc32":s["crc"], "zero":bool(raw),
            "complete":not partial, "deployable":False,
            "duration_us":(s["last"]-s["first"])&MASK}


class Link:
    """A failed transaction revokes write access for the lifetime of this link."""

    def __init__(self, transport):
        self.t = transport
        self.base = transport.base
        self.lock = threading.RLock()
        self.failure = None
        self.identity = self._identity()
        self.boot = self.identity[4]
        initial = self.status()
        self.seq = initial["ack"]
        self.idle_session = initial["session"]
        self.session = self.beat = 0
        self.prepared = False
        self.max_gap_ms = self.last_beat = 0
        self.acks = []
        self.ack_timeout = 4

    @contextmanager
    def transaction(self):
        # Latch before unlocking. A queued heartbeat must not race error handling.
        with self.lock:
            if self.failure is not None:
                raise ConnectionError("state unknown, link writes disabled") from self.failure
            try:
                yield
            except BaseException as exc:
                if self.failure is None:
                    self.failure = exc
                raise

    def unknown(self, reason):
        with self.transaction():
            raise ConnectionError(reason + ", state unknown")

    def _identity(self):
        t = self.t
        t.check()
        identity = IDENTITY.unpack(t.read_bytes(self.base, 64))
        tasks = getattr(t, "tasks", 0)
        if (not t.board or identity[:4] != (0x305a4953, VERSION, 352, t.build) or not identity[4] or
                identity[5:8] != t.uid or
                identity[8:] != (3 if tasks else 1, t.data, 262144, 128, 2000, 128, t.board, tasks)):
            raise ValueError("wrong target, ELF, boot or protocol (GIMT v2 is offline only)")
        return identity

    def check(self):
        if self.identity != self._identity():
            raise ConnectionError("board restarted, state unknown")

    def status(self):
        with self.transaction():
            self.check()
            for _ in range(8):
                raw = self.t.read_bytes(self.base+128, STATUS.size)
                s = dict(zip(NAMES, STATUS.unpack(raw), strict=True))
                version = s["generation"]
                if (version and version % 2 == 0 and version == s["mirror"] and
                        self.t.read_bytes(self.base+128, 4) == raw[:4] and s["boot"] == self.boot):
                    self.check()
                    if (s["phase"] >= len(PHASES) or s["fault"] >= len(FAULTS) or
                            s["owner"] > 1 or s["lease"] > 6 or s["stopped"] > 3 or
                            s["capture"] > 3 or bool(s["fault"]) != (s["phase"] == 10)):
                        raise ValueError("unknown board state")
                    s.update(state=PHASES[s["phase"]], reason=FAULTS[s["fault"]])
                    return s
            raise ConnectionError("unstable status, state unknown")

    def _session_status(self, preparing=False):
        s = self.status()
        if s["session"] != self.session and not (
                preparing and not self.prepared and s["phase"] == 0 and
                s["session"] == self.idle_session):
            self.unknown("unexpected session")
        return s

    def diagnostics(self, s):
        if not self.identity[15] or s["phase"] not in (9, 10) or s["stopped"] != 3 or s["owner"]:
            return None
        with self.transaction():
            self.check()
            report = self.t.terminal_report(self.boot, s["session"])
            after = self.status()
            if (after["session"], after["phase"]) != (s["session"], s["phase"]):
                self.unknown("session changed during task scan")
            return report

    def wait(self, predicate, seconds=4, allow_fault=False, preparing=False):
        deadline = time.monotonic()+seconds
        while True:
            try:
                self.t.poll()
            except Exception as exc:
                self.unknown(f"poll failed: {exc}")
            with self.transaction():
                s = self._session_status(preparing)
                ready = predicate(s)
                if not ready and time.monotonic() > deadline:
                    raise TimeoutError(f'confirmation timeout in {s["state"]}, state unknown')
            if not allow_fault and (s["fault"] or s["nonzero"]):
                raise RuntimeError(f'board protection {s["reason"]}')
            if ready:
                return s

    def _check_commit(self, expected):
        if self.t.read_bytes(self.base+108, 4) != struct.pack("<I", expected):
            self.unknown("pending or conflicting command")

    def send(self, op, segment=0, attempt=0, number=0, frames=0, *, recovery=False):
        if not self.session or self.seq >= MASK:
            raise ValueError("missing session or sequence exhausted")
        if recovery and op not in (CLEAR, RELEASE):
            raise ValueError("invalid recovery operation")
        seq = struct.pack("<I", self.seq+1)
        body = struct.pack("<10I", VERSION, 48, self.boot, self.session, 0, segment,
                           attempt, op, number, frames)
        crc = zlib.crc32(body+seq)
        body += struct.pack("<I", crc)
        with self.transaction():
            before = self._session_status(op == PREPARE)
            if before["ack"] != self.seq:
                self.unknown("unexpected command sequence")
            self._check_commit(self.seq)
            if not recovery and (before["fault"] or before["nonzero"]):
                self.unknown(f'board protection {before["reason"]}')
            self.t.write_bytes(self.base+64, body)
            if self.t.read_bytes(self.base+64, 44) != body:
                raise IOError("staging mismatch, not committed")
            self.check()
            self._check_commit(self.seq)
            self.seq += 1
            start = time.perf_counter()
            self.t.write_bytes(self.base+108, seq)

        # Poll the same identity after a missed observation. Never recommit.
        def acknowledged(s):
            if s["ack"] == self.seq-1:
                return False
            if (s["ack"], s["ack_session"], s["ack_op"], s["ack_segment"],
                    s["ack_attempt"], s["ack_number"], s["ack_crc"]) != (
                    self.seq, self.session, op, segment, attempt, number, crc):
                self.unknown("wrong acknowledgement")
            return True

        s = self.wait(acknowledged, self.ack_timeout, recovery, op == PREPARE)
        self.acks.append(dict(seq=self.seq, op=op, result=s["result"],
                              ms=round(1000*(time.perf_counter()-start), 2)))
        if s["result"]:
            raise RuntimeError(f'command {op} refused ({s["result"]})')
        if s["session"] != self.session:
            self.unknown("acknowledged by another session")
        if op == PREPARE:
            self.prepared = True
        return s

    def pulse(self):
        with self.transaction():
            s = self._session_status(preparing=True)
            if s["phase"] in (9, 10):
                return
            if not self.session or (not s["phase"] and self.session <= s["session"]):
                self.unknown("heartbeat without a fresh session")
            if not self.beat:
                self._check_commit(self.seq)
            self.beat += 1
            self.t.write_bytes(self.base+112, struct.pack("<II", self.session, self.beat))
            now = time.perf_counter()
            if self.last_beat:
                self.max_gap_ms = max(self.max_gap_ms, 1000*(now-self.last_beat))
            self.last_beat = now

    def stop(self):
        with self.transaction():
            s = self._session_status(preparing=True)
            if s["phase"] == 0:
                self._check_commit(s["ack"])
                return s
            if s["phase"] not in (9, 10):
                self.t.write_bytes(self.base+120, struct.pack("<I", self.session))
        return self.wait(lambda s: s["phase"] in (9, 10) and s["stopped"] == 3
                         and not s["owner"] and s["lease"] in (4, 5), 2, True)

    def read_capture(self, before, raw=None):
        if (before["capture"] != 3 or not before["number"] or not before["session"] or
                before["boot"] != self.boot or not 0 <= before["bytes"] <= 262144 or
                before["bytes"] != FRAME.size*before["count"] or
                (self.session and before["session"] != self.session)):
            self.unknown("capture not frozen or invalid range")
        if raw is None:
            raw = bytearray()
        if raw:
            raise ValueError("expected an empty destination")
        for start in range(0, before["bytes"], 4096):
            n = min(4096, before["bytes"]-start)
            with self.transaction():
                self.check()
                chunk = self.t.dump_image(self.t.data+start, n)
                if len(chunk) != n:
                    raise IOError("short chunk")
                raw.extend(chunk)
            time.sleep(0)
        with self.transaction():
            after = self.status()
            if after["capture"] != 3 or descriptor(after) != descriptor(before):
                self.unknown("frozen record changed")
        return bytes(raw)
