"""OpenOCD Tcl RPC for a running target. No halt, reset, or flash commands."""

import contextlib
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import threading
import time


def resolve_symbols(elf, nm="arm-none-eabi-nm"):
    output = subprocess.check_output([nm, "--defined-only", str(elf)], text=True)
    symbols = {}
    for line in output.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] in ("g_gimbal_tune_mailbox", "g_gimbal_capture_buf"):
            symbols[parts[2]] = int(parts[0], 16)
    if len(symbols) != 2:
        raise ValueError(f"Missing Stage 2 symbols in {elf}. Use the Ident ELF.")
    return symbols


class OpenOCDClient:
    """Serialize heartbeat and transaction RPCs. Never replay an ambiguous write."""

    def __init__(self, host="127.0.0.1", port=6666, timeout=3.0):
        self.address = (host, port)
        self.timeout = timeout
        self._lock = threading.RLock()
        self._sock = None
        self._buffer = bytearray()

    def close(self):
        with self._lock:
            if self._sock is not None:
                self._sock.close()
                self._sock = None
            self._buffer.clear()

    def reconnect(self):
        with self._lock:
            self.close()
            self._sock = socket.create_connection(self.address, self.timeout)
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def rpc(self, command, *, retry_read=False):
        if "\x1a" in command:
            raise ValueError("Tcl frame delimiter in command")
        with self._lock:
            for attempt in range(2):
                try:
                    if self._sock is None:
                        self.reconnect()
                    self._sock.sendall(command.encode() + b"\x1a")
                    while b"\x1a" not in self._buffer:
                        chunk = self._sock.recv(8192)
                        if not chunk:
                            raise ConnectionError("OpenOCD closed the Tcl connection")
                        self._buffer.extend(chunk)
                    reply, _, self._buffer = self._buffer.partition(b"\x1a")
                    return reply.decode().strip()
                except OSError:
                    self.close()
                    if attempt or not retry_read:
                        raise

    @staticmethod
    def _width(address, size):
        if min(address, size) < 0 or address + size > 1 << 32:
            raise ValueError("Invalid SWD memory range")
        return 4 if (address | size) % 4 == 0 else 1

    def read_bytes(self, address, size):
        width = self._width(address, size)
        result = bytearray()
        for offset in range(0, size, 256):
            n = min(256, size - offset) // width
            reply = self.rpc(f"read_memory {address + offset:#x} {width * 8} {n}",
                             retry_read=True)
            values = reply.split()
            if len(values) != n:
                raise IOError(f"Unexpected read_memory response {reply!r}")
            for word in values:
                result.extend(int(word, 0).to_bytes(width, "little"))
        return bytes(result)

    def write_bytes(self, address, data):
        width = self._width(address, len(data))
        for offset in range(0, len(data), 256):
            chunk = data[offset:offset + 256]
            values = " ".join(hex(int.from_bytes(chunk[i:i + width], "little"))
                              for i in range(0, len(chunk), width))
            reply = self.rpc(f"write_memory {address + offset:#x} {width * 8} {{{values}}}")
            if reply:
                raise IOError(f"Unexpected write_memory response {reply!r}")

    def read_u32(self, address):
        return struct.unpack("<I", self.read_bytes(address, 4))[0]

    def write_u32(self, address, value):
        self.write_bytes(address, struct.pack("<I", value))

    def dump_image(self, address, size, chunk_size=4096):
        """Local OpenOCD shares the PC filesystem. Yield between chunks for heartbeat."""
        self._width(address, size)
        if chunk_size <= 0:
            raise ValueError("Invalid dump chunk size")
        result = bytearray()
        with tempfile.TemporaryDirectory() as temp:
            for offset in range(0, size, chunk_size):
                path = Path(temp, f"{offset}.bin").resolve()
                if any(c in path.as_posix() for c in "{}\r\n"):
                    raise ValueError("Unsupported Tcl path")
                n = min(chunk_size, size - offset)
                reply = self.rpc(f"dump_image {{{path.as_posix()}}} {address + offset:#x} {n}")
                if not path.exists() or path.stat().st_size != n:
                    raise IOError(f"Failed dump_image at {address + offset:#x}: {reply}")
                result.extend(path.read_bytes())
        return bytes(result)


@contextlib.contextmanager
def open_session(args):
    """Attach to xrdap-rtt.ps1 by default. Optional interface cfg starts a local server."""
    client = OpenOCDClient(args.host, args.port)
    process = None
    try:
        if args.openocd_cfg or args.tcp:
            if args.host not in ("127.0.0.1", "localhost"):
                raise ValueError("Managed OpenOCD requires a local Tcl server")
            cfg = args.openocd_cfg or ".vscode/cmsis-dap-tcp.cfg"
            runtime = Path("build/xrdap")
            exe = runtime / "bin/openocd.exe"
            command = ([str(exe), "-s", str(runtime / "openocd/scripts")]
                       if exe.exists() else ["openocd"])
            command += ["-f", cfg, "-c", "transport select swd", "-f", "target/stm32h7x.cfg",
                        "-c", "adapter speed 4000", "-c", "gdb_port disabled",
                        "-c", "telnet_port disabled", "-c", f"tcl_port {args.port}", "-c", "init"]
            process = subprocess.Popen(command, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            deadline = time.monotonic() + 8
            while True:
                if process.poll() is not None:
                    raise RuntimeError("OpenOCD exited before Tcl became available")
                try:
                    client.reconnect()
                    break
                except OSError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(0.1)
        yield client
    finally:
        client.close()
        if process and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
