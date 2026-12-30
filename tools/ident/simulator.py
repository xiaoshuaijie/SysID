"""Local pipe transport for the C++ zero-output session. No device access."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

from .. import host_cxx

SYS = Path(__file__).resolve().parents[2]


class Simulator:
    base, data, build, uid = 0, 0x10000, 123, (1,2,3)
    board = 0x53494D30  # SIM0

    def __init__(self):
        folder = SYS/"build/ident"
        folder.mkdir(parents=True,exist_ok=True)
        src = SYS/"tests/ident/ident_session.cpp"
        inputs = [src,SYS/"interfaces/AxisLeasePort.hpp",*sorted(SYS.glob("*.hpp"))]
        key = hashlib.sha256(b"".join(p.read_bytes() for p in inputs)).hexdigest()[:16]
        exe = folder/("sim-"+key+(".exe" if os.name=="nt" else ""))
        if not exe.exists():
            with tempfile.TemporaryDirectory(dir=folder) as tmp:
                candidate = Path(tmp)/exe.name
                subprocess.run([host_cxx(),"-std=c++17","-Wall","-Wextra","-Werror",
                                "-I",str(SYS),str(src),"-o",str(candidate)],check=True)
                result = subprocess.run([str(candidate)],stdout=subprocess.PIPE,text=True,check=True)
                sys.stderr.write(result.stdout)
                if not exe.exists():
                    candidate.replace(exe)
        self.proc = subprocess.Popen([str(exe),"pipe"],stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE,text=True)
        self.lock = threading.Lock()

    def rpc(self,op,addr,count,body=""):
        with self.lock:
            self.proc.stdin.write(f"{op} {addr} {count} {body}\n")
            self.proc.stdin.flush()
            line = self.proc.stdout.readline()
            if not line:
                raise ConnectionError("simulation ended")
            return bytes.fromhex(line)

    def check(self):
        if self.proc.poll() is not None:
            raise ConnectionError("simulation unavailable")

    def read_bytes(self,addr,count):
        return self.rpc("read",addr,count)

    dump_image = read_bytes

    def write_bytes(self,addr,data):
        self.rpc("write",addr,len(data),data.hex())

    def poll(self):
        self.rpc("tick",0,4)
        time.sleep(.002)

    def close(self):
        self.proc.stdin.close()
        self.proc.wait(timeout=3)
        self.proc.stdout.close()
