"""Helm M1 host bindings. The simulator never imports the OpenOCD client."""
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import time
import zlib


def layout(elf):
    elf = Path(elf)
    proof = json.loads(elf.with_suffix(".ident.json").read_bytes())
    if (proof.get("sha256") != hashlib.sha256(elf.read_bytes()).hexdigest() or
            type(proof.get("build")) is not int or not 0 < proof["build"] < 2**32):
        raise ValueError("ELF digest mismatch")
    lines = subprocess.check_output(["arm-none-eabi-nm","-S","--defined-only",str(elf)],
                                    text=True).splitlines()
    names = ("g_sysid_mailbox","g_sysid_frames","g_sysid_tasks")
    symbols = {w[3]:(int(w[0],16),int(w[1],16)) for line in lines
               if len(w:=line.split())==4 and w[3] in names}
    if len(symbols) != len(names):
        raise ValueError("missing SIZ0 ELF symbols")
    base,size = symbols["g_sysid_mailbox"]
    data,cap = symbols["g_sysid_frames"]
    tasks,length = symbols["g_sysid_tasks"]
    if (base%32 or data%32 or size!=352 or cap!=262144 or tasks%32 or length!=1568 or
            not 0x24000000<=tasks<=0x24050000-length or
            not (tasks+length <= data or data+cap <= tasks) or
            not 0x20000000<=base<=0x20020000-size or not 0x24000000<=data<=0x24050000-cap):
        raise ValueError("unsafe ELF symbol layout")
    return base,data,proof["build"],tasks


def task_report(raw, boot, session):
    magic, generation, owner, n, largest, low, free, crc = struct.unpack_from("<8I", raw)
    rows = raw[32:32+n*24]
    if ((magic,generation,owner) != (0x314d5748,boot,session) or n > 64 or
            len(rows) != n*24 or zlib.crc32(raw[:28]+rows) != crc):
        raise ValueError("stale or corrupt task report")
    tasks = [dict(id=i, min_stack_bytes=b, name=name.split(b"\0",1)[0].decode("utf8","replace"))
             for i,b,name in struct.iter_unpack("<II16s",rows)]
    return dict(complete=bool(n), largest_start=largest, min_heap=low, free_heap=free,
                tasks=tasks, crc32=crc)


class Probe:
    """Attach only to an existing local server. No reconnect, halt, init or reset."""
    board = 0x723

    def __init__(self,elf,uid,port):
        self.base,self.data,self.build,self.tasks = layout(elf)
        if not re.fullmatch("[0-9a-fA-F]{24}",uid):
            raise ValueError("expected STM32 UID in three eight-digit mdw words")
        self.uid = tuple(int(uid[i:i+8],16) for i in (0,8,16))
        from ..gimbal_tune.openocd_client import OpenOCDClient
        class StrictClient(OpenOCDClient):
            def rpc(self,command,**kwargs):
                if self._sock is None:
                    raise ConnectionError("OpenOCD disconnected, no automatic reconnect")
                return super().rpc(command,retry_read=False)
        self.client = StrictClient("127.0.0.1",port,.5)
        try:
            self.client.reconnect()
            self.check()
            if struct.unpack("<3I",self.client.read_bytes(0x1ff1e800,12))!=self.uid:
                raise ValueError("physical UID mismatch")
        except BaseException:
            self.close()
            raise

    def check(self):
        if self.client.rpc("target current") != "stm32h7x.cpu0" or self.client.rpc(
                "stm32h7x.cpu0 curstate")!="running":
            raise ConnectionError("wrong OpenOCD target or not running")

    def read_bytes(self,addr,count):
        return self.client.read_bytes(addr,count)

    def terminal_report(self,boot,session):
        # The first terminal status may precede the one-time task scan.
        for _ in range(4):
            self.check()
            try:
                return task_report(self.read_bytes(self.tasks,1568),boot,session)
            except ValueError:
                time.sleep(.01)
        raise ValueError("missing or inconsistent terminal task report")

    def write_bytes(self,addr,data):
        if (addr-self.base,len(data)) not in ((64,44), (108,4), (112,8), (120,4)):
            raise ValueError("expected a complete SIZ0 host field")
        self.client.write_bytes(addr,data)

    def dump_image(self,addr,count):
        if not 0 < count <= 4096 or not self.data <= addr <= self.data+262144-count:
            raise ValueError("outside SIZ0 capture")
        return self.client.dump_image(addr,count)

    def poll(self):
        time.sleep(.01)

    def close(self):
        self.client.close()
