"""Compare the Debug ELF's SIZ0 types with the host decoder without a target."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

SYS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SYS))
from tools.ident.transport import layout
from zero_protocol import FRAME, IDENTITY, NAMES, STATUS


def check(elf):
    base, data, build, tasks = layout(elf)
    fields = {
        "SysId::Identity": (IDENTITY.size, "magic version size build boot uid[0] uid[1] uid[2] "
                            "capabilities address capacity frame_size period_us status_offset board reserved"),
        "SysId::Command": (48, "version length boot session axis segment attempt op number frames crc seq"),
        "SysId::Status": (STATUS.size, " ".join(NAMES)),
        "SysId::Frame": (FRAME.size, "index time motor_us yaw_us gyro_us euler_us remote_us flags "
                          "raw circle continuous yaw gx gy gz roll pitch yaw_imu pit_rate yaw_rate "
                          "pit_integral yaw_integral feedback_nm temp omega control excitation feedforward "
                          "limited pit_code yaw_code segment"),
        "TaskReport": (1568, "magic boot session count largest_start min_heap free_heap crc tasks"),
        "TaskWatermark": (24, "id free_bytes name"),
    }
    expected = {"sizeof(SysId::Mailbox)": 352}
    for name, offset in (("id", 0), ("cmd", 64), ("heartbeat_session", 112), ("beat", 116),
                         ("stop", 120), ("status", 128)):
        expected[f"(unsigned)&((SysId::Mailbox*)0)->{name}"] = offset
    for kind, (size, names) in fields.items():
        expected[f"sizeof({kind})"] = size
        for i, name in enumerate(names.split()):
            expected[f"(unsigned)&(({kind}*)0)->{name}"] = i*4
    with tempfile.TemporaryDirectory() as tmp:
        commands = Path(tmp) / "layout.gdb"
        commands.write_text("set language c++\n" + "".join(f"p/d {k}\n" for k in expected),
                            encoding="ascii")
        output = subprocess.check_output(["arm-none-eabi-gdb", "-nx", "-batch", str(elf),
                                          "-x", str(commands)], text=True)
    values = [int(x) for x in re.findall(r"\$\d+ = (\d+)", output)]
    for (name, value), actual in zip(expected.items(), values, strict=True):
        if value != actual:
            raise ValueError(f"{name} expected {value}, found {actual}")
    return dict(build=build, mailbox=hex(base), frames=hex(data), tasks=hex(tasks),
                layout_checks=len(expected), verified=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    print(json.dumps(check(parser.parse_args().elf), indent=2))
