"""Keep reproducible raw, corrupt and historical report fixtures in build/ident."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import zlib

import numpy as np

SYS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SYS))
from replay import replay, archive_summary
from tools import host_cxx
from tools.gimbal_tune import decode
from tools.gimbal_tune.capture import save_capture

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, default=SYS.parent/"build/ident/fixtures")
out = parser.parse_args().output.resolve()
out.mkdir(parents=True, exist_ok=True)
report = {"synthetic": True, "archive": archive_summary(SYS/"examples/results/2026-11-17")}
for test in ("motor_sysid", "restored_equivalence"):
    exe = out/(test+".exe")
    subprocess.run([host_cxx(),"-std=c++17","-O2","-I",str(SYS),str(SYS/f"tests/standalone/{test}_test.cpp"),
                    "-o",str(exe)], check=True)
    subprocess.run([str(exe),str(out)],check=True)
for kind in ("prbs", "restored"):
    args = (out/(kind+".bin"), "yaw", "current-nm")
    report[kind] = replay(*args)
    assert report[kind] == replay(*args)
f = np.zeros(128, dtype=decode.SAMPLE)
f["seq"] = np.arange(len(f))
f["control_us"] = f["seq"]*1000
f["sample_dt_us"] = 1000
f["pit"] = .1*np.sin(.02*f["seq"])
data = decode.decode(f.tobytes(), zlib.crc32(f.tobytes()))
data["axis"] = "pitch"
save_capture(data, out/"legacy")
for suffix in ("npz", "csv"):
    report[suffix] = replay(out/("legacy."+suffix), "pitch", "legacy-voltage", decode)
(out/"truncated.bin").write_bytes((out/"prbs.bin").read_bytes()[:-1])
np.savez(out/"bad.npz", **dict(data, crc32=data["crc32"] ^ 1))
f["seq"][2] += 1
np.savez(out/"gap.npz", frames=f, crc32=zlib.crc32(f.tobytes()), decim=1)
for file, axis, units in [("bad.npz","pitch","legacy-voltage"),
                          ("gap.npz","pitch","legacy-voltage"),
                          ("truncated.bin","yaw","current-nm"),
                          ("legacy.npz","yaw","legacy-voltage"),
                          ("legacy.csv","pitch","unknown")]:
    try:
        replay(out/file,axis,units,decode)
        raise AssertionError("invalid input accepted")
    except ValueError as error:
        report[file+" "+axis] = str(error)
(out/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False))
print("PASS historical summaries, GIMT, standalone fits and negative fixtures")
