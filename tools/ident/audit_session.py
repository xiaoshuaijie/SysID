"""Recheck one completed M1 session from disk, with no device or simulator."""
import argparse
import json
import math
from pathlib import Path
import sys

SYS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SYS))
from zero_protocol import PREPARE, RELEASE, RETRY, START, VERSION, verify


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def audit(folder):
    folder = Path(folder)
    report = json.loads((folder / "report.json").read_bytes())
    source = json.loads((folder / "source.json").read_bytes())
    uid = report["identity"]
    sim = source["simulation"]
    require(type(sim) is bool and len(uid) == 16 and uid == source["identity"] and source["axis"] == "pitch" and
            uid[:3] == [0x305a4953, VERSION, 352] and uid[3] and uid[4] and
            uid[10:14] == [262144, 128, 2000, 128] and 0 < uid[14] <= 0xffffffff and
            uid[8] == (3 if uid[15] else 1) and
            report["mode"] == ("simulation" if sim else "zero-only") and
            report["deployable"] is False, "inconsistent source or protocol")
    end = report["final"]
    require(end["state"] == "CLOSED" and end["phase"] == 9 and end["session"] and
            end["stopped"] == 3 and not end["owner"] and end["lease"] == 4 and
            end["grants"] == end["returns"] == 1 and not end["capture"] and
            end["retries"] in (0, 1) and (sim or not end["retries"]), "unconfirmed stop or return")
    stages = [(1, 1), (2, 1)] + ([(2, 2)] if end["retries"] else []) + [(3, 1)]
    records, events, acks = report["captures"], report["events"], report["acks"]
    require(len(records) == len(stages) == end["released"] and len(events) == len(stages)+2
            and events[-1] == end and len(acks) == 1+2*len(stages), "incomplete session")
    require(not list(folder.glob("*.partial")) and not (folder / "failure.json").exists() and
            len(list(folder.glob("capture-*.bin"))) == len(stages), "partial or extra records")
    ops = [PREPARE]
    for stage, attempt in stages:
        ops.extend((RETRY if attempt == 2 else START, RELEASE))
    for i, (ack, op) in enumerate(zip(acks, ops, strict=True)):
        require(ack["seq"] == acks[0]["seq"]+i and ack["op"] == op and not ack["result"]
                and math.isfinite(ack["ms"]) and ack["ms"] >= 0, "invalid command history")
    require(events[0]["ack"] == acks[0]["seq"] and end["ack"] == acks[-1]["seq"]
            and end["ack_op"] == RELEASE and end["ack_number"] == len(stages), "wrong final release")
    for event in events:
        require(event["boot"] == uid[4] and event["session"] == event["ack_session"] == end["session"]
                and not any(event[k] for k in ("fault","nonzero","pit_code","yaw_code","result")),
                "mixed session, protection or nonzero output")
    checked = []
    for i, ((stage, attempt), record) in enumerate(zip(stages, records, strict=True), 1):
        stem = folder / f"capture-{i}"
        s = json.loads(stem.with_suffix(".json").read_bytes())
        require(s == events[i] and s["segment"] == s["ack_segment"] == record["segment"] == stage
                and s["attempt"] == s["ack_attempt"] == record["attempt"] == attempt
                and s["number"] == record["number"] == i and s["serial"] == end["serial"]
                and s["ack"] == acks[2*i-1]["seq"] and s["ack_op"] == ops[2*i-1]
                and s["grants"] == 1 and s["released"] == i-1, f"wrong capture identity {i}")
        if stage == 3:
            require(s["phase"] in (7,8,9) and not s["owner"] and s["lease"] == 4
                    and s["returns"] == 1, "return unconfirmed at final capture")
        else:
            require(s["phase"] == 5 and s["owner"] and s["lease"] == 2
                    and not s["returns"], f"ownership lost in capture {i}")
        check = verify(s, stem.with_suffix(".bin").read_bytes())
        require(all(record.get(k) == v for k,v in check.items()), f"replay mismatch {i}")
        checked.append(dict(number=i, segment=stage, attempt=attempt, **check))
    return dict(mode=report["mode"], boot=uid[4], session=end["session"], records=checked,
                frames=sum(r["frames"] for r in checked), stopped=end["stopped"],
                grants=end["grants"], returns=end["returns"], nonzero=end["nonzero"],
                max_ack_ms=max(a["ms"] for a in acks), max_heartbeat_us=end["max_heartbeat"],
                resources=report.get("resources"), deployable=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(audit(args.folder), indent=2, allow_nan=False))
    except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
        parser.exit(1, f"M1 audit failed: {exc}\n")
