"""M1 zero-output rehearsal, read-only inspection and replay."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import secrets
import sys
import threading
import time
import uuid

# Use the same local module imports for script and package invocations.
if __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from zero_protocol import CLEAR, MASK, PREPARE, RELEASE, RETRY, START, Link, verify


def open_probe(elf, uid, port):
    """Load the optional product adapter only for an explicit device command."""
    try:
        from tools.ident.transport import Probe
    except ModuleNotFoundError as error:
        if error.name != "tools.ident.transport":
            raise
        raise RuntimeError("This installation has no device adapter. Use --sim for offline tests.") from error
    return Probe(elf, uid, port)


def save(path, obj):
    with path.open("x",encoding="utf8") as stream:
        json.dump(obj,stream,indent=2,allow_nan=False)


def capture(link, s, folder, *, diagnostic=False):
    stem = folder/f'capture-{s["number"]}'
    save(stem.with_suffix(".json"),s)
    raw = bytearray()
    start = time.perf_counter()
    try:
        link.read_capture(s,raw)
    except BaseException:
        with stem.with_suffix(".partial").open("xb") as f:
            f.write(raw)
        raise
    elapsed = time.perf_counter()-start
    with stem.with_suffix(".bin").open("xb") as f:
        f.write(raw)
    result = verify(s,raw,diagnostic=diagnostic)
    result.update(number=s["number"], segment=s["segment"], attempt=s["attempt"],
                  read_ms=round(elapsed*1000,2))
    return result


@contextmanager
def heartbeat(link):
    done = threading.Event()
    def worker():
        while not done.wait(.04):
            try:
                link.pulse()
            except Exception:
                # Link.transaction has already latched the failure under lock.
                return
    link.pulse()
    thread = threading.Thread(target=worker,daemon=True)
    thread.start()
    try:
        yield
    finally:
        done.set()
        thread.join()


def clear_session(link, folder, boot, session, release_number=None):
    """Explicit operator action, separate from status, dump and preparation."""
    s = link.status()
    if (not session or (s["boot"], s["session"]) != (boot, session) or
            s["phase"] not in (9, 10) or s["stopped"] != 3 or s["owner"] or
            s["lease"] not in (4, 5) or s["nonzero"]):
        raise ValueError("expected exact terminal session and confirmed two-axis stop")
    if s["capture"] not in (0, 3) or release_number != (s["number"] if s["capture"] else None):
        raise ValueError("frozen capture requires matching --release-number for archive and release")
    save(folder/"terminal.json", dict(status=s, resources=link.diagnostics(s)))
    link.session = session
    archived = None
    if s["capture"]:
        archived = capture(link, s, folder, diagnostic=True)
        freed = link.send(RELEASE, s["segment"], s["attempt"], s["number"], recovery=True)
        if freed["capture"] or freed["released"] != s["number"]:
            link.unknown("release unconfirmed")
    end = link.send(CLEAR, recovery=True)
    if any(end[k] for k in ("phase", "capture", "fault", "owner", "lease", "grants")):
        link.unknown("clear unconfirmed")
    return dict(previous=s, archived=archived, final=end, acks=link.acks, deployable=False)


def rehearse(link, folder, sim=False, retry=False, frames=64):
    initial = link.status()
    if (any(initial[k] for k in ("phase","capture","owner","lease","fault","nonzero")) or
            initial["session"] != link.idle_session or initial["ack"] != link.seq or
            initial["session"] == MASK or link.seq >= MASK-9):
        raise RuntimeError("board not idle, inspect status without resuming")
    link.session = initial["session"]+1 if initial["session"] else secrets.randbelow(0x7fffffff)+1
    timeline = []
    def note(s, message):
        timeline.append(s)
        print(f'Pitch session={link.session} {s["state"]} owner={s["owner"]} '
              f'segment={s["segment"]} capture={s["capture"]} {message}',file=sys.stderr)
    results = []
    with heartbeat(link):
        try:
            s = link.send(PREPARE)
            note(s,"请保持右上，左上切左中确认。零输出，不承重。" if s["phase"]==1
                 else "已收到本轮拨杆确认。零输出，不承重。")
            s = link.wait(lambda s:s["phase"]==3,6)
            if not s["owner"] or s["grants"]!=1:
                link.unknown("missing grant")
            stages = [(1,1),(2,1)]+([(2,2)] if retry else [])+[(3,1)]
            for i,(stage,attempt) in enumerate(stages,1):
                before = time.perf_counter()
                link.send(RETRY if attempt==2 else START,stage,attempt,frames=frames)
                s = link.wait(lambda s:s["capture"]==3 and s["phase"] in
                              ((7,8,9) if stage==3 else (5,)),10)
                if (s["segment"],s["attempt"],s["number"],s["session"],s["planned"]) != (
                        stage,attempt,i,link.session,frames):
                    link.unknown("old or mismatched frozen record")
                if stage==3:
                    if s["owner"] or s["returns"]!=1 or s["lease"]!=4:
                        link.unknown("return unconfirmed")
                    note(s,"已归还，零输出等待人工停机，请左拨杆回上档。" if s["phase"]==7
                         else "已归还，正在核对双轴停机。")
                else:
                    if s["owner"]!=1:
                        link.unknown("lease lost between segments")
                    note(s,"采集冻结，仍在零输出保持阶段。")
                record = capture(link,s,folder)
                record["elapsed_ms"] = round(1000*(time.perf_counter()-before),2)
                # No physical model may be inferred from a zero-output record.
                results.append(record)
                freed = link.send(RELEASE,stage,attempt,i)
                if freed["released"] != i or freed["capture"]:
                    link.unknown("release unconfirmed")
            end = link.wait(lambda s:s["phase"]==9 and s["stopped"]==3,16)
            if (end["grants"],end["returns"],end["owner"],end["nonzero"],
                    end["capture"],end["released"],end["retries"]) != (1,1,0,0,0,len(stages),int(retry)):
                raise RuntimeError("inconsistent final state")
            note(end,"双轴零指令入队，已确认停机。")
        except BaseException as exc:
            try:
                final = link.stop()
            except Exception as stop_error:
                final = {"state":"UNKNOWN","detail":str(stop_error)}
            save(folder/"failure.json",dict(error=str(exc), kind=type(exc).__name__,
                 final=final, events=timeline, acks=link.acks, captures=results,
                 heartbeat_max_ms=round(link.max_gap_ms,2), deployable=False))
            print(f'Stop status {final["state"]}',file=sys.stderr)
            raise
    return dict(mode="simulation" if sim else "zero-only", identity=link.identity,
                resources=link.diagnostics(end),
                captures=results, final=end, events=timeline, acks=link.acks,
                heartbeat_max_ms=round(link.max_gap_ms,2),deployable=False)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="action",required=True)
    for cmd in ("status","identify","dump-sysid","clear-session","fit-gimbal"):
        a = sub.add_parser(cmd)
        a.add_argument("--json",action="store_true")
        a.add_argument("--output",type=Path,default=Path("build/sessions"))
        if cmd=="fit-gimbal":
            a.add_argument("file",type=Path)
            a.add_argument("--axis",choices=("pitch","yaw"),default="pitch")
            a.add_argument("--units",choices=("legacy-voltage","feedback-estimate","current-nm","zero"))
            continue
        a.add_argument("--elf",type=Path)
        a.add_argument("--uid",help="expected board UID, three mdw words concatenated")
        a.add_argument("--port",type=int,default=6666)
        if cmd=="identify":
            a.add_argument("--axis",choices=("pitch",),required=True)
            modes = a.add_mutually_exclusive_group(required=True)
            for opt in ("sim","dry-run","hardware"):
                modes.add_argument("--"+opt,action="store_true")
            a.add_argument("--sim-retry",action="store_true",help="synthetic T15 coverage shortage")
            a.add_argument("--frames",type=int,default=64)
        elif cmd in ("dump-sysid", "clear-session"):
            for key in ("boot","session"):
                a.add_argument("--"+key,type=int,required=True)
            if cmd=="dump-sysid":
                a.add_argument("--number",type=int,required=True)
            else:
                a.add_argument("--release-number",type=int,
                               help="archive and explicitly release this frozen record before clearing")
    args = p.parse_args(argv)
    sim = getattr(args,"sim",False)
    if getattr(args,"hardware",False):
        p.error("M1 supports zero output only. M2 motion is disabled.")
    if getattr(args,"sim_retry",False) and not sim:
        p.error("--sim-retry requires --sim")
    if sim and (args.elf or args.uid):
        p.error("simulation takes no device credentials")
    if args.action!="fit-gimbal" and not sim and not (args.elf and args.uid):
        p.error("matching --elf and --uid required before connecting")
    if not 2<=getattr(args,"frames",64)<=2048:
        p.error("expected 2..2048 frames")
    folder = args.output/uuid.uuid4().hex
    try:
        if args.action=="fit-gimbal":
            from replay import replay
            if args.units=="zero" and args.axis=="pitch":
                result = verify(json.loads(args.file.with_suffix(".json").read_bytes()),
                                args.file.read_bytes())
            else:
                legacy = None
                if args.file.suffix==".npz":
                    try:
                        from tools.gimbal_tune import decode as legacy
                    except ModuleNotFoundError as error:
                        if error.name != "tools.gimbal_tune":
                            raise
                        raise RuntimeError("NPZ replay requires the optional GIMT reader.") from error
                result = replay(args.file,args.axis,args.units,legacy)
        else:
            if sim:
                from tools.ident.simulator import Simulator
                transport = Simulator()
            else:
                transport = open_probe(args.elf, args.uid, args.port)
            try:
                link = Link(transport)
                if args.action=="status":
                    s = link.status()
                    result = dict(identity=link.identity,status=s)
                    try:
                        result["resources"] = link.diagnostics(s)
                    except Exception as error:
                        result["resources"] = dict(complete=False, error=str(error))
                else:
                    folder.mkdir(parents=True)
                    save(folder/"source.json",dict(simulation=sim,identity=link.identity,
                                                   elf=str(args.elf),axis="pitch"))
                    if args.action=="dump-sysid":
                        s = link.status()
                        if (s["boot"],s["session"],s["number"])!=(args.boot,args.session,args.number):
                            raise ValueError("requested record not present")
                        result = capture(link,s,folder,diagnostic=True)
                    elif args.action=="clear-session":
                        result = clear_session(link,folder,args.boot,args.session,args.release_number)
                    else:
                        result = rehearse(link,folder,sim,args.sim_retry,args.frames)
            finally:
                transport.close()
        if args.action!="status":
            folder.mkdir(parents=True,exist_ok=True)
            result["directory"] = str(folder.resolve())
            save(folder/"report.json",result)
        print(json.dumps(result,indent=None if args.json else 2,allow_nan=False))
    except (Exception,KeyboardInterrupt) as error:
        failure = folder/"failure.json"
        if folder.is_dir() and not failure.exists():
            save(failure,dict(error=str(error),kind=type(error).__name__,
                              final={"state":"UNKNOWN"},deployable=False))
        if args.json:
            result = (json.loads(failure.read_bytes()) if failure.exists()
                      else dict(error=str(error),kind=type(error).__name__,deployable=False))
            if folder.is_dir():
                result["directory"] = str(folder.resolve())
            print(json.dumps(result,allow_nan=False))
        p.exit(130 if isinstance(error,KeyboardInterrupt) else 1,
               f"{type(error).__name__}: {error}\n")


if __name__=="__main__":
    main()
