#!/usr/bin/env python3
"""Parallel-operation test on one controller (the user, 9 Dec): store FILE in RUN_SLOT, run it, and DELAY_S after the
controller reports it running, upload the same FILE to UPLOAD_SLOTS at once, each from a process and connection of its
own. Reports whether each upload was stored, whether the run completed, its play time, and how the controller answered
another client meanwhile.

    .venv/bin/python tools/parallel_upload_test.py --ip 192.168.1.103 --file ~/Downloads/prg_100_txt_file.txt \
        --run-slot 100 --upload-slots 99,98,97 --delay-s 2

Only RUN_SLOT and UPLOAD_SLOTS are written (store only, as Lite sends). Every other program, the IO default program
and the global points are read before and after and compared. The run is rm_upload.run's own: it refuses an arm error
or a running program, slow-stops on Ctrl+C or the timeout, and puts the global speed back.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import upload_bench as B  # noqa: E402


def store(robot, rmu, path: Path, slot: int, allowed: set, name: str | None = None) -> dict:
    """rm_upload's calls, timed: program list, rm_send_project (store only), program list, size compared."""
    assert slot in allowed, slot
    lines = rmu.read_track(path)
    rec = dict(kind="upload", slot=slot, name=name, t_wall=time.time())
    with tempfile.TemporaryDirectory() as tmp:
        proj = Path(tmp) / f"{name or slot}.proj"
        sent = rmu.write_project(lines, proj)
        rec.update(lines=len(lines), bytes=sent)
        t0 = time.monotonic()
        before = None
        try:
            before = rmu.slots(robot).get(slot)
        except SystemExit as exc:
            rec["list_before_err"] = str(exc)
        t1 = time.monotonic()
        ret, err_line = robot.rm_send_project(rmu.rm_send_project_t(str(proj), 0, 1, slot, 0, 0, 0))
        t2 = time.monotonic()
    got, why = None, None
    for attempt in range(3):                       # the read-back, again a second later if it fails
        try:
            got = rmu.slots(robot).get(slot)
            why = None
            break
        except SystemExit as exc:
            why = f"program list after the send: {exc}"
            time.sleep(1.0)
    t3 = time.monotonic()
    verified = got is not None and got[1] == sent
    rec.update(held_before=before, ret=ret, err_line=err_line, stored=got, verified=verified,
               ok=ret == 0 and err_line == -1 and verified, why=why, readback_tries=attempt + 1,
               t_send0=t1, t_send1=t2, send_s=round(t2 - t1, 3), verify_s=round(t3 - t2, 3),
               kb_s=round(sent / 1024 / (t2 - t1), 1) if t2 > t1 else None)
    return rec


def worker(name, ip, port, path, slot, allowed, go, out):
    h = None
    try:
        B._setup(False)
        h = B._open("right", ip, port)
        rmu = B._rmu()
        out.put(dict(kind="ready", worker=name))
        if not go.wait(300):
            out.put(dict(kind="worker", worker=name, why="never told to start"))
            return
        out.put(dict(store(h.robot, rmu, Path(path), slot, set(allowed)), worker=name))
    except Exception as exc:                                                        # noqa: BLE001
        out.put(dict(kind="worker", worker=name, why=f"{type(exc).__name__}: {exc}"))
    finally:
        if h is not None:
            B._close(h)
        out.put(dict(kind="done", worker=name))


class Log:
    """Its own connection: run state and arm state (joints, errors) every 0.1 s, each reading timed."""

    def __init__(self, ip, port):
        self.h = B._open("right", ip, port)
        self.rows, self.started_at = [], None
        self.started = threading.Event()
        self._stop = threading.Event()
        self.th = threading.Thread(target=self.loop, daemon=True)
        self.th.start()

    def loop(self):
        r = self.h.robot
        while not self._stop.is_set():
            t = time.monotonic()
            try:
                ret, st = r.rm_get_program_run_state()
            except Exception:                                                       # noqa: BLE001
                ret, st = None, {}
            d1 = time.monotonic() - t
            try:
                ra, a = r.rm_get_current_arm_state()
            except Exception:                                                       # noqa: BLE001
                ra, a = None, {}
            d2 = time.monotonic() - t - d1
            rs = (st or {}).get("run_state") if ret == 0 else None
            if rs in (1, 2) and not self.started.is_set():
                self.started_at = t
                self.started.set()
            self.rows.append(dict(t=t, run_ret=ret, run_state=rs, run_id=(st or {}).get("id") if ret == 0 else None,
                                  run_read_s=round(d1, 3), arm_ret=ra, arm_read_s=round(d2, 3),
                                  joint=[round(x, 3) for x in (a or {}).get("joint", [])] if ra == 0 else None,
                                  err=(a or {}).get("err") if ra == 0 else None))
            self._stop.wait(0.1)

    def close(self):
        self._stop.set()
        self.th.join(5)
        B._close(self.h)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", required=True)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--file", required=True, type=Path)
    ap.add_argument("--run-slot", type=int, required=True)
    ap.add_argument("--upload-slots", required=True)
    ap.add_argument("--delay-s", type=float, default=2.0)
    ap.add_argument("--run-speed", type=int, default=20)
    ap.add_argument("--timeout", type=float, default=150.0)
    a = ap.parse_args()
    ups = [int(s) for s in a.upload_slots.split(",")]
    allowed = {a.run_slot, *ups}
    out_dir = ROOT / "Resources/Logs" / time.strftime("%Y-%m-%d") / f"parallel_upload_{time.strftime('%H%M%S')}_right"
    out_dir.mkdir(parents=True, exist_ok=True)
    rec = dict(args={k: str(v) for k, v in vars(a).items()}, start=time.strftime("%Y-%m-%d %H:%M:%S"))

    B._setup(False)
    rmu = B._rmu()
    main_h = B._open("right", a.ip, a.port)
    arm = main_h.robot
    rec["before"] = B.snapshot(rmu, arm)
    print(f"before: {len(rec['before']['programs'])} programs; slots written: {sorted(allowed)}")
    for s in sorted(allowed):
        print(f"  slot {s} now: {rec['before']['programs'].get(s)}")

    r = store(arm, rmu, a.file, a.run_slot, allowed)
    rec["run_upload"] = r
    print(f"stored slot {a.run_slot}: ok={r['ok']} {r['bytes']} B in {r['send_s']} s ({r['kb_s']} KB/s) {r['why'] or ''}")
    if not r["ok"]:
        (out_dir / "result.json").write_text(json.dumps(rec, indent=1, default=str))
        return 1

    ctx = mp.get_context("spawn")
    go, q = ctx.Event(), ctx.Queue()
    procs = [ctx.Process(target=worker, args=(f"up{s}", a.ip, a.port, str(a.file), s, sorted(allowed), go, q))
             for s in ups]
    for p in procs:
        p.start()
    ready = 0
    while ready < len(procs):
        m = q.get(timeout=60)
        if m["kind"] == "ready":
            ready += 1
        else:
            print("worker failed before the run:", m)
            go.set()
            return 1
    print(f"{ready} upload processes connected and waiting")

    log = Log(a.ip, a.port)
    first = [int(x) for x in json.loads(a.file.read_text().splitlines()[0])["point"]]   # already 0.001 deg

    def trigger():
        if log.started.wait(30):
            time.sleep(max(0.0, a.delay_s - (time.monotonic() - log.started_at)))
            rec["go_after_start_s"] = round(time.monotonic() - log.started_at, 3)
            rec["t_go"] = time.monotonic()
            print(f"  >> uploads to {ups} started {rec['go_after_start_s']} s into the run")
            go.set()
    trig = threading.Thread(target=trigger, daemon=True)
    trig.start()

    ns = SimpleNamespace(yes=True, side="right", run_speed=a.run_speed, restore_speed=50, timeout=a.timeout)
    t_run0 = time.monotonic()
    rc = rmu.run(arm, ns, a.ip, a.run_slot, first)
    t_run1 = time.monotonic()
    go.set()

    results, done, end = [], set(), time.monotonic() + 120
    while len(done) < len(procs) and time.monotonic() < end:
        try:
            m = q.get(timeout=1)
        except Exception:                                                           # noqa: BLE001
            continue
        if m["kind"] == "done":
            done.add(m["worker"])
        elif m["kind"] != "ready":
            results.append(m)
    for p in procs:
        p.join(10)
    time.sleep(1.0)
    log.close()

    rows = log.rows
    run_rows = [x for x in rows if x["run_state"] in (1, 2)]
    play = (run_rows[-1]["t"] - run_rows[0]["t"]) if run_rows else None
    paused = any(x["run_state"] == 2 for x in rows)
    errs = sorted({str(e) for x in rows if x["err"] for e in (x["err"].get("err") or []) if str(e) != "0"})
    t0, t1 = rec.get("t_go"), max((u.get("t_send1", 0) for u in results), default=None)
    during = [x for x in rows if t0 and t1 and t0 <= x["t"] <= t1]
    fails = [x for x in during if x["run_ret"] != 0 or x["arm_ret"] != 0]
    gaps = [b["t"] - a_["t"] for a_, b in zip(during, during[1:])]
    after = B.snapshot(rmu, arm)
    B._close(main_h)
    rec.update(run_rc=rc, run_wall_s=round(t_run1 - t_run0, 3), play_s=round(play, 3) if play else None,
               paused=paused, arm_errors=errs, uploads=results, after=after,
               log_during=dict(readings=len(during), failed=len(fails),
                               longest_run_read_s=max((x["run_read_s"] for x in during), default=None),
                               longest_arm_read_s=max((x["arm_read_s"] for x in during), default=None),
                               longest_gap_s=round(max(gaps), 3) if gaps else None))
    changed = []
    for s in sorted(set(rec["before"]["programs"]) | set(after["programs"])):
        b, c = rec["before"]["programs"].get(s), after["programs"].get(s)
        if s not in allowed and (b is None or c is None or b[:2] != c[:2]):
            changed.append((s, b, c))
    rec["other_changes"] = changed + ([("io_default", rec["before"]["io_default"], after["io_default"])]
                                      if rec["before"]["io_default"] != after["io_default"] else []) + (
        [("points",)] if rec["before"]["points"] != after["points"] else [])
    (out_dir / "result.json").write_text(json.dumps(rec, indent=1, default=str))
    (out_dir / "log.jsonl").write_text("".join(json.dumps(x) + "\n" for x in rows))

    print(f"\nrun slot {a.run_slot}: rc={rc} play {rec['play_s']} s, paused={paused}, arm errors={errs or 'none'}")
    for u in sorted(results, key=lambda u: u.get("slot", 0)):
        if u.get("kind") != "upload":
            print("  worker:", u)
            continue
        inside = run_rows and run_rows[0]["t"] <= u["t_send0"] and u["t_send1"] <= run_rows[-1]["t"]
        print(f"  slot {u['slot']}: ret={u['ret']} err_line={u['err_line']} send {u['send_s']} s ({u['kb_s']} KB/s) "
              f"{'within the run' if inside else 'NOT wholly within the run'}; read-back {u['stored']} "
              f"after {u['readback_tries']} tr(y/ies) -> {'STORED, size matches' if u['verified'] else 'NOT VERIFIED'} "
              f"{u['why'] or ''}")
    print(f"  final list: " + ", ".join(f"{s}: {after['programs'].get(s)}" for s in sorted(allowed)))
    print(f"  other client during the uploads: {rec['log_during']}")
    print(f"  other programs / IO default / global points changed: {rec['other_changes'] or 'none'}")
    print(f"results: {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
