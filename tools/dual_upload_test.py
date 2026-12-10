#!/usr/bin/env python3
"""Parallel uploads to both arms' controllers at once, arms idle (the user, 9 Dec): does the network and each
controller take them? Each upload runs in a process of its own with its own connection; all of one test are released
together. Both controllers' other programs, IO default program and global points are read before and after.

    .venv/bin/python tools/dual_upload_test.py --file ~/Downloads/prg_100_txt_file.txt

Tests, in order: baseline (one upload to each arm alone, slot 100), A (slot 100 on both arms at once),
B (slots 99, 98, 97 on both arms at once: 6 uploads).
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import upload_bench as B  # noqa: E402
from parallel_upload_test import store  # noqa: E402

IPS = {"left": "192.168.1.10", "right": "192.168.1.103"}
ALLOWED = {97, 98, 99, 100}


def worker(side, slot, path, go, out, name=None):
    h = None
    try:
        B._setup(False)
        h = B._open(side, IPS[side], 8080)
        rmu = B._rmu()
        out.put(dict(kind="ready"))
        if not go.wait(120):
            out.put(dict(kind="error", side=side, slot=slot, why="never told to start"))
            return
        rec = store(h.robot, rmu, Path(path), slot, ALLOWED, name)
        out.put(dict(rec, side=side))
    except Exception as exc:                                                        # noqa: BLE001
        out.put(dict(kind="error", side=side, slot=slot, why=f"{type(exc).__name__}: {exc}"))
    finally:
        if h is not None:
            B._close(h)
        out.put(dict(kind="done"))


def batch(name, jobs, path):
    ctx = mp.get_context("spawn")
    go, q = ctx.Event(), ctx.Queue()
    ps = [ctx.Process(target=worker, args=(j[0], j[1], str(j[2]) if len(j) > 2 else str(path), go, q, j[3] if len(j) > 3 else None)) for j in jobs]
    for p in ps:
        p.start()
    ready, got = 0, []
    while ready < len(ps):
        m = q.get(timeout=60)
        if m["kind"] == "ready":
            ready += 1
        else:
            got.append(m)
    t0 = time.monotonic()
    go.set()
    done = 0
    while done < len(ps):
        m = q.get(timeout=180)
        if m["kind"] == "done":
            done += 1
        elif m["kind"] != "ready":
            got.append(m)
    for p in ps:
        p.join(10)
    wall = time.monotonic() - t0
    ok = [u for u in got if u.get("kind") == "upload"]
    span0 = min((u["t_send0"] for u in ok), default=None)
    span1 = max((u["t_send1"] for u in ok), default=None)
    total = sum(u["bytes"] for u in ok if u.get("ret") == 0)
    print(f"\n[{name}] {len(jobs)} upload(s) released together; wall {wall:.1f} s")
    for u in sorted(got, key=lambda u: (u.get("side", ""), u.get("slot", 0))):
        if u.get("kind") != "upload":
            print(f"  {u.get('side')} slot {u.get('slot')}: ERROR {u.get('why')}")
            continue
        print(f"  {u['side']:5s} slot {u['slot']} ({u.get('name')}, {u['bytes']} B): ret={u['ret']} err_line={u['err_line']} send {u['send_s']:6.2f} s "
              f"({u['kb_s']} KB/s)  read-back {'STORED, size matches' if u['verified'] else 'NOT VERIFIED'}"
              f"{' (' + u['why'] + ')' if u.get('why') else ''}")
    if span0 is not None:
        print(f"  all sends: {span1 - span0:.2f} s from first start to last end; "
              f"{total / 1024 / (span1 - span0):.1f} KB/s combined (sends with ret 0)")
    return dict(name=name, jobs=jobs, wall_s=round(wall, 3), results=got,
                span_s=round(span1 - span0, 3) if span0 is not None else None)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", required=True, type=Path)
    ap.add_argument("--tests", default="baseline,A,B")
    a = ap.parse_args()
    out_dir = ROOT / "Resources/Logs" / time.strftime("%Y-%m-%d") / f"dual_upload_{time.strftime('%H%M%S')}"
    out_dir.mkdir(parents=True, exist_ok=True)
    B._setup(False)
    rmu = B._rmu()
    hs = {s: B._open(s, ip, 8080) for s, ip in IPS.items()}
    before = {}
    for s, h in hs.items():
        ret, st = h.robot.rm_get_program_run_state()
        _, arm = h.robot.rm_get_current_arm_state()
        if ret != 0 or st.get("run_state") != 0:
            print(f"** {s}: a program is running or the state could not be read ({ret}, {st}): not starting")
            return 1
        before[s] = B.snapshot(rmu, h.robot)
        print(f"{s}: idle, errors {arm.get('err')}, {len(before[s]['programs'])} programs; slots 97-100 now: "
              + ", ".join(f"{k}={before[s]['programs'].get(k, ['empty'])[0]}" for k in sorted(ALLOWED)))
    for h in hs.values():
        B._close(h)

    rec = dict(file=str(a.file), before=before, tests=[])
    tests = a.tests.split(",")
    if "baseline" in tests:
        rec["tests"].append(batch("baseline left alone", [("left", 100)], a.file))
        rec["tests"].append(batch("baseline right alone", [("right", 100)], a.file))
    if "A" in tests:
        rec["tests"].append(batch("A: slot 100 on both arms at once", [("left", 100), ("right", 100)], a.file))
    if "B2" in tests:
        lines = [l for l in a.file.read_text().splitlines() if l.strip()]
        tmp = out_dir / "files"
        tmp.mkdir(exist_ok=True)
        jobs, n = [], 10900
        for side in ("left", "right"):
            for slot in (97, 98, 99):
                name = f"{side[0].upper()}{slot}_{n}"
                f = tmp / f"{name}.txt"
                f.write_text("\n".join(lines[:n]) + "\n")
                jobs.append((side, slot, f, name))
                n -= 100
        rec["tests"].append(batch("B2: slots 99, 98, 97 on both arms at once, a different file each", jobs, a.file))
    if "B" in tests:
        rec["tests"].append(batch("B: slots 99, 98, 97 on both arms at once (6 uploads)",
                                  [(s, n) for s in ("left", "right") for n in (99, 98, 97)], a.file))

    hs = {s: B._open(s, ip, 8080) for s, ip in IPS.items()}
    after = {s: B.snapshot(rmu, h.robot) for s, h in hs.items()}
    for h in hs.values():
        B._close(h)
    rec["after"] = after
    print("\nafter:")
    for s in IPS:
        changed = [k for k in set(before[s]["programs"]) | set(after[s]["programs"])
                   if k not in ALLOWED and before[s]["programs"].get(k) != after[s]["programs"].get(k)]
        print(f"  {s}: slots 97-100 = " + ", ".join(f"{k}: {after[s]['programs'].get(k)}" for k in sorted(ALLOWED)))
        print(f"  {s}: other programs changed: {changed or 'none'}; IO default "
              f"{'same' if before[s]['io_default'] == after[s]['io_default'] else 'CHANGED'}; global points "
              f"{'same' if before[s]['points'] == after[s]['points'] else 'CHANGED'}")
    (out_dir / "result.json").write_text(json.dumps(rec, indent=1, default=str))
    print(f"results: {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
