"""Optimization (UI 2.32, 10 Dec; the user: "upload txt file to controller from PC or run the stored program in the
controller for left and right, run the file and collect the imu and force data, compare the 3 data: txt plot, imu data
plot, force data", the screen one half for LEFT and the other for RIGHT).

A run here plays one stored program on each arm together (each from its slot, with its own pole and hand staged first,
as Advanced's Run Stored), with each arm's feed recorded every 20 ms as S2 records it (robot_real.keep_s2_feed) and the
IMU recorded beside them (imu_record), all on the laptop's monotonic clock (docs/imu_force_logging/README.md). A run's
files are kept in one folder, ``<logs>/<day>/optimize/<HHMMSS>/``:

    meta.json                 what was run: each arm's program, pole and hand, file, job and result
    LEFT.frames.jsonl         each arm's feed (joints, the wrist sensor)
    RIGHT.frames.jsonl
    LEFT_<name>.txt           the program's file, when the page has it (uploaded from the PC here, or given to compare)
    imu/<HHMMSS>_optimize/    the IMU (imu_record), when it is plugged in and the arms are real controllers
    data.json                 what the page draws (``session_data``), made once from the files above

What the page draws, per arm, on one clock (seconds from the run's start): the file's joints, placed from the moment
the arm reached its first line (its lines matched to the feed's joints: tools/imu_runs.py match_lines); the contact
force on the hand (tools/wrist_force.py analyse: the sensor's offsets and the hand's weight fitted per run, never the
raw reading); and the IMU's rotation rates and acceleration of the base (tools/imu_runs.py load_imu and signals).
"""
from __future__ import annotations

import importlib.util
import json
import sys
import threading
from pathlib import Path

import numpy as np

from .. import vendor_paths
from .jobs import UserError

ARMS = ("left", "right")
FILE_DT = 0.005               #: a program's lines are 5 ms apart (Lite's one clock)
POINTS = 2500                 #: at most this many points per line on a plot
IMU_MOUNT = (180.0, 0.0, 0.0) #: the N100 flat, its marked X to the robot's front (docs/imu_force_logging, section 2)
IMU_LOWPASS_HZ = 30.0
FIT_FRAMES = 2500             #: the force fit takes every k-th frame, at most this many (on the lab's 30 Nov runs: the
                              #: contact force within 0.18 N of the fit on every frame, 23-32 s down to 7 s an arm)
START_DEG = 2.0               #: the arm "at" the file's first line: every joint together within this (staged there)
FOLLOW_DEG = 3.0              #: a frame "follows" the file within this of its matched line
DATA_VERSION = 2              #: data.json made by an older Lite is made again
_DATA_LOCK = threading.Lock()


def _tool(name: str):
    """``tools/<name>.py``, loaded once (as imu_record loads imu_n100)."""
    mod = sys.modules.get(name)
    if mod is None:
        spec = importlib.util.spec_from_file_location(name, vendor_paths.LITE_ROOT / "tools" / f"{name}.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod                       # their dataclasses look their module up there
        spec.loader.exec_module(mod)
    return mod


# ─────────────────────────────────────────────────────────────── what the page draws

def _buckets(n: int, points: int = POINTS) -> list[slice]:
    if n <= points:
        return [slice(i, i + 1) for i in range(n)]
    edges = np.linspace(0, n, points + 1).astype(int)
    return [slice(a, b) for a, b in zip(edges[:-1], edges[1:]) if b > a]


def thin(t: np.ndarray, cols: dict[str, np.ndarray], points: int = POINTS) -> dict:
    """``t`` and each column cut to about ``points`` points, keeping each stretch's largest value by size (a peak a
    plain stride would skip stays on the plot): ``{t: [...], <name>: [...]}``, rounded for JSON."""
    t = np.asarray(t, dtype=float)
    keys = list(cols)
    data = {k: np.asarray(v, dtype=float) for k, v in cols.items()}
    out = {"t": []}
    out.update({k: [] for k in keys})
    for sl in _buckets(len(t), points):
        if sl.stop - sl.start == 1:
            i = sl.start
        else:                                         # the frame where the columns, together, are largest
            size = sum(np.abs(np.nan_to_num(data[k][sl])) for k in keys) if keys else np.zeros(sl.stop - sl.start)
            i = sl.start + int(np.argmax(size))
        out["t"].append(round(float(t[i]), 4))
        for k in keys:
            v = data[k][i]
            out[k].append(None if not np.isfinite(v) else round(float(v), 4))
    return out


def _feed_file(folder: Path, side: str) -> Path | None:
    p = folder / f"{side.upper()}.frames.jsonl"
    return p if p.is_file() and p.stat().st_size > 0 else None


def _program_file(folder: Path, meta: dict, side: str) -> Path | None:
    name = ((meta.get("sides") or {}).get(side) or {}).get("file")
    p = folder / name if name else None
    return p if p is not None and p.is_file() else None


def _imu_folder(folder: Path, meta: dict) -> Path | None:
    name = meta.get("imu")
    p = folder / name if name else None
    return p if p is not None and (p / "raw.bin").is_file() else None


def contact_force(feed: dict, pole_mm: float) -> dict:
    """tools/wrist_force.py ``analyse`` as the page needs it: the same steps (despike, Lite's FK, gravity's direction,
    the frames where the hand hardly accelerates, the robust fit, the contact force on every frame), the fit made on
    every k-th frame (FIT_FRAMES) and without its still-frames check. ``{force (N, 3) N, inertia (N, 3) N, fit, still}``."""
    wf = _tool("wrist_force")
    raw, _spikes = wf.despike(feed["raw"])
    fr = wf.frames(feed["side"], feed["q"], pole_mm)
    u = wf.gravity_dirs(fr["R7"])
    acc = wf.inertia(feed["t"], fr["p7"], 1.0)
    slow = np.linalg.norm(acc, axis=1) < wf.ACC_FREE_M_S2
    k = max(1, int(np.ceil(len(raw) / FIT_FRAMES)))
    idx = np.arange(0, len(raw), k)
    f = wf.fit(raw[idx], u[idx], slow[idx])
    c = wf.contact(raw, u, fr["R7"], f)
    return dict(force=c["force"], inertia=f["mass_kg"] * acc, fit=f, still=wf.still_mask(feed["t"], feed["q"]))


def _arm_data(folder: Path, meta: dict, side: str, t_zero: float, notes: list[str]) -> dict:
    """One arm: its feed's joints, the contact force on its hand, its program file placed on the run's clock."""
    S = side.upper()
    wf, ir = _tool("wrist_force"), _tool("imu_runs")
    out: dict = {"feed": None, "force": None, "file": None, "match": None, "notes": []}
    say = out["notes"].append
    feed_path = _feed_file(folder, side)
    st = ((meta.get("sides") or {}).get(side) or {})
    if feed_path is None:
        say(f"{S}: no feed was recorded (the stand-in, or the feed could not be turned on), so there is no force "
            "and the file cannot be placed on the run's clock.")
        feed = None
    else:
        try:
            feed = wf.read_feed(feed_path)
            feed["side"] = side
        except (OSError, ValueError) as exc:
            feed = None
            say(f"{S}: its feed could not be read ({exc}).")
    if feed is not None:
        t = feed["t"] - t_zero
        out["feed"] = dict(thin(t, {f"j{i + 1}": feed["q"][:, i] for i in range(feed["q"].shape[1])}),
                           frames=int(len(t)), seconds=round(float(t[-1] - t[0]), 2))
        pole = (st.get("stage") or {}).get("pole_mm")
        try:
            res = contact_force(feed, float(pole) if pole is not None else 150.0)
            f = res["force"]
            size = np.linalg.norm(f, axis=1)
            out["force"] = dict(thin(t, {"size": size, "x": f[:, 0], "y": f[:, 1], "z": f[:, 2],
                                         "inertia": np.linalg.norm(res["inertia"], axis=1)}),
                                peak_n=round(float(np.nanmax(size)), 1), p95_n=round(float(np.nanpercentile(size, 95)), 1),
                                hand_weight_n=round(float(res["fit"]["weight_n"]), 2),
                                noise_n=round(float(np.nanmedian(size[res["still"]])), 2) if res["still"].any() else None,
                                pole_mm=pole if pole is not None else 150.0)
            if pole is None:
                say(f"{S}: the pole height is not known for this run; the force was worked out with the pole at 150 mm.")
        except Exception as exc:                                         # noqa: BLE001 - one plot, not the page
            say(f"{S}: the contact force could not be worked out ({exc}).")
    prog = _program_file(folder, meta, side)
    if prog is None:
        say(f"{S}: no program file to compare: give its .txt (Compare with a file) to see it here.")
        return out
    try:
        qfile = ir.read_program(prog)
    except Exception as exc:                                             # noqa: BLE001
        say(f"{S}: {prog.name} could not be read ({exc}).")
        return out
    if feed is not None and qfile.shape[1] == feed["q"].shape[1]:
        at0 = np.nonzero(np.linalg.norm(feed["q"] - qfile[0], axis=1) < START_DEG)[0]
        k = int(at0[0]) if len(at0) else 0                               # from the arm at the file's first line (staged)
        lines, dist = ir.match_lines(feed["q"][k:], qfile)
        end = int(np.argmax(lines == lines[-1]))                         # the frame that reached its last line
        on = np.nonzero((lines >= 1) & (dist < FOLLOW_DEG))[0]           # the frames that follow the file closely,
        on = on[on <= end]                                               # until it reached its end (held there after)
        if len(on) >= 10:
            tf_on = feed["t"][k:][on]
            t0 = float(np.median(tf_on - FILE_DT * lines[on])) - t_zero  # where line 0 falls on the run's clock
            reached = bool((np.linalg.norm(feed["q"][k:] - qfile[-1], axis=1) < FOLLOW_DEG).any())
            last = len(qfile) - 1 if reached else int(lines[on[-1]])    # a hold at its end matches any of its lines
            followed = dist[on[0]:on[-1] + 1]
            out["match"] = dict(start_s=round(t0, 3), last_line=last, lines=int(len(qfile)),
                                median_deg=round(float(np.median(followed)), 2),
                                p95_deg=round(float(np.percentile(followed, 95)), 2),
                                played_s=round(float(tf_on[-1] - tf_on[0]), 2),
                                file_s=round(FILE_DT * (len(qfile) - 1), 2))
            if last < len(qfile) - 1 - 40:
                say(f"{S}: the arm reached line {last + 1} of {len(qfile)} only (stopped early?).")
            if out["match"]["median_deg"] > 2.0:
                say(f"{S}: the feed follows {prog.name} loosely ({out['match']['median_deg']} deg off, median): is it "
                    "the program that ran?")
        else:
            t0 = None
            say(f"{S}: the arm never followed {prog.name}: is it the program that ran?")
    else:
        t0 = None
        if feed is not None:
            say(f"{S}: {prog.name} has {qfile.shape[1]} joints, the feed {feed['q'].shape[1]}: drawn on its own time.")
    start = t0 if t0 is not None else 0.0
    tf = start + FILE_DT * np.arange(len(qfile))
    out["file"] = dict(thin(tf, {f"j{i + 1}": qfile[:, i] for i in range(qfile.shape[1])}), name=prog.name,
                       lines=int(len(qfile)), placed=t0 is not None)
    return out


def _imu_data(folder: Path, meta: dict, t_zero: float, notes: list[str]) -> dict | None:
    cap_dir = _imu_folder(folder, meta)
    if cap_dir is None:
        notes.append(meta.get("imu_note") or "The IMU was not recorded with this run.")
        return None
    ir = _tool("imu_runs")
    try:
        cap = ir.load_imu(cap_dir)
        sig = ir.signals(cap, IMU_MOUNT, still_s=5.0, lowpass=IMU_LOWPASS_HZ)
    except (SystemExit, Exception) as exc:                               # noqa: BLE001 - its tools exit with a reason
        notes.append(f"The IMU recording could not be read ({exc}).")
        return None
    t = sig["t"] - t_zero
    r = sig["rates"]
    return dict(thin(t, {"roll": r[:, 0], "pitch": r[:, 1], "yaw": r[:, 2], "rock": sig["rock"], "acc": sig["acc_h"]}),
                rate_hz=round(float(cap["rate_hz"]), 1), lost=int(cap["lost"]), bias_from=sig["bias_from"],
                peak_rock=round(float(np.max(sig["rock"])), 3))


def _t_zero(folder: Path, meta: dict) -> float:
    """The run's clock starts at its first recorded moment (a feed's first frame or the IMU's), else at 0."""
    firsts = []
    for side in ARMS:
        p = _feed_file(folder, side)
        if p is not None:
            with open(p, encoding="utf-8") as fh:
                for line in fh:
                    try:
                        firsts.append(float(json.loads(line)["t_mono"]))
                        break
                    except (ValueError, KeyError):
                        continue
    started = meta.get("started_mono")
    if started is not None:
        firsts.append(float(started))
    return min(firsts) if firsts else 0.0


def session_data(folder: Path, *, fresh: bool = False) -> dict:
    """What the page draws for a run, made once and kept in its folder (data.json) once the run has ended."""
    folder = Path(folder)
    meta = read_meta(folder)
    cache = folder / "data.json"
    if not fresh and meta.get("state") != "running" and cache.is_file():
        try:
            d = json.loads(cache.read_text(encoding="utf-8"))
            if d.get("version") == DATA_VERSION:
                return d
        except ValueError:
            pass
    with _DATA_LOCK:
        notes: list[str] = []
        t_zero = _t_zero(folder, meta)
        sides = [s for s in ARMS if s in (meta.get("sides") or {})]      # one after the other: the work is mostly Python
        d = {"version": DATA_VERSION, "id": meta.get("id"), "meta": meta, "notes": notes,   # (threads only slowed it)
             "arms": {s: _arm_data(folder, meta, s, t_zero, notes) for s in sides},
             "imu": _imu_data(folder, meta, t_zero, notes)}
        if meta.get("state") != "running":
            tmp = cache.with_suffix(".tmp")
            tmp.write_text(json.dumps(d), encoding="utf-8")
            tmp.replace(cache)
        return d


# ─────────────────────────────────────────────────────────────── the runs' folders

def read_meta(folder: Path) -> dict:
    p = Path(folder) / "meta.json"
    if not p.is_file():
        raise UserError("That Optimization run is not there any more.")
    return json.loads(p.read_text(encoding="utf-8"))


def write_meta(folder: Path, meta: dict) -> None:
    tmp = Path(folder) / "meta.json.tmp"
    tmp.write_text(json.dumps(meta, indent=1), encoding="utf-8")
    tmp.replace(Path(folder) / "meta.json")


def list_runs(logs_root: Path, limit: int = 30) -> list[dict]:
    """The latest runs, newest first: ``{id, started_local, programs, state}``."""
    out = []
    for p in sorted(Path(logs_root).glob("*/optimize/*/meta.json"), reverse=True)[:limit]:
        try:
            m = json.loads(p.read_text(encoding="utf-8"))
        except ValueError:
            continue
        out.append(dict(id=m.get("id"), started_local=m.get("started_local"), state=m.get("state"),
                        sides={s: dict(program_id=v.get("program_id"), name=v.get("program_name"), file=v.get("file"))
                               for s, v in (m.get("sides") or {}).items()}))
    return out


def run_folder(logs_root: Path, run_id: str) -> Path:
    """``<day>_<HHMMSS>`` (the id a run is given) to its folder."""
    import re

    m = re.fullmatch(r"(\d{4}-\d{2}-\d{2})_(\d{6})", str(run_id or ""))
    if not m:
        raise UserError("That is not an Optimization run.")
    folder = Path(logs_root) / m.group(1) / "optimize" / m.group(2)
    if not (folder / "meta.json").is_file():
        raise UserError("That Optimization run is not there any more.")
    return folder


def safe_name(name: str) -> str:
    stem = "".join(ch if ch.isalnum() or ch in "._-" else "_" for ch in Path(str(name or "program.txt")).name)[:80]
    return stem if stem.lower().endswith(".txt") else f"{stem}.txt"

