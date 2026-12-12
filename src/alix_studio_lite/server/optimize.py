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
DATA_VERSION = 6              #: data.json made by an older Lite is made again (6: the IMU's biggest shakes, 12 Dec)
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


def programs_of(meta: dict, side: str) -> list[dict]:
    """An arm's programs in the run, in their order (UI 2.33: a section's programs one after another; an older run's
    one program as it was kept)."""
    st = (meta.get("sides") or {}).get(side) or {}
    return list(st.get("programs") or ([st] if st else []))


def _program_file(folder: Path, meta: dict, side: str, k: int = 0) -> Path | None:
    rows = programs_of(meta, side)
    name = rows[k].get("file") if 0 <= k < len(rows) else None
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
    return dict(force=c["force"], sensor=c["sensor"][:, :3], inertia=f["mass_kg"] * acc, fit=f,
                still=wf.still_mask(feed["t"], feed["q"]))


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
            fs = res["sensor"]                                           # the sensor's own axes: RealMan's Fx, Fy, Fz
            out["force"] = dict(thin(t, {"size": size, "x": f[:, 0], "y": f[:, 1], "z": f[:, 2],
                                         "fx": fs[:, 0], "fy": fs[:, 1], "fz": fs[:, 2],
                                         "inertia": np.linalg.norm(res["inertia"], axis=1)}),
                                peak_n=round(float(np.nanmax(size)), 1), p95_n=round(float(np.nanpercentile(size, 95)), 1),
                                hand_weight_n=round(float(res["fit"]["weight_n"]), 2),
                                noise_n=round(float(np.nanmedian(size[res["still"]])), 2) if res["still"].any() else None,
                                pole_mm=pole if pole is not None else 150.0)
            if pole is None:
                say(f"{S}: the pole height is not known for this run; the force was worked out with the pole at 150 mm.")
        except Exception as exc:                                         # noqa: BLE001 - one plot, not the page
            say(f"{S}: the contact force could not be worked out ({exc}).")
    rows = programs_of(meta, side)
    out["files"] = []
    for k, row in enumerate(rows):
        prog = _program_file(folder, meta, side, k)
        if prog is None:
            continue
        P = S if len(rows) == 1 else f"{S} program {row.get('program_id')}"
        if len(rows) > 1 and row.get("job") is None and meta.get("state") != "running":
            say(f"{P}: it did not run (the run stopped before it).")      # never matched to frames of another program
            continue
        placed = _place_file(feed, prog, row, t_zero, P, say)
        if placed is not None:
            placed.update(index=k, program_id=row.get("program_id"), stage=row.get("stage"))
            out["files"].append(placed)
    if not out["files"]:
        say(f"{S}: no program file to compare: give its .txt (Compare with a file) to see it here.")
        return out
    first = out["files"][0]                                              # the first file's keys as before
    out["file"], out["match"] = first["file"], first["match"]
    return out


def _place_file(feed: dict | None, prog: Path, row: dict, t_zero: float, S: str, say) -> dict | None:
    """One program's file placed on the run's clock by the arm's feed: only the frames of the time its program ran
    (``t_start``..``t_end``, monotonic, when the run kept them: a section's programs one after another)."""
    ir = _tool("imu_runs")
    try:
        qfile = ir.read_program(prog)
    except Exception as exc:                                             # noqa: BLE001
        say(f"{S}: {prog.name} could not be read ({exc}).")
        return None
    match = None
    t0 = None
    if feed is not None and qfile.shape[1] == feed["q"].shape[1]:
        sel = np.ones(len(feed["t"]), dtype=bool)
        if row.get("t_start") is not None:
            sel &= feed["t"] >= float(row["t_start"]) - 0.5
        if row.get("t_end") is not None:
            sel &= feed["t"] <= float(row["t_end"]) + 0.5
        fq, ft = feed["q"][sel], feed["t"][sel]
        if len(fq) < 10:
            say(f"{S}: the feed has no frames for the time {prog.name} ran.")
        else:
            at0 = np.nonzero(np.linalg.norm(fq - qfile[0], axis=1) < START_DEG)[0]
            k = int(at0[0]) if len(at0) else 0                           # from the arm at the file's first line (staged)
            lines, dist = ir.match_lines(fq[k:], qfile)
            end = int(np.argmax(lines == lines[-1]))                     # the frame that reached its last line
            on = np.nonzero((lines >= 1) & (dist < FOLLOW_DEG))[0]       # the frames that follow the file closely,
            on = on[on <= end]                                           # until it reached its end (held there after)
            if len(on) >= 10:
                tf_on = ft[k:][on]
                t0 = float(np.median(tf_on - FILE_DT * lines[on])) - t_zero  # where line 0 falls on the run's clock
                reached = bool((np.linalg.norm(fq[k:] - qfile[-1], axis=1) < FOLLOW_DEG).any())
                last = len(qfile) - 1 if reached else int(lines[on[-1]])    # a hold at its end matches any of its lines
                followed = dist[on[0]:on[-1] + 1]
                match = dict(start_s=round(t0, 3), last_line=last, lines=int(len(qfile)),
                             median_deg=round(float(np.median(followed)), 2),
                             p95_deg=round(float(np.percentile(followed, 95)), 2),
                             played_s=round(float(tf_on[-1] - tf_on[0]), 2),
                             file_s=round(FILE_DT * (len(qfile) - 1), 2))
                if last < len(qfile) - 1 - 40:
                    say(f"{S}: the arm reached line {last + 1} of {len(qfile)} only (stopped early?).")
                if match["median_deg"] > 2.0:
                    say(f"{S}: the feed follows {prog.name} loosely ({match['median_deg']} deg off, median): is it "
                        "the program that ran?")
            else:
                say(f"{S}: the arm never followed {prog.name}: is it the program that ran?")
    elif feed is not None:
        say(f"{S}: {prog.name} has {qfile.shape[1]} joints, the feed {feed['q'].shape[1]}: drawn on its own time.")
    start = t0 if t0 is not None else 0.0
    tf = start + FILE_DT * np.arange(len(qfile))
    return dict(file=dict(thin(tf, {f"j{i + 1}": qfile[:, i] for i in range(qfile.shape[1])}), name=prog.name,
                          lines=int(len(qfile)), placed=t0 is not None),
                match=match)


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
                peak_rock=round(float(np.max(sig["rock"])), 3), shake=_shakes(ir, sig, t_zero))


SHAKE_TOP = 5                 #: the biggest shakes numbered on the IMU plot (the user, 12 Dec: "mark the imu oscillation")


def _shakes(ir, sig: dict, t_zero: float) -> dict | None:
    """Where the base shakes: the rocking rate above the bar of tools/imu_runs.py (BAR_X x the run's still noise),
    and its SHAKE_TOP biggest peaks (at least PEAK_GAP_S apart), each with the stretch above the bar around it."""
    try:
        floor, _src = ir.noise_floor(sig, None)
        bar = ir.BAR_X * floor
        peaks = ir.find_peaks_above(sig, bar, ir.find_sections(sig, bar))
    except Exception:                                                    # noqa: BLE001 - the plot is drawn without it
        return None
    top = sorted(peaks, key=lambda p: -p["peak_deg_s"])[:SHAKE_TOP]
    return dict(bar=round(float(bar), 3), floor=round(float(floor), 4), bar_x=ir.BAR_X,
                top=[dict(n=k + 1, t=round(p["t_peak"] - t_zero, 3), peak=round(p["peak_deg_s"], 2),
                          t0=round(p["section_t0"] - t_zero, 3), t1=round(p["section_t1"] - t_zero, 3))
                     for k, p in enumerate(top)])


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
                        section=m.get("section"),
                        sides={s: dict(program_id=v.get("program_id"), name=v.get("program_name"), file=v.get("file"),
                                       programs=[r.get("program_id") for r in programs_of(m, s)])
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



# ──────────────────────────────────────────────────────────────── Phase 2: the regions chosen on the IMU plot, edited

EDIT_MIN_LINES = 3            #: a region shorter than this is not a region
S_EDGE_WARN_DEGS = 5.0        #: S profile: a joint faster than this where the region joins the file is warned


def _edit_region(seg: np.ndarray, r: dict) -> tuple[np.ndarray, list[str]]:
    """One region's lines, edited in Tune's order (optimise/manual.py: Trim, Mean Smooth, Scale), each inside the region
    only, so its first and last lines, where it joins the rest of the file, stay exactly as they were."""
    from ..optimise import manual

    done = []
    if r.get("trim"):
        p = manual.params({k: r.get(k) for k in ("idle_threshold_md", "idle_min_run", "idle_window")})
        before = len(seg)
        seg = manual.trim_idle(seg, p)["data"]
        done.append(f"trim (-{before - len(seg)} lines)")
    win = r.get("smooth_window")
    if win not in (None, "", 0, "0", False):
        w = manual.validate_odd(win, 101)
        if len(seg) >= 3:
            seg = manual.mean_smooth(seg, w)
            done.append(f"smooth {w}")
    pct = float(r.get("scale_pct") or 100.0)
    if not 10.0 <= pct <= 1000.0:
        raise UserError("Scale is 10 to 1000 % (100 % keeps the speed, 150 % is slower, 50 % faster).")
    if abs(pct - 100.0) > 1e-9:
        seg = manual.interpolate_region(seg, pct)[0]
        done.append(f"scale {pct:g} %")
    if r.get("s_profile"):                       # ease in and out: the path kept, the speed ramped (S-shaped)
        ramp = float(r.get("s_ramp_pct") or manual.S_RAMP_PCT)
        edge = float(r.get("s_edge_pct") or manual.S_EDGE_PCT)
        try:
            before = len(seg)
            seg = manual.s_profile_region(seg, ramp, edge)[0]
        except ValueError as exc:
            raise UserError(str(exc)) from None
        done.append(f"S profile (ramps {ramp:g} %, ends at {edge:g} % speed, +{(len(seg) - before) * FILE_DT:.2f} s)")
    return seg.astype(np.int64), done


def _file_of_regions(side: str, files: list[dict], regions: list[dict]) -> int:
    """The program whose placed file holds every region (by its middle): one program's file is edited at a time."""
    if not any(f.get("match") for f in files):
        return 0                                                         # none placed: said as such by edit_file
    found = set()
    for r in regions:
        if "t0" not in r:
            continue
        mid = (float(r["t0"]) + float(r["t1"])) / 2
        k = next((f["index"] for f in files if f.get("match") and
                  f["match"]["start_s"] <= mid <= f["match"]["start_s"] + FILE_DT * (f["match"]["lines"] - 1)), None)
        if k is None:
            raise UserError(f"{side.upper()}: a region lies outside every program's .txt on the run's clock.",
                            "Choose the region where a program's lines are drawn on the plot.")
        found.add(k)
    if len(found) > 1:
        raise UserError(f"{side.upper()}: the regions lie in different programs.",
                        "Generate one program's file at a time: clear the regions of the others.")
    return found.pop() if found else 0


def edit_file(folder: Path, side: str, regions: list[dict], name: str | None = None, index: int | None = None) -> dict:
    """The run's .txt for ``side`` with each region edited (``regions``: ``{t0, t1}`` seconds on the run's clock, as
    chosen on the IMU plot, or ``{line0, line1}`` 1-based lines; with ``trim``, ``smooth_window``, ``scale_pct``).
    The run's clock is turned into the file's lines with the match of the feed to the file (``session_data``). The
    result is kept in the run's folder and returned with its text and a preview."""
    from ..motion import timing, track

    meta = read_meta(folder)
    files = ((session_data(folder).get("arms") or {}).get(side) or {}).get("files") or []
    if index is None and any("t0" in r for r in regions):
        index = _file_of_regions(side, files, regions)          # the program the regions were chosen in (UI 2.33)
    index = int(index or 0)
    prog = _program_file(folder, meta, side, index)
    if prog is None:
        raise UserError(f"{side.upper()}: this run has no .txt to edit.", "Give its .txt (Compare with a file) and run again.")
    md = np.asarray(track.read_md(prog), dtype=np.int64)
    n = len(md)
    start_s = None
    if any("t0" in r for r in regions):
        m = next((f["match"] for f in files if f.get("index") == index), None)
        if not m:
            raise UserError(f"{side.upper()}: the .txt could not be placed on the run's clock, so a region on the IMU plot "
                            "cannot be turned into its lines.", "Choose the region by line numbers instead.")
        start_s = float(m["start_s"])
    spans = []
    for r in regions:
        if "t0" in r:
            a = int(round((float(r["t0"]) - start_s) / FILE_DT))
            b = int(round((float(r["t1"]) - start_s) / FILE_DT))
        else:
            a, b = int(r["line0"]) - 1, int(r["line1"]) - 1
        a, b = max(0, min(a, b)), min(n - 1, max(a, b))
        if b - a + 1 < EDIT_MIN_LINES:
            where = (f"the .txt runs from {start_s:.2f} s to {start_s + FILE_DT * (n - 1):.2f} s on the run's clock"
                     if start_s is not None else f"the .txt has {n} lines")
            raise UserError(f"{side.upper()}: a region lies outside the .txt or is shorter than {EDIT_MIN_LINES} lines "
                            f"({where}).")
        spans.append((a, b, r))
    if not spans:
        raise UserError("Choose a region on the IMU plot first.")
    spans.sort(key=lambda x: x[0])
    for (a0, b0, _), (a1, _b1, _) in zip(spans, spans[1:]):
        if a1 <= b0:
            raise UserError("Two regions overlap: remove one, or choose them again.")
    parts, report, cursor, out_at = [], [], 0, 0
    for a, b, r in spans:
        parts.append(md[cursor:a])
        out_at += a - cursor
        seg, done = _edit_region(md[a:b + 1], r)
        if r.get("s_profile"):                   # an S profile slows the region's ends: the file's speed there must be low
            v = lambda i, j: float(np.abs(md[j] - md[i]).max()) / 1000.0 / FILE_DT          # noqa: E731 - deg/s
            fast = [f"{w} {sp:.0f} deg/s" for w, sp in (("start", v(a - 1, a) if a > 0 else 0.0),
                                                         ("end", v(b, b + 1) if b + 1 < n else 0.0)) if sp > S_EDGE_WARN_DEGS]
            if fast:
                done.append("WARNING: the arm is moving at the region's " + " and ".join(fast)
                            + ", so the S profile makes a speed jump there; choose the edges where the arm is (nearly) still")
        parts.append(seg)
        report.append(dict(line0=a + 1, line1=b + 1, lines_in=int(b - a + 1), lines_out=int(len(seg)),
                           out0=out_at + 1, out1=out_at + len(seg), done=done or ["unchanged"]))
        out_at += len(seg)
        cursor = b + 1
    parts.append(md[cursor:])
    out = np.concatenate([p for p in parts if len(p)], axis=0)
    base = Path(name or prog.name).stem
    if base.upper().startswith(side.upper() + "_"):
        base = base[len(side) + 1:]
        if index and base.startswith(f"{index + 1}_"):    # a later program's run copy: RIGHT_2_<name>
            base = base[len(str(index + 1)) + 1:]
    out_name = safe_name(f"{base}_optimized.txt")
    data = track.track_bytes(out)
    (folder / f"{side.upper()}_{out_name}").write_bytes(data)
    limits = ""
    try:
        from ..motion.checks import check_bytes, failures_text
        from ..motion.limits import load_limits

        rep = check_bytes(out, load_limits(side), raw_md=md)
        limits = "" if rep.passed else failures_text(rep.to_dict())
    except Exception as exc:                                             # noqa: BLE001 - shown, never in the way
        limits = f"the limits could not be checked ({exc})"
    deg = lambda a: np.asarray(a, dtype=float) / 1000.0                  # noqa: E731
    t_in, t_out = FILE_DT * np.arange(n), FILE_DT * np.arange(len(out))
    row = programs_of(meta, side)[index] if index < len(programs_of(meta, side)) else {}
    return dict(side=side, index=index, program_id=row.get("program_id"), stage=row.get("stage"),
                name=out_name, content=data.decode("utf-8"), lines=int(len(out)), lines_in=int(n),
                seconds=round(timing.duration_for(len(out)), 3), seconds_in=round(timing.duration_for(n), 3),
                regions=report, limits=limits,
                preview=dict(before=thin(t_in, {f"j{i + 1}": deg(md[:, i]) for i in range(md.shape[1])}),
                             after=thin(t_out, {f"j{i + 1}": deg(out[:, i]) for i in range(out.shape[1])})))
