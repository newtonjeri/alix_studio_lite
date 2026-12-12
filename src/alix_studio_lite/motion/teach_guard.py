"""Teach Guard (the user, 11 Dec 2026): while an arm is drag-taught, say for each joint whether the pose is fine, close
to a limit or too far, so the user can teach a file that still runs when the UGV stands up to 30 mm off ("offset
30 mm plus or minus") and turned 1 deg; then check the whole recorded file the same way.

The rules come from the 21-series offset check (11 Dec): the files that failed had J4 near 0 (the arm almost straight,
no reach left) or J2 / J6 close to their limits.

- every joint: green at 20 deg or more from its limit, yellow from 10 to 20 deg, red under 10 deg;
- J4 also: green with |J4| from 30 to 110 deg, yellow from 15 to 30 deg (or over 110), red under 15 deg (straight arm);
- the offset room: the same hand pose with the UGV moved 30 mm front, rear, left, right and the four diagonals (30 mm
  on both axes) and turned 1 deg each way; each must have an arm pose near the taught one (program_offset's IK) with
  every joint at least 0.5 deg inside its limit (red when one has none; yellow when one comes within 10 deg). Each
  offset is followed along the motion (each pose solved from the one before, as the offset tool and the file check do):
  a single pose is nearly always reachable, but near a singular pose the moved arm has to jump to another shape, which
  the offset tool refuses ("no arm pose near the taught one": the bowl's scrubbing on 11 Dec, J2 and J6 both near 0);
- the singular poses (alix_workspace.redundancy, the vendor's four: J2 and J6 at 0, J4 at 0, J2 at 0 with |J3| at 90,
  J6 at 0 with |J5| at 90): red within 5 deg of one, yellow within 15 deg (the early warning: the followed offsets turn red where
  it really fails), on the joints involved.

Only numpy work: run it away from the web server (server/api_guard: a process of its own).
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

from . import program_offset as po

OFFSET_MM = 30.0
TILT_DEG = 1.0
GREEN_DEG = 20.0             # a joint this far from its limit or more is green
RED_DEG = 10.0               # under this: red
J4_GREEN = (30.0, 110.0)     # |J4| in this band is green
J4_RED = 15.0                # |J4| under this: red (the arm almost straight)
SING_RED = 5.0               # within this of a singular pose: red (the followed offsets say when it really fails)
SING_YELLOW = 15.0           # within this: yellow, the early warning
JUMP_DEG = 30.0              # the moved arm's change from the taught one may not change more than this between two poses
                             # 0.1 s apart (12 Dec, Rim_inside_02: offsets that run change 21 deg at most; the arm that
                             # flips to another shape near a singular pose, 62 to 151 deg: each pose alone is solvable)
LIVE_JUMP_DEG = 45.0         # the same between two live readings (about 0.25 s apart)
PATH_MARGIN_DEG = 0.5        # the offset tool's limit (Lite's L1)
SAMPLE_S = 0.1               # the file check looks at a pose every 0.1 s
CLOCK_S = 0.005
WORKERS = 5                  # the file check's processes (one offset each at a time)

LEVELS = ("green", "yellow", "red")

# UGV offset (program_offset.UgvOffset): +X front, +Y left, +yaw anticlockwise
OFFSETS = {
    "front": (1, 0, 0), "rear": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0),
    "front+left": (1, 1, 0), "front+right": (1, -1, 0), "rear+left": (-1, 1, 0), "rear+right": (-1, -1, 0),
    "tilt anticlockwise": (0, 0, 1), "tilt clockwise": (0, 0, -1),
}

_ARMS: dict = {}


def arm(side: str, pole_mm: float) -> po.Arm:
    """The arm's model at a pole height (kept: making one takes about a second)."""
    key = (side, round(float(pole_mm)))
    if key not in _ARMS:
        if len(_ARMS) > 8:
            _ARMS.clear()
        _ARMS[key] = po.Arm(side, min(max(key[1], 0), 300) / 1000.0)
    return _ARMS[key]


def _worst(levels) -> str:
    return max(levels, key=LEVELS.index, default="green")


def singular(q_deg) -> dict:
    """The nearest of the vendor's singular poses: how far (deg), which, the joints that move it away, and words."""
    q = [float(v) for v in q_deg]
    at = lambda v, t: abs(abs(v) - t)                                              # noqa: E731
    kinds = [(max(at(q[1], 0), at(q[5], 0)), (2, 6), "J2 and J6 both near 0 (shoulder and wrist line up)",
              "keep J6 (the wrist) 20 deg or more from 0, on one side, or J2 away from 0"),
             (at(q[3], 0), (4,), "J4 near 0 (the arm straight)", "bring the hand closer to the arm"),
             (max(at(q[1], 0), at(q[2], 90)), (2, 3), "J2 near 0 with J3 near 90", "move J2 or J3 away"),
             (max(at(q[5], 0), at(q[4], 90)), (5, 6), "J6 near 0 with J5 near 90", "move J5 or J6 away")]
    m, joints, what, fix = min(kinds, key=lambda k: k[0])
    level = "red" if m < SING_RED else "yellow" if m < SING_YELLOW else "green"
    return dict(margin=round(m, 1), joints=list(joints), level=level, what=what, fix=fix,
                why="" if level == "green" else f"{what}, {m:.0f} deg from the singular pose: {fix}")


def joint_levels(q_deg, lower, upper) -> list[dict]:
    """Each joint at ``q_deg``: its margin to the nearer limit and its colour, with why in words."""
    out = []
    for j, (q, lo, hi) in enumerate(zip(q_deg, lower, upper), 1):
        margin = float(min(q - lo, hi - q))
        near = "upper" if hi - q < q - lo else "lower"
        level = "red" if margin < RED_DEG else "yellow" if margin < GREEN_DEG else "green"
        why = "" if level == "green" else f"{margin:.0f} deg from its {near} limit ({hi if near == 'upper' else lo:.0f} deg)"
        if j == 4:
            a = abs(float(q))
            if a < J4_RED:
                level, why = "red", f"almost straight (|J4| {a:.0f} deg): no reach left, bring the hand closer to the arm"
            elif a < J4_GREEN[0] and level != "red":
                level, why = "yellow", f"getting straight (|J4| {a:.0f} deg, keep it over {J4_GREEN[0]:.0f})"
            elif a > J4_GREEN[1] and level == "green":
                level, why = "yellow", f"folded a lot (|J4| {a:.0f} deg, keep it under {J4_GREEN[1]:.0f})"
        out.append(dict(j=j, deg=round(float(q), 1), lower=round(float(lo), 1), upper=round(float(hi), 1),
                        margin=round(margin, 1), level=level, why=why))
    sg = singular(q_deg)
    if sg["level"] != "green" and not sg["what"].startswith("J4"):          # J4 straight has its own rule above
        for j in sg["joints"]:
            e = out[j - 1]
            if LEVELS.index(sg["level"]) > LEVELS.index(e["level"]):
                e.update(level=sg["level"], why=sg["why"], sing=sg["margin"])
    return out


def _offset(name: str, amount: float) -> po.UgvOffset:
    """One direction at ``amount`` (mm, or deg for a turn)."""
    ux, uy, uyaw = OFFSETS[name]
    return po.UgvOffset(ux * amount, uy * amount, uyaw * amount)


def _offset_moves(a: po.Arm, mm: float = OFFSET_MM, deg: float = TILT_DEG):
    for name in OFFSETS:
        off = _offset(name, deg if name.startswith("tilt") else mm)
        D = off.path_move()
        yield name, off, np.linalg.inv(a.T_base) @ D @ a.T_base


def _moved_pose(a: po.Arm, q_rad, T_tip, D_ab, start_rad) -> dict:
    """The taught pose moved for one offset: solved or why not, and the moved pose's smallest joint margin."""
    target = D_ab @ T_tip
    q, ok = a.nearest(q_rad, target, start_rad)
    if not ok:
        why = "past reach (the arm straight)" if a.past_reach(target) else \
            "a joint at its limit" if np.any(np.isclose(q, a.solver.lower) | np.isclose(q, a.solver.upper)) else \
            "no arm pose near the taught one (the moved arm would jump to another shape: a singular pose on the way)"
        return dict(ok=False, why=why, q=q)
    qd = np.degrees(q)
    m = np.minimum(qd - a.lower_deg, a.upper_deg - qd)
    j = int(np.argmin(m))
    if m[j] < PATH_MARGIN_DEG:
        return dict(ok=False, why=f"J{j + 1} at its limit", q=q, margin=float(m[j]), joint=j + 1)
    return dict(ok=True, why="", q=q, margin=float(m[j]), joint=j + 1)


_FOLLOW: dict = {}           # (side, pole) -> {"q": the last reading (rad), offset name -> the moved arm's change (rad)}
JUMP_RESET_DEG = 25.0        # a reading this far from the last one (the arm moved by itself, or Lite restarted): start again


def live(side: str, pole_mm: float, joints_deg, reset: bool = False, mm: float = OFFSET_MM, deg: float = TILT_DEG) -> dict:
    """One pose now: each joint's colour, the offset room at +-30 mm / +-1 deg, and the pose's colour and words. Each
    offset is followed from the reading before (``reset``: from this pose, as at START), as the file will be."""
    a = arm(side, pole_mm)
    q = np.asarray(joints_deg[:7], dtype=float)
    joints = joint_levels(q, a.lower_deg, a.upper_deg)
    qr = np.radians(q)
    T_tip = a.arm_tip(q)[0]
    key = (side, round(float(pole_mm)), float(mm), float(deg))
    fol = _FOLLOW.get(key)
    if reset or fol is None or np.degrees(np.abs(qr - fol["q"]).max()) > JUMP_RESET_DEG:
        fol = _FOLLOW[key] = {"q": qr}
    rows = []
    for name, off, D_ab in _offset_moves(a, mm, deg):
        delta = fol.get(name, np.zeros(7))
        r = _moved_pose(a, qr, T_tip, D_ab, qr + delta)
        if r["ok"] and np.any(delta):
            jump = float(np.degrees(np.abs((r["q"] - qr) - delta)).max())
            if jump > LIVE_JUMP_DEG:
                j = int(np.argmax(np.abs((r["q"] - qr) - delta))) + 1
                fol[name] = r["q"] - qr
                r = dict(r, ok=False, why=f"the moved arm would flip to another shape here (J{j} jumps {jump:.0f} deg)")
        if r["ok"]:
            fol[name] = r["q"] - qr
        elif not np.any(delta):
            pass                                            # not reachable even from the taught pose itself
        else:
            r = dict(r, why="the moved arm would have to jump to another shape here (a singular pose on the way)")
        level = "red" if not r["ok"] else "yellow" if r["margin"] < RED_DEG else "green"
        rows.append(dict(name=name, offset=[off.dx_mm, off.dy_mm, off.yaw_deg], ok=r["ok"], level=level, why=r["why"],
                         margin=None if r.get("margin") is None else round(r["margin"], 1), joint=r.get("joint")))
    fol["q"] = qr
    reach = float(a.reach_m - np.linalg.norm((T_tip @ a.wrist_in_tip)[:3] - a.shoulder)) * 1000.0
    off_level = _worst(r["level"] for r in rows)
    level = _worst([off_level, *(j["level"] for j in joints)])
    words = [f"J{j['j']}: {j['why']}" for j in joints if j["level"] == "red"]
    words += [f"{r['name']} {_amount(r['name'], mm, deg)}: {r['why']}" for r in rows if r["level"] == "red"]
    if not words:
        words = [f"J{j['j']}: {j['why']}" for j in joints if j["level"] == "yellow"] or \
                [f"{r['name']} {_amount(r['name'], mm, deg)}: J{r['joint']} {r['margin']:.0f} deg from its limit" for r in rows
                 if r["level"] == "yellow"]
    return dict(level=level, joints=joints, offset=dict(level=off_level, mm=mm, tilt_deg=deg, rows=rows),
                reach_mm=round(reach, 1), singular=singular(q),
                words=words or [f"Good pose: every joint has room and the {mm:g} mm offset works here."])


def _amount(name: str, mm: float = OFFSET_MM, deg: float = TILT_DEG) -> str:
    return f"{deg:g} deg" if name.startswith("tilt") else f"{mm:g} mm"


def _spans(t: np.ndarray, bad: np.ndarray) -> list[tuple[float, float]]:
    out, start = [], None
    for k, b in enumerate(bad):
        if b and start is None:
            start = k
        if start is not None and (not b or k == len(bad) - 1):
            end = k if b else k - 1
            out.append((round(float(t[start]), 1), round(float(t[end]), 1)))
            start = None
    return out


def _follow(job) -> dict:
    """One offset followed along the sampled file (each pose solved from the one before, as the offset tool does)."""
    side, pole_mm, name, amount, q, t = job
    a = arm(side, pole_mm)
    off = _offset(name, amount)
    D_ab = np.linalg.inv(a.T_base) @ off.path_move() @ a.T_base
    qr, T = np.radians(q), a.arm_tip(q)
    ok = np.ones(len(q), dtype=bool)
    margin = np.full(len(q), np.nan)
    why_first, delta = None, np.zeros(7)
    for k in range(len(q)):
        r = _moved_pose(a, qr[k], T[k], D_ab, qr[k] + delta)
        if r["ok"] and k:
            jump = float(np.degrees(np.abs((r["q"] - qr[k]) - delta)).max())
            if jump > JUMP_DEG:
                j = int(np.argmax(np.abs((r["q"] - qr[k]) - delta))) + 1
                r = dict(r, ok=False, why=f"the moved arm flips to another shape: J{j} jumps {jump:.0f} deg in "
                                          f"{SAMPLE_S:g} s (a singular pose on the way)")
                delta = r["q"] - qr[k]
        if r["ok"]:
            delta = r["q"] - qr[k]
            margin[k] = r["margin"]
        else:
            ok[k] = False
            if why_first is None:
                why_first = dict(t_s=round(float(t[k]), 1), why=r["why"])
    unit = "deg" if name.startswith("tilt") else "mm"
    return dict(name=name, value=float(amount), unit=unit, amount=f"{amount:g} {unit}", offset=[off.dx_mm, off.dy_mm, off.yaw_deg], ok=bool(ok.all()),
                failed_s=_spans(t, ~ok), first=why_first,
                min_margin=None if np.all(np.isnan(margin)) else round(float(np.nanmin(margin)), 1))


def amounts(values, need: float) -> list[float]:
    """The amounts to test along each direction: those asked for (positive, at most 12) and the required one, sorted."""
    out = set()
    for v in values or []:
        try:
            v = float(v)
        except (TypeError, ValueError):
            continue
        if 0 < v <= 200:
            out.add(round(v, 2))
    out.add(round(float(need), 2))
    return sorted(out)[:12]


def check_file(md: np.ndarray, side: str, pole_mm: float, progress=None, pool=None, need_mm: float = OFFSET_MM,
               need_deg: float = TILT_DEG, test_mm=(), test_deg=()) -> dict:
    """The whole recording, a pose every 0.1 s: each joint's colour along the file, and each offset followed along it
    (each pose solved from the one before, as the offset tool does), in each direction at every amount of ``test_mm``
    (the turns: ``test_deg``) and at the required one (``need_mm``, ``need_deg``). The verdict, the colour strip and
    the advice are for the required amount: OK when no pose is red and every direction follows it all the way; the
    other amounts fill the grid (each direction at each amount, and the largest it follows up to)."""
    a = arm(side, pole_mm)
    step = max(1, int(round(SAMPLE_S / CLOCK_S)))
    idx = np.arange(0, len(md), step)
    if idx[-1] != len(md) - 1:
        idx = np.append(idx, len(md) - 1)
    q = md[idx] / 1000.0
    t = idx * CLOCK_S

    levels = [joint_levels(row, a.lower_deg, a.upper_deg) for row in q]
    pose_red = np.array([any(j["level"] == "red" for j in lv) for lv in levels])
    pose_yel = np.array([any(j["level"] == "yellow" for j in lv) for lv in levels])
    watch = {}
    for k, lv in enumerate(levels):
        for j in lv:
            if j["level"] == "red":
                w = watch.setdefault(j["j"], dict(j=j["j"], times=[], worst=None))
                w["times"].append(float(t[k]))
                key = j["sing"] if "sing" in j else abs(j["deg"]) if j["j"] == 4 and abs(j["deg"]) < J4_RED else j["margin"]
                if w["worst"] is None or key < w["worst"][0]:
                    w["worst"] = (key, j["deg"], float(t[k]), j["why"])

    mm_list, deg_list = amounts(test_mm, need_mm), amounts(test_deg, need_deg)
    jobs = [(side, float(pole_mm), name, v, q, t) for name in OFFSETS
            for v in (deg_list if name.startswith("tilt") else mm_list)]
    # the required amount first: its rows are what the strip and the verdict need
    jobs.sort(key=lambda j: j[3] != (need_deg if j[2].startswith("tilt") else need_mm))
    done = []
    for o in (pool.map(_follow, jobs) if pool is not None else map(_follow, jobs)):
        done.append(o)
        if progress:
            progress(len(done), len(jobs), f"{o['name']} {o['amount']} checked")
    need = lambda o: o["value"] == round(float(need_deg if o["unit"] == "deg" else need_mm), 2)     # noqa: E731
    offsets = [o for o in done if need(o)]
    offsets.sort(key=lambda o: list(OFFSETS).index(o["name"]))
    grid = []
    for name in OFFSETS:
        cells = sorted((o for o in done if o["name"] == name), key=lambda o: o["value"])
        best = None
        for c in cells:                                     # the largest amount it follows, every smaller one too
            if not c["ok"]:
                break
            best = c["value"]
        grid.append(dict(name=name, unit=cells[0]["unit"], max_ok=best,
                         cells=[{k: c[k] for k in ("value", "ok", "first", "min_margin", "failed_s")} for c in cells]))

    off_bad = np.zeros(len(idx), dtype=bool)
    for o in offsets:
        for s0, s1 in o["failed_s"]:
            off_bad |= (t >= s0 - 1e-9) & (t <= s1 + 1e-9)
    timeline = ["red" if pr or ob else "yellow" if py else "green" for pr, py, ob in zip(pose_red, pose_yel, off_bad)]
    watch_rows = []
    for j, w in sorted(watch.items()):
        _, deg, at, why = w["worst"]
        watch_rows.append(dict(j=j, at_s=round(at, 1), deg=deg, why=why,
                               spans=_spans(t, np.isin(np.round(t, 3), np.round(w["times"], 3)))))
    ok_all = not pose_red.any() and all(o["ok"] for o in offsets)
    span = lambda s: f"{s[0]:.1f} s" if s[0] == s[1] else f"{s[0]:.1f}-{s[1]:.1f} s"     # noqa: E731
    advice, said = [], set()
    for w in watch_rows:
        same = [x for x in watch_rows if x["why"].split(",")[0] == w["why"].split(",")[0] and "line up" in w["why"]]
        if same and w["why"].split(",")[0] in said:
            continue                                        # J2 and J6 of one singular pose: said once
        names = " + ".join(f"J{x['j']}" for x in same) if same else f"J{w['j']}"
        said.add(w["why"].split(",")[0])
        advice.append(f"{names}: {w['why']} (worst at {w['at_s']:.1f} s, J{w['j']} {w['deg']:.0f} deg); red at "
                      + ", ".join(span(s) for s in w["spans"][:6]))
    advice += [f"UGV {o['name']} {o['amount']} fails from {o['first']['t_s']:.1f} s: {o['first']['why']}"
               for o in offsets if not o["ok"]]
    return dict(side=side, pole_mm=round(float(pole_mm), 1), lines=int(len(md)), seconds=round((len(md) - 1) * CLOCK_S, 2),
                sample_s=SAMPLE_S, offset_mm=float(need_mm), tilt_deg=float(need_deg), test_mm=mm_list, test_deg=deg_list,
                grid=grid, verdict="OK" if ok_all else "RE-TEACH",
                t=[round(float(v), 2) for v in t], timeline=timeline,
                joints=[[round(float(v), 1) for v in row] for row in q],
                lower=[round(float(v), 1) for v in a.lower_deg], upper=[round(float(v), 1) for v in a.upper_deg],
                offsets=offsets, watch=watch_rows, advice=advice,
                red_s=_spans(t, np.array([c == "red" for c in timeline])), checked_at=time.strftime("%Y-%m-%d %H:%M:%S"))


def check_to_file(md_path: str, side: str, pole_mm: float, out_path: str, settings: dict | None = None) -> dict:
    """check_file for a process of its own: its progress, then its result, written to ``out_path`` (the page reads it)."""
    from . import track

    out = Path(out_path)
    t0 = time.time()

    def say(k, n, text):
        out.write_text(json.dumps(dict(state="running", done=k, total=n, text=text, elapsed_s=round(time.time() - t0, 1))))

    try:
        st = dict(settings or {})
        say(0, len(OFFSETS), "reading the file")
        md = track.read_md(md_path)
        from concurrent.futures import ProcessPoolExecutor

        with ProcessPoolExecutor(max_workers=WORKERS) as ex:
            res = check_file(md, side, pole_mm, progress=say, pool=ex, need_mm=float(st.get("need_mm") or OFFSET_MM),
                             need_deg=float(st.get("need_deg") or TILT_DEG), test_mm=st.get("test_mm") or (),
                             test_deg=st.get("test_deg") or ())
        res.update(state="done", elapsed_s=round(time.time() - t0, 1))
    except Exception as exc:                                   # noqa: BLE001 - the page says why
        res = dict(state="failed", error=str(exc) or exc.__class__.__name__)
    out.write_text(json.dumps(res))
    return {k: res.get(k) for k in ("state", "verdict", "error")}


def live_safe(side: str, pole_mm: float, joints_deg, reset: bool = False, mm: float = OFFSET_MM,
              deg: float = TILT_DEG) -> dict:
    try:
        return live(side, pole_mm, joints_deg, reset, mm, deg)
    except Exception as exc:                                   # noqa: BLE001
        return dict(level="unknown", error=str(exc) or exc.__class__.__name__)
