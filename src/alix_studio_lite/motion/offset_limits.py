"""How far a recorded Program can be moved for the UGV's offset (the user, 29 Nov 2026): "the joints position margins of
the original txt file with applied offset" and "the maximum offset values in X Y and Yaw that we can generate the
trajectories for from the original path files" ("the 2 are related").

Along each direction of the UGV's offset (motion/program_offset.UgvOffset: X forward, Y left, yaw anticlockwise; +X,
-X, +Y, -Y, +yaw, -yaw, and the four X-Y diagonals at no turn), the offset is grown along a ladder of steps to the first
failure, then the boundary is found by halving the gap to 1 mm / 0.1 deg. Two boundaries:

- PATH: the moved Program exists: every line has an arm pose near the taught one, no joint within 0.5 deg of its limit
  (Lite's L1), no step over 10 deg between lines (no jump of the arm's shape), the hand on the moved path (verdict not
  CANNOT);
- AS TIMED: that, and it runs at the file's own timing (verdict FOLLOWS: speed, acceleration and jerk within 10 % of the
  taught file's). Between the two the timing must be redone (verdict RETIME).

Every offset tried keeps each joint's smallest margin to its limit over the whole file (deg, the URDF's limits, which
the IK and Lite's checks share): the margins shrink as the offset grows, and the PATH boundary is where one of them
reaches 0.5 deg, or where a line has no arm pose (past the arm's reach). The joint margins do not show the reach: a
Program moved farther away straightens the arm (J4 towards 0), which takes J4 away from its limit; so each offset
also keeps the REACH MARGIN, how far (mm) the wrist centre stays inside the straight arm's 466 mm from the shoulder.

Assumes the verdict changes once along a direction (the first failure on the ladder is taken; a direction that would
pass again further out is not looked for).
"""
from __future__ import annotations

import math
import re
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import program_offset as po

#: name -> (unit offset (dx mm, dy mm, yaw deg), the ladder of magnitudes along it, the resolution, the unit)
_T = [5, 10, 20, 30, 40, 60, 80, 100, 130, 160, 200, 250]
_R = [0.5, 1, 2, 3, 5, 7.5, 10, 15, 20, 30, 45]
DIRECTIONS = {
    "+X": ((1, 0, 0), _T, 1.0, "mm"), "-X": ((-1, 0, 0), _T, 1.0, "mm"),
    "+Y": ((0, 1, 0), _T, 1.0, "mm"), "-Y": ((0, -1, 0), _T, 1.0, "mm"),
    "+yaw": ((0, 0, 1), _R, 0.1, "deg"), "-yaw": ((0, 0, -1), _R, 0.1, "deg"),
    "+X+Y": ((1 / math.sqrt(2), 1 / math.sqrt(2), 0), _T, 1.0, "mm"),
    "+X-Y": ((1 / math.sqrt(2), -1 / math.sqrt(2), 0), _T, 1.0, "mm"),
    "-X+Y": ((-1 / math.sqrt(2), 1 / math.sqrt(2), 0), _T, 1.0, "mm"),
    "-X-Y": ((-1 / math.sqrt(2), -1 / math.sqrt(2), 0), _T, 1.0, "mm"),
}


def joint_margins(md: np.ndarray, side: str) -> list:
    """Each joint's smallest distance to its limit over the file, deg."""
    arm = po.Arm(side, 0.15)
    q = md / 1000.0
    return [round(float(v), 2) for v in np.minimum(q - arm.lower_deg, arm.upper_deg - q).min(axis=0)]


def reach_margin_mm(md: np.ndarray, side: str, pole_m: float) -> float:
    """How far (mm) the wrist centre stays inside the straight arm's reach from the shoulder, at the file's farthest line."""
    arm = po.Arm(side, pole_m)
    w = (arm.arm_tip(md / 1000.0) @ arm.wrist_in_tip)[:, :3]
    return round(float(arm.reach_m - np.linalg.norm(w - arm.shoulder, axis=1).max()) * 1000.0, 1)


def evaluate(md: np.ndarray, side: str, pole_m: float, offset: po.UgvOffset) -> dict:
    """One offset: the verdict, why, each joint's margin and the reach margin in the moved file."""
    r = po.shift_program(md, side, pole_m, offset)
    rep = r["report"]
    ok = not rep["lines_unsolved"]
    return dict(offset=[offset.dx_mm, offset.dy_mm, offset.yaw_deg], verdict=rep["verdict"], reasons=rep["reasons"],
                unsolved=rep["lines_unsolved"], margins=joint_margins(r["md"], side) if ok else None,
                reach_mm=reach_margin_mm(r["md"], side, pole_m) if ok else None, step_deg=rep["moved"]["step_deg"])


def _search(job) -> dict:
    md, side, pole_m, name = job
    unit, ladder, res, units = DIRECTIONS[name]
    tried: dict = {}

    def at(s: float) -> dict:
        s = round(s, 4)
        if s not in tried:
            tried[s] = evaluate(md, side, pole_m, po.UgvOffset(*(s * u for u in unit)))
        return tried[s]

    def bound(ok) -> dict:
        """The largest magnitude passing ``ok`` before the first one failing it, to ``res``."""
        lo, hi = 0.0, None
        for s in ladder:
            if ok(at(s)):
                lo = s
            else:
                hi = s
                break
        if hi is None:
            return dict(max=lo, beyond_ladder=True, first_fail=None)
        while hi - lo > res:
            mid = (lo + hi) / 2.0
            if ok(at(mid)):
                lo = mid
            else:
                hi = mid
        return dict(max=round(lo, 3), beyond_ladder=False, first_fail=dict(at=round(hi, 3), **at(hi)))

    path = bound(lambda e: e["verdict"] != "CANNOT")
    timed = bound(lambda e: e["verdict"] == "FOLLOWS")
    curve = [dict(at=s, verdict=e["verdict"], margins=e["margins"], reach_mm=e["reach_mm"]) for s, e in sorted(tried.items())]
    return dict(direction=name, unit=units, path=path, as_timed=timed, curve=curve)


def offset_limits(md: np.ndarray, side: str, pole_m: float, directions=None, workers: int = 1) -> dict:
    """The limits along each direction (see the module), and the taught file's own joint margins."""
    names = list(directions or DIRECTIONS)
    jobs = [(md, side, pole_m, n) for n in names]
    if workers > 1:
        with ProcessPoolExecutor(max_workers=min(workers, len(jobs))) as ex:
            found = list(ex.map(_search, jobs))
    else:
        found = [_search(j) for j in jobs]
    return dict(side=side, pole_mm=round(pole_m * 1000.0, 1), lines=len(md), taught_margins=joint_margins(md, side),
                taught_reach_mm=reach_margin_mm(md, side, pole_m),
                directions={f["direction"]: f for f in found})


def cause(first_fail: dict | None) -> str:
    """What stopped the Program at the first offset past the boundary, in a few words."""
    if not first_fail:
        return "nothing up to the end of the steps tried"
    r = (first_fail.get("reasons") or [first_fail["verdict"]])[0]
    m = re.search(r"past reach \(the arm straight: J4 at 0\) from ([\d.]+) s", r)
    if m:
        return f"past the arm's reach (the arm straight) from {m.group(1)} s"
    m = re.search(r"a joint at its limit from ([\d.]+) s", r)
    if m:
        return f"a joint at its limit from {m.group(1)} s"
    m = re.search(r"(J\d) comes ([\d.]+) deg from its limit", r)
    if m:
        return f"{m.group(1)} at its limit ({m.group(2)} deg left)"
    m = re.search(r"a step of ([\d.]+) deg", r)
    if m:
        return f"the arm's shape jumps ({m.group(1)} deg in one line)"
    m = re.search(r"no arm pose near the taught one: ([^,]+?) from ([\d.]+) s", r)
    if m:
        return f"{m.group(1)} from {m.group(2)} s"
    return r


# ─────────────────────────────────────────────────────────────── Monte Carlo over a set of cleaning Programs
# The user, 29 Nov 2026: "an approach similar to the montecarlo, using the actual cleaning files, and from it know what
# maximum offset we can be able to accommodate comfortably and that on application of the offset (X, Y, RZ) we can be
# able to get an executable plan on the real hardware". One UGV offset applies to every Program of the cubicle, so the
# same random offsets are applied to every file, and a sample counts for the SET only when every file passes.

#: (X and Y within +-mm, Rz within +-deg): uniform boxes, smallest first; the UGV link's gate is +-10 mm, +-1 deg
MC_LEVELS = [(1.0, 0.1), (2.5, 0.25), (5.0, 0.5), (10.0, 1.0), (20.0, 2.0), (30.0, 3.0)]
COMFORT_JOINT_DEG, COMFORT_REACH_MM = 5.0, 10.0


def mc_offsets(levels, samples: int, seed: int) -> list:
    """[[UgvOffset, ...] a level]: uniform in each level's box, the same for every file."""
    rng = np.random.default_rng(seed)
    return [[po.UgvOffset(float(rng.uniform(-r, r)), float(rng.uniform(-r, r)), float(rng.uniform(-t, t)))
             for _ in range(samples)] for r, t in levels]


def _mc_file(job) -> dict:
    name, side, pole_m, md, levels, offsets = job
    taught_m = min(joint_margins(md, side))
    taught_r = reach_margin_mm(md, side, pole_m)
    need_m, need_r = min(COMFORT_JOINT_DEG, taught_m), min(COMFORT_REACH_MM, taught_r)
    out = []
    for (r, t), offs in zip(levels, offsets):
        rows = []
        for o in offs:
            e = evaluate(md, side, pole_m, o)
            executable = e["verdict"] == "FOLLOWS"
            comfortable = executable and min(e["margins"]) >= need_m - 0.01 and e["reach_mm"] >= need_r - 0.01
            rows.append(dict(offset=e["offset"], verdict=e["verdict"], executable=executable, comfortable=comfortable,
                             joint_margin=min(e["margins"]) if e["margins"] else None, reach_mm=e["reach_mm"],
                             cause=cause(dict(e)) if e["verdict"] != "FOLLOWS" else ""))
        out.append(dict(level=[r, t], rows=rows))
        if not any(x["verdict"] != "CANNOT" for x in rows):     # nothing passed here: larger boxes are not tried
            break
    return dict(file=name, side=side, pole_mm=round(pole_m * 1000.0, 1), lines=len(md), taught_joint_margin=taught_m,
                taught_reach_mm=taught_r, levels=out)


def monte_carlo(files: list, levels=None, samples: int = 30, seed: int = 20261129, workers: int = 1) -> dict:
    """``files``: [(name, side, pole_m, md)]. Per level: how many samples every file passes (executable / comfortable),
    and each file's own share and its first causes."""
    levels = list(levels or MC_LEVELS)
    offsets = mc_offsets(levels, samples, seed)
    jobs = [(n, s, p, md, levels, offsets) for n, s, p, md in files]
    if workers > 1:
        with ProcessPoolExecutor(max_workers=min(workers, len(jobs))) as ex:
            per_file = list(ex.map(_mc_file, jobs))
    else:
        per_file = [_mc_file(j) for j in jobs]
    summary = []
    for k, (r, t) in enumerate(levels):
        tried = [f for f in per_file if k < len(f["levels"])]
        rows_by_file = {f["file"]: (f["levels"][k]["rows"] if k < len(f["levels"]) else None) for f in per_file}
        def set_share(key):
            ok = 0
            for i in range(samples):
                if all(rows is not None and rows[i][key] for rows in rows_by_file.values()):
                    ok += 1
            return round(100.0 * ok / samples, 1)
        files_out = {}
        for f in per_file:
            rows = rows_by_file[f["file"]]
            if rows is None:
                files_out[f["file"]] = dict(executable=0.0, comfortable=0.0, note="not tried: nothing passed in a smaller box")
                continue
            causes = {}
            for x in rows:
                if x["cause"]:
                    key = re.sub(r"[\d.]+ s", "", x["cause"]).strip()
                    causes[key] = causes.get(key, 0) + 1
            jm = [x["joint_margin"] for x in rows if x["joint_margin"] is not None]
            files_out[f["file"]] = dict(executable=round(100.0 * sum(x["executable"] for x in rows) / samples, 1),
                                        comfortable=round(100.0 * sum(x["comfortable"] for x in rows) / samples, 1),
                                        path=round(100.0 * sum(x["verdict"] != "CANNOT" for x in rows) / samples, 1),
                                        worst_joint_margin=min(jm) if jm else None,
                                        causes=dict(sorted(causes.items(), key=lambda kv: -kv[1])[:3]))
        summary.append(dict(level=[r, t], set_executable=set_share("executable"), set_comfortable=set_share("comfortable"),
                            files=files_out, files_tried=len(tried)))
    return dict(samples=samples, seed=seed, levels=levels, summary=summary, per_file=per_file)
