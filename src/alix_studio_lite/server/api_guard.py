"""Teach Guard's routes (the page at /guard/, motion/teach_guard: the user, 11 Dec 2026): the arm's joints now with
each joint's colour and the +-30 mm / +-1 deg offset room of the pose, drag teaching started and stopped from the page
(the recording kept in Lite's data folder, ``teach_guard/<arm>/``), and the whole file checked the same way.

With a linked arm the joints are its controller's readings; the stand-in robot has none, so it replays one of that
arm's recordings as if it were dragged (a practice run: nothing moves, nothing is sent).
"""
from __future__ import annotations

import json
import re
import shutil
import threading
import time
from pathlib import Path

from . import staging, workers
from .api_units import require_confirmed, require_robot_mode
from .api_v2 import session
from .app import route
from .jobs import UserError

SIDES = ("left", "right")
LIVE_TIMEOUT_S = 8.0
COUNTDOWN_S = 3.0

_lock = threading.Lock()
_state: dict = {}            # side -> {"replay": {...} | None, "seen": [min[], max[]] | None, "last": live result}


def _side(value) -> str:
    side = str(value or "").lower()
    if side not in SIDES:
        raise UserError("Choose the LEFT or RIGHT arm.")
    return side


def _dir(app, side: str) -> Path:
    d = Path(app.data_dir) / "teach_guard" / side
    d.mkdir(parents=True, exist_ok=True)
    return d


def _file(app, side: str, name) -> Path:
    name = Path(str(name or "")).name
    p = _dir(app, side) / name
    if not name.endswith(".txt") or not p.is_file():
        raise UserError(f"There is no recording “{name}” for the {side.upper()} arm.")
    return p


def _st(side: str) -> dict:
    return _state.setdefault(side, {"replay": None, "seen": None})


def _stand_in_take(app, side: str) -> dict:
    from .library import standin_take

    return standin_take(side)


def _readings(app, side: str) -> dict:
    """The arm's joints, pole and hand now: a linked arm's controller, else the stand-in's replay (or its first line)."""
    link = app.robot.links.get(side)
    if link is not None:
        fb = link.view()["feedback"]
        j = fb.get("joints_deg")
        return dict(source="arm", joints=list(j[:7]) if j and len(j) >= 7 else None, pole_mm=fb.get("pole_mm"),
                    hand=fb.get("hand"), stale=bool(fb.get("stale")))
    from ..motion import track

    st = _st(side)
    rp = st.get("replay")
    if rp is None:
        take = _stand_in_take(app, side)
        if st.get("first", (None,))[0] != take["path"]:
            st["first"] = (take["path"], (track.read_md(take["path"])[0] / 1000.0).tolist())
        return dict(source="stand-in", joints=st["first"][1], pole_mm=take["stage"]["pole_mm"],
                    hand=take["stage"]["hand"], stale=False, take=take["name"])
    k = min(int((time.monotonic() - rp["t0"]) / 0.005), len(rp["md"]) - 1)
    return dict(source="stand-in replay", joints=(rp["md"][k] / 1000.0).tolist(), pole_mm=rp["pole_mm"],
                hand=rp["hand"], stale=False, take=rp["name"], replay_s=round(k * 0.005, 1),
                replay_total_s=round((len(rp["md"]) - 1) * 0.005, 1))


@route("GET", "/api/guard/live")
def get_live(app, q, body, m):
    """The arm now: its joints, each one's colour, the pose's offset room, and the range of each joint while teaching."""
    session(app)
    side = _side((q.get("side") or [""])[0])
    a = app.robot.arm(side)
    r = _readings(app, side)
    out = dict(side=side, mode=app.ui["mode"], connected=a.connected, teaching=bool(a.teaching or _st(side).get("replay")),
               teach_s=a.view().get("teach_s"), estop=a.estop, **r)
    if r["joints"] is None or r["pole_mm"] is None:
        out.update(level="unknown", words=["No joint reading from the controller yet."])
        return out
    from ..motion import teach_guard

    try:
        reset = _st(side).pop("reset", False)            # START: the offsets are followed from this pose on
        mm, deg = _need(q)
        res = workers.pool("guard").submit(teach_guard.live_safe, side, float(r["pole_mm"]), r["joints"], reset, mm, deg) \
            .result(timeout=LIVE_TIMEOUT_S)
    except Exception as exc:                                    # noqa: BLE001 - the page keeps polling
        res = dict(level="unknown", error=str(exc) or "the check did not answer in time")
    out.update(res)
    st = _st(side)
    with _lock:
        if out["teaching"]:
            j = r["joints"]
            if st.get("seen") is None:
                st["seen"] = [list(j), list(j)]
            else:
                st["seen"] = [[min(x, y) for x, y in zip(st["seen"][0], j)], [max(x, y) for x, y in zip(st["seen"][1], j)]]
        out["seen"] = st.get("seen")
    if out.get("replay_s") is not None and out["replay_s"] >= out["replay_total_s"]:
        out["replay_done"] = True
    return out


@route("POST", "/api/guard/teach/start")
def post_teach_start(app, q, body, m):
    """Drag teaching on the arm as it stands now (its pole and hand read back are the recording's stage), after a
    countdown; the stand-in replays one of that arm's recordings instead (nothing moves)."""
    session(app)
    side = _side(body.get("side"))
    st = _st(side)
    with _lock:
        st["seen"] = None
        st["reset"] = True
    if side not in app.robot.links:
        from ..motion import track

        take = _stand_in_take(app, side)
        with _lock:
            st["replay"] = dict(md=track.read_md(take["path"]), t0=time.monotonic() + COUNTDOWN_S, name=take["name"],
                                pole_mm=take["stage"]["pole_mm"], hand=take["stage"]["hand"], path=take["path"])
        return dict(practice=True, countdown_s=COUNTDOWN_S, take=take["name"],
                    text=f"Stand-in robot: replaying {take['name']} as if it were dragged (nothing moves).")
    mode = require_robot_mode(app)
    require_confirmed(app, body, "Drag teaching")
    pole_mm, hand = app.robot._measured(side)
    if pole_mm is None or hand is None:
        raise UserError(f"The {side.upper()} controller has not read the pole and the hand yet.", "Wait a moment and try again.")
    stage = staging.make_stage(pole_mm, hand, "read back from the arm at Teach Guard's START")
    job = app.robot.teach_countdown(side, stage, COUNTDOWN_S, mode=mode)
    return dict(practice=False, countdown_s=COUNTDOWN_S, job=job.view(), stage=stage.as_dict())


def _clean_name(name, side: str) -> str:
    base = re.sub(r"[^A-Za-z0-9_.\-]+", "_", Path(str(name or "")).stem).strip("._") or f"{side}_guard"
    return f"{time.strftime('%Y%m%d_%H%M%S')}_{base[:40]}.txt"


@route("POST", "/api/guard/teach/stop")
def post_teach_stop(app, q, body, m):
    """STOP DRAG: the recording kept in teach_guard/<arm>/ with its pole and hand, then checked (as /api/guard/check)."""
    session(app)
    side = _side(body.get("side"))
    st = _st(side)
    path = _dir(app, side) / _clean_name(body.get("name"), side)
    rp = st.get("replay")
    if rp is not None:
        with _lock:
            st["replay"] = None
        if time.monotonic() < rp["t0"]:
            raise UserError("Teaching had not started yet: nothing was recorded.")
        from ..motion import track

        k = min(int((time.monotonic() - rp["t0"]) / 0.005), len(rp["md"]) - 1)
        if k < 200:
            raise UserError("Less than a second was taught: nothing was kept.")
        track.write_md(path, rp["md"][: k + 1])
        meta = dict(side=side, pole_mm=rp["pole_mm"], hand=list(rp["hand"]), source=f"stand-in replay of {rp['name']}",
                    seconds=round(k * 0.005, 1))
    else:
        out = app.robot.teach_stop(side, save_to=path)
        if out["file"] is None:
            raise UserError("The controller did not save a recording.")
        if Path(out["file"]) != path:
            shutil.copyfile(out["file"], path)
        stg = out["stage"].as_dict()
        meta = dict(side=side, pole_mm=stg["pole_mm"], hand=stg["hand"], source="drag-taught", points=out.get("points"),
                    seconds=round(out["seconds"], 1))
    meta.update(name=path.name, taught_at=time.strftime("%Y-%m-%d %H:%M:%S"))
    path.with_suffix(".json").write_text(json.dumps(meta, indent=1))
    app.log.activity(f"Teach Guard: {side.upper()} recording {path.name} kept ({meta['seconds']} s)", detail=meta)
    _start_check(app, side, path, meta["pole_mm"], _settings(body))
    return dict(saved=path.name, meta=meta)


@route("POST", "/api/guard/teach/cancel")
def post_teach_cancel(app, q, body, m):
    session(app)
    side = _side(body.get("side"))
    st = _st(side)
    if st.get("replay") is not None:
        with _lock:
            st["replay"] = None
        return dict(cancelled=True)
    app.robot.teach_cancel(side)
    return dict(cancelled=True)


def _check_path(path: Path) -> Path:
    return path.with_suffix(".check.json")


def _num(v, lo: float, hi: float, what: str) -> float:
    try:
        v = float(v)
    except (TypeError, ValueError):
        raise UserError(f"{what} is a number.") from None
    if not lo < v <= hi:
        raise UserError(f"{what} is more than {lo:g} and at most {hi:g}.")
    return v


def _need(q) -> tuple[float, float]:
    """The offset the live view checks (``mm``, ``deg`` in the query; else +-30 mm, +-1 deg)."""
    from ..motion import teach_guard

    mm, deg = (q.get("mm") or [None])[0], (q.get("deg") or [None])[0]
    return (_num(mm, 0, 200, "The offset (mm)") if mm else teach_guard.OFFSET_MM,
            _num(deg, 0, 20, "The turn (deg)") if deg else teach_guard.TILT_DEG)


def _settings(body) -> dict:
    """What the check tests: the required offset and turn (the verdict) and the other amounts for the grid."""
    from ..motion import teach_guard

    def many(v, hi):
        vals = v if isinstance(v, list) else re.split(r"[,\s;]+", str(v or ""))
        return [_num(x, 0, hi, "Each amount") for x in vals if str(x).strip()][:12]

    return dict(need_mm=_num(body.get("need_mm") or teach_guard.OFFSET_MM, 0, 200, "The required offset (mm)"),
                need_deg=_num(body.get("need_deg") or teach_guard.TILT_DEG, 0, 20, "The required turn (deg)"),
                test_mm=many(body.get("test_mm"), 200), test_deg=many(body.get("test_deg"), 20))


def _start_check(app, side: str, path: Path, pole_mm: float, settings: dict | None = None) -> None:
    from ..motion import teach_guard

    out = _check_path(path)
    out.write_text(json.dumps(dict(state="running", done=0, total=len(teach_guard.OFFSETS), text="starting")))
    workers.pool("guard_check").submit(teach_guard.check_to_file, str(path), side, float(pole_mm), str(out), settings)


@route("POST", "/api/guard/check")
def post_check(app, q, body, m):
    """Check a kept recording again (or a .txt from this computer, ``content`` with ``pole_mm``, kept first)."""
    session(app)
    side = _side(body.get("side"))
    if body.get("content"):
        from .api_advanced import _track_of
        from ..motion import track

        try:
            pole_mm = float(body.get("pole_mm"))
        except (TypeError, ValueError):
            raise UserError("Say the pole height (mm) the file was taught at.") from None
        name, md = _track_of(body.get("name"), body.get("content"))
        path = _dir(app, side) / _clean_name(name, side)
        track.write_md(path, md)
        path.with_suffix(".json").write_text(json.dumps(dict(
            side=side, pole_mm=pole_mm, hand=body.get("hand"), source=f"loaded from {name}", name=path.name,
            seconds=round((len(md) - 1) * 0.005, 1), taught_at=time.strftime("%Y-%m-%d %H:%M:%S")), indent=1))
    else:
        path = _file(app, side, body.get("file"))
    meta = json.loads(path.with_suffix(".json").read_text())
    _start_check(app, side, path, meta["pole_mm"], _settings(body))
    return dict(file=path.name)


@route("GET", "/api/guard/check")
def get_check(app, q, body, m):
    session(app)
    side = _side((q.get("side") or [""])[0])
    path = _file(app, side, (q.get("file") or [""])[0])
    c = _check_path(path)
    return json.loads(c.read_text()) if c.is_file() else dict(state="none")


@route("GET", "/api/guard/files")
def get_files(app, q, body, m):
    """The arm's kept recordings, newest first, with their check's verdict."""
    session(app)
    side = _side((q.get("side") or [""])[0])
    out = []
    for p in sorted(_dir(app, side).glob("*.txt"), reverse=True):
        try:
            meta = json.loads(p.with_suffix(".json").read_text())
        except (OSError, ValueError):
            meta = dict(name=p.name)
        c = _check_path(p)
        chk = {}
        if c.is_file():
            try:
                chk = json.loads(c.read_text())
            except ValueError:
                chk = {}
        out.append(dict(meta, name=p.name, check=chk.get("state"), verdict=chk.get("verdict")))
    return dict(side=side, files=out, folder=str(_dir(app, side)))


@route("GET", "/api/guard/file")
def get_file(app, q, body, m):
    """A kept recording's text, pole and hand (the page sends it to a program slot through Advanced's upload)."""
    session(app)
    side = _side((q.get("side") or [""])[0])
    path = _file(app, side, (q.get("file") or [""])[0])
    meta = json.loads(path.with_suffix(".json").read_text())
    return dict(name=path.name, content=path.read_text(), pole_mm=meta.get("pole_mm"), hand=meta.get("hand"))
