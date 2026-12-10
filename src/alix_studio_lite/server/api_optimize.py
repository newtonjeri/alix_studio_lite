"""Optimization's routes (UI 2.32, 10 Dec; optimize.py): a stored program on each arm run together, each arm's feed and
the IMU recorded with it, and what the page draws from them.

    POST /api/optimize/run            {sides: {left|right: {program, pole_mm, hand, file_name, file_content}},
                                       pid, confirmed, imu_absent_ok}
    GET  /api/optimize/runs           the latest runs
    GET  /api/optimize/runs/<id>      a run's plots (optimize.session_data)
"""
from __future__ import annotations

import time
from pathlib import Path
from types import SimpleNamespace

from . import optimize
from .api_units import require_confirmed, require_robot_mode
from .api_v2 import session
from .app import route
from .jobs import UserError

ARMS = optimize.ARMS


def _logs_root(app) -> Path:
    return Path(app.log.root)


def _new_folder(app) -> tuple[str, Path]:
    """``<logs>/<day>/optimize/<HHMMSS>/``, a second later when that one is taken (two runs in one second)."""
    t = time.time()
    for k in range(60):
        lt = time.localtime(t + k)
        day, hms = time.strftime("%Y-%m-%d", lt), time.strftime("%H%M%S", lt)
        folder = _logs_root(app) / day / "optimize" / hms
        if not folder.exists():
            folder.mkdir(parents=True)
            return f"{day}_{hms}", folder
    raise UserError("A new Optimization run's folder could not be made.")


def _plan_side(app, side: str, given: dict, pid_project) -> dict:
    """One arm's part of a run, checked before anything moves: its program (a number or the name the controller lists),
    the pole and hand it runs with (as Advanced's Run Stored finds them: Lite's record of sending it, the ones linked to
    it, or the ones stated here), and the file to compare with it, read through ALIX's upload parser."""
    from . import api_advanced

    S = side.upper()
    try:
        pid = api_advanced._program_of(app, side, given.get("program"))
    except UserError as exc:
        raise UserError(f"{S}: {exc}", exc.hint) from None
    stated = api_advanced._stated_stage(given)
    linked = api_advanced._linked_stage(app, side, pid, pid_project)
    own = app.robot.stored_stage(side, pid)
    if own is not None and not (linked and linked[2]):
        linked = None                                # Lite's record of sending it, unless its Pole row set its pole since
    stage = linked[0] if linked is not None else own or stated
    if stage is None:
        raise UserError(f"{S}: Lite does not know the pole height and hand pose program {pid} runs with (Lite did not "
                        "send it, or the slot holds another program since).",
                        "State the pole and hand it was taught with.", code=f"stage_{side}")
    file = None
    if given.get("file_content"):
        name, md = api_advanced._track_of(given.get("file_name"), given.get("file_content"))
        file = (optimize.safe_name(name), md)
    held = next((p for p in app.robot.programs(side) if int(p["id"]) == pid), {})
    return dict(side=side, pid=pid, stated=stated, stage=stage, file=file, name=held.get("name"))


@route("POST", "/api/optimize/run")
def post_run(app, q, body, m):
    """RUN BOTH on the Optimization page: each arm's program from its slot, both started together (Run Stored's own
    route, one job an arm), each arm's feed recorded every 20 ms from just before they start to just after both end
    (robot_real.keep_s2_feed, as S2 records it) and the IMU beside them (imu_record: real controllers only); then the
    plots made from them (optimize.session_data). The run's files are kept in ``<logs>/<day>/optimize/<HHMMSS>/``."""
    from . import api_advanced, imu_record, workflow
    from .staging import describe

    session(app)
    mode = require_robot_mode(app)
    given = body.get("sides") or {}
    sides = [s for s in ARMS if s in given]
    if not sides:
        raise UserError("Choose a program for the LEFT arm, the RIGHT arm or both.")
    plans = {s: _plan_side(app, s, given[s] or {}, body.get("pid")) for s in sides}
    for s in sides:
        app.robot.require_motion(s)
    real = workflow.real_controllers(app.robot, sides)
    if real and not body.get("imu_absent_ok"):
        why = imu_record.missing()
        if why:
            raise UserError(f"The IMU would not be recorded with this run: {why}.",
                            "Connect the IMU's USB cable to this computer and run again, or run without it.", code="imu")
    require_confirmed(app, body, "Running " + " and ".join(f"{s.upper()} program {plans[s]['pid']}" for s in sides))

    run_id, folder = _new_folder(app)
    meta = dict(id=run_id, state="running", mode=mode, started=time.time(), started_local=time.strftime("%Y-%m-%d %H:%M:%S"),
                imu=None, imu_note=None, sides={})
    for s, p in plans.items():
        fname = None
        if p["file"] is not None:
            from ..motion import track

            fname = f"{s.upper()}_{p['file'][0]}"
            track.write_md(folder / fname, p["file"][1])
        meta["sides"][s] = dict(program_id=p["pid"], program_name=p["name"], file=fname, stage=p["stage"].as_dict(),
                                stage_text=describe(p["stage"]), job=None, state=None, error=None)
    optimize.write_meta(folder, meta)
    title = "Optimization: " + " + ".join(f"{s.upper()} program {plans[s]['pid']}" for s in sides)

    from .app import REQUEST

    headers = {"X-Lite-Token": getattr(REQUEST, "headers", {}).get("X-Lite-Token")}

    def work(job):
        REQUEST.headers = headers                         # the arms' runs below check the operator's session
        reals = {s: app.robot._real(s) for s in sides}
        rec = None
        runs: dict[str, str] = {}
        try:
            for s in sides:                                # each arm's feed, on before its program starts
                if reals[s] is None:
                    continue
                try:
                    kept = reals[s].keep_s2_feed(folder / f"{s.upper()}.frames.jsonl")
                except Exception as exc:                   # noqa: BLE001 - a recording, never in the run's way
                    kept = None
                    job.log(f"{s.upper()}: its feed could not be turned on ({exc}).", "warn")
                if kept is None:
                    job.log(f"{s.upper()}: its feed is not recorded (see the hardware log).", "warn")
            if real:
                rec = imu_record.start(folder, "optimize", job.log)
                meta["imu"] = str(Path(rec.folder).relative_to(folder)) if rec is not None else None
                if rec is None:
                    meta["imu_note"] = "The IMU was not recorded with this run (not detected when it started)."
            else:
                meta["imu_note"] = ("The IMU is recorded with the real arms only (this run: "
                                    + ("the stand-in" if all(r is None for r in reals.values()) else "emulated arms") + ").")
            meta["started_mono"] = time.monotonic()
            optimize.write_meta(folder, meta)
            for s in sides:                                # both started at once, each with Run Stored's own route
                p = plans[s]
                one = {"program": p["pid"], "pid": body.get("pid"), "confirmed": True,
                       **({"pole_mm": p["stated"].pole_mm, "hand": list(p["stated"].hand)} if p["stated"] else {})}
                try:
                    v = api_advanced.post_run_stored(app, {}, one, SimpleNamespace(group=lambda _i, s=s: s))
                except UserError as exc:
                    for other in runs.values():            # the arm already started stops with it
                        j = app.jobs.get(other)
                        if j is not None:
                            j.cancel(f"{s.upper()} could not start: {exc}")
                    raise UserError(f"{s.upper()} did not start: {exc}", exc.hint) from None
                runs[s] = v["id"]
                meta["sides"][s]["job"] = v["id"]
            optimize.write_meta(folder, meta)
            while True:
                jobs = {s: app.jobs.get(j) for s, j in runs.items()}
                left = [s for s, j in jobs.items() if j is not None and j.state == "running"]
                if not left:
                    break
                job.progress(" // ".join(f"{s.upper()}: {j.stage}" for s, j in jobs.items() if j is not None),
                             len(runs) - len(left), len(runs))
                try:
                    job.sleep(0.3)
                except Exception:                          # STOP: the arms' own jobs are stopped by it too
                    for j in jobs.values():
                        if j is not None and j.state == "running":
                            j.cancel()
                    raise
        finally:
            for s in sides:
                if reals[s] is None:
                    continue
                fed = reals[s].drop_s2_feed()
                if fed:
                    job.log(f"{s.upper()}: its feed, {fed['frames']} frame(s) every {fed['cycle_ms']} ms.",
                            "info" if fed["frames"] else "warn")
            if rec is not None:
                rec.stop()
            failed = []
            for s, jid in runs.items():
                j = app.jobs.get(jid)
                meta["sides"][s].update(state=j.state if j else "unknown", error=j.error if j else None)
                if not j or j.state != "done":
                    failed.append(f"{s.upper()}: {(j.error if j else None) or 'did not finish'}")
            meta["ended"] = time.time()
            meta["state"] = "failed" if failed or len(runs) < len(sides) else "done"
            optimize.write_meta(folder, meta)
        job.progress("Working out the contact force and the IMU's rates (about half a minute)", 0, 0)
        try:
            optimize.session_data(folder, fresh=True)
        except Exception as exc:                           # noqa: BLE001 - the page makes them again when opened
            job.log(f"The plots could not be made yet ({exc}).", "warn")
        if failed:
            raise UserError("Optimization run did not finish: " + "; ".join(failed), "The recording up to the stop is kept.")
        return {"run": run_id}

    job = app.jobs.start("optimize", title, work)
    return dict(job.view(), run=run_id)


@route("GET", "/api/optimize/runs")
def get_runs(app, q, body, m):
    session(app)
    return {"runs": optimize.list_runs(_logs_root(app))}


@route("GET", r"/api/optimize/runs/(\d{4}-\d{2}-\d{2}_\d{6})")
def get_run(app, q, body, m):
    session(app)
    return optimize.session_data(optimize.run_folder(_logs_root(app), m.group(1)))


@route("POST", r"/api/optimize/runs/(\d{4}-\d{2}-\d{2}_\d{6})/edit")
def post_edit(app, q, body, m):
    """Phase 2: ``{side, regions: [{t0, t1 | line0, line1, trim, smooth_window, scale_pct}], name}``: the run's .txt for
    that arm with the regions chosen on the IMU plot edited (optimize.edit_file); kept in the run's folder, and returned
    with its text (Save to PC) and a preview. Upload it with Advanced's own route (programs/upload)."""
    session(app)
    side = str(body.get("side") or "")
    if side not in ARMS:
        raise UserError("Choose the LEFT or the RIGHT arm.")
    regions = body.get("regions") or []
    if not isinstance(regions, list) or not all(isinstance(r, dict) for r in regions):
        raise UserError("Choose a region on the IMU plot first.")
    try:
        return optimize.edit_file(optimize.run_folder(_logs_root(app), m.group(1)), side, regions, body.get("name"))
    except (KeyError, TypeError, ValueError) as exc:
        raise UserError(f"The regions could not be read ({exc}).") from None
