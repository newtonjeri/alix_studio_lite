"""Optimization's routes (UI 2.32, 10 Dec; optimize.py): a stored program on each arm run together, each arm's feed and
the IMU recorded with it, and what the page draws from them.

    POST /api/optimize/run            {sides: {left|right: {program, pole_mm, hand, file_name, file_content}
                                                      | {programs: [{program, pole_mm, hand, file_name, file_content}, …]}},
                                       section, pid, confirmed, imu_absent_ok}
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


def _items(given: dict) -> list[dict]:
    """One arm's programs, in their order: ``{programs: [...]}`` (UI 2.33, the user, 11 Dec: a section's programs, one
    after another on each arm), or the one ``{program, ...}`` given as before."""
    items = given.get("programs")
    if items is None:
        return [given]
    if not isinstance(items, list) or not all(isinstance(x, dict) for x in items):
        raise UserError("The programs to run could not be read.")
    return items


def _sent_file(app, side: str, pid: int):
    """(name, md) of the file Lite sent as program ``pid`` (robot_standin.upload keeps its path), or None."""
    from ..motion import track

    rec = (getattr(app.robot.arm(side), "programs", None) or {}).get(int(pid)) or {}
    path = Path(rec["path"]) if rec.get("path") else None
    if path is None or not path.is_file():
        return None
    try:
        return optimize.safe_name(f"{rec.get('name') or path.stem}.txt"), track.read_md(path)
    except Exception:                                     # noqa: BLE001 - a picture only: the run goes on without it
        return None


def _plan_side(app, side: str, given: dict, pid_project, k: int | None = None) -> dict:
    """One arm's part of a run, checked before anything moves: its program (a number or the name the controller lists),
    the pole and hand it runs with (as Advanced's Run Stored finds them: Lite's record of sending it, the ones linked to
    it, or the ones stated here), and the file to compare with it, read through ALIX's upload parser."""
    from . import api_advanced

    S = side.upper() + ("" if k is None else f" program {k + 1}")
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
                        "State the pole and hand it was taught with.", code=f"stage_{side}" + ("" if k is None else f"_{k}"))
    file = None
    if given.get("file_content"):
        name, md = api_advanced._track_of(given.get("file_name"), given.get("file_content"))
        file = (optimize.safe_name(name), md)
    elif own is not None:                                 # a program Lite sent, still in its slot: the copy Lite kept of
        file = _sent_file(app, side, pid)                 # the very file it sent (11 Dec: no .txt to give again)
    held = next((p for p in app.robot.programs(side) if int(p["id"]) == pid), {})
    return dict(side=side, pid=pid, stated=stated, stage=stage, file=file, name=held.get("name"))


SYNC_HOLD_S = 180.0      #: the most the synced start waits for both arms to be staged and at their first points


def _first_row(app, side: str, p: dict):
    """The first line of an arm's program (millidegrees): from its file, else Lite's record of sending it."""
    if p["file"] is not None and len(p["file"][1]):
        return [int(round(float(v))) for v in p["file"][1][0][:7]]
    row = (app.robot.arm(side).programs.get(p["pid"]) or {}).get("first_row")
    return list(row) if row else None


def _lines_of(app, side: str, p: dict) -> int:
    if p["file"] is not None:
        return int(len(p["file"][1]))
    return int((app.robot.arm(side).programs.get(p["pid"]) or {}).get("lines") or 0)


def _synced_ready(app, job, plans, sides, mode, runs, stop_all) -> set:
    """The synced start (the user, 12 Dec: "both trajectory file not start at same time"): each arm's pole and hand
    staged and the arm moved to its first program's first point, both at once; RUN waits until both are there, so the
    programs then begin to play together (only their files' reading differs, together_delays). An arm whose first
    point is not known is left to the controller's own move (said). The arms that were made ready."""
    jobs = {}
    for s in sides:
        p = plans[s][0]
        row = _first_row(app, s, p)
        if row is None:
            job.log(f"{s.upper()}: program {p['pid']}'s first point is not known (no file): the controller moves it there "
                    "itself, so it may start later than the other arm.", "warn")
            continue
        j = app.robot.move_to(s, f"the start of program {p['pid']}", f"{s.upper()} to the start of program {p['pid']}",
                              stage=p["stage"], mode=mode, target_millideg=row)
        jobs[s] = runs[s] = j.id
    t0 = time.monotonic()
    while True:
        js = {s: app.jobs.get(i) for s, i in jobs.items()}
        bad = [s for s, j in js.items() if j is None or j.state not in ("running", "done")]
        if bad:
            s = bad[0]
            why = (js[s].error if js[s] else None) or "it did not finish"
            stop_all(f"{s.upper()} did not reach its start")
            raise UserError(f"{s.upper()} did not reach the start of program {plans[s][0]['pid']}: {why}",
                            "Nothing was played. Check the arm, then run again.")
        if all(j.state == "done" for j in js.values()):
            break
        if time.monotonic() - t0 > SYNC_HOLD_S:
            stop_all("the arms did not reach their starts in time")
            raise UserError(f"The arms did not reach their starts within {SYNC_HOLD_S:.0f} s.", "Nothing was played.")
        job.progress("Synced start: " + " // ".join(f"{s.upper()} {'at its start' if j.state == 'done' else (j.stage or 'moving')}"
                                                     for s, j in js.items()), 0, 0)
        try:
            job.sleep(0.2)
        except Exception:
            stop_all("STOP")
            raise
    for s in jobs:
        runs.pop(s, None)
    if jobs:
        job.log("Synced start: " + " and ".join(f"{s.upper()}" for s in jobs) + " staged and at their first points; "
                "both programs are let go together now.")
    return set(jobs)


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
    lists = {s: _items(given[s] or {}) for s in sides}
    for s in sides:
        if not lists[s]:
            raise UserError(f"{s.upper()}: choose a program to run, or leave the arm out.")
    many = any(len(v) > 1 for v in lists.values())
    plans = {s: [_plan_side(app, s, it, body.get("pid"), k if many else None) for k, it in enumerate(lists[s])]
             for s in sides}                       # every program checked before anything moves
    for s in sides:
        app.robot.require_motion(s)
    real = workflow.real_controllers(app.robot, sides)
    if real and not body.get("imu_absent_ok"):
        why = imu_record.missing()
        if why:
            raise UserError(f"The IMU would not be recorded with this run: {why}.",
                            "Connect the IMU's USB cable to this computer and run again, or run without it.", code="imu")
    names = {s: ", ".join(str(p["pid"]) for p in plans[s]) for s in sides}
    what = " and ".join(f"{s.upper()} program{'s' if len(plans[s]) > 1 else ''} {names[s]}" for s in sides)
    require_confirmed(app, body, "Running " + what)

    run_id, folder = _new_folder(app)
    section = str(body.get("section") or "").strip()[:60] or None
    meta = dict(id=run_id, state="running", mode=mode, started=time.time(), started_local=time.strftime("%Y-%m-%d %H:%M:%S"),
                imu=None, imu_note=None, section=section, sides={})
    from ..motion import track

    for s, ps in plans.items():
        rows = []
        for k, p in enumerate(ps):
            fname = None
            if p["file"] is not None:
                fname = f"{s.upper()}_{p['file'][0]}" if k == 0 else f"{s.upper()}_{k + 1}_{p['file'][0]}"
                track.write_md(folder / fname, p["file"][1])
            rows.append(dict(program_id=p["pid"], program_name=p["name"], file=fname, stage=p["stage"].as_dict(),
                             stage_text=describe(p["stage"]), job=None, state=None, error=None, t_start=None, t_end=None))
        meta["sides"][s] = dict(rows[0], programs=rows)   # the first program's keys as before (older pages, the runs list)
    optimize.write_meta(folder, meta)
    title = "Optimization: " + " + ".join(f"{s.upper()} program{'s' if len(plans[s]) > 1 else ''} {names[s]}" for s in sides)
    if section:
        title += f" ({section})"

    from .app import REQUEST

    headers = {"X-Lite-Token": getattr(REQUEST, "headers", {}).get("X-Lite-Token")}

    def start_one(s: str, k: int, staged: bool = False) -> str:
        """Program ``k`` of arm ``s`` from its slot, with Run Stored's own route: its pole and hand staged first; or,
        ``staged`` (the synced start), already staged and at its first point: only played."""
        p = plans[s][k]
        if staged:
            title_s = f"{s.upper()} program {p['pid']}" + (" in Hardware sim" if mode == "hwsim" else " on the real arm")
            v = app.robot.run_stored(s, p["pid"], title_s, mode=mode, stage=p["stage"], how="as planned for this run",
                                     row_set=True, staged=True).view()
        else:
            one = {"program": p["pid"], "pid": body.get("pid"), "confirmed": True,
                   **({"pole_mm": p["stated"].pole_mm, "hand": list(p["stated"].hand)} if p["stated"] else {})}
            v = api_advanced.post_run_stored(app, {}, one, SimpleNamespace(group=lambda _i, s=s: s))
        row = meta["sides"][s]["programs"][k]
        row.update(job=v["id"], t_start=time.monotonic(), state="running")
        if k == 0:
            meta["sides"][s].update(job=v["id"])
        return v["id"]

    def work(job):
        REQUEST.headers = headers                         # the arms' runs below check the operator's session
        reals = {s: app.robot._real(s) for s in sides}
        rec = None
        at = {s: 0 for s in sides}                         # the program each arm is on
        runs: dict[str, str] = {}                          # each arm's job now
        failed: list[str] = []

        def stop_all(why: str) -> None:
            for other in runs.values():
                j = app.jobs.get(other)
                if j is not None and j.state == "running":
                    j.cancel(why)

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
            ready = _synced_ready(app, job, plans, sides, mode, runs, stop_all)   # both staged, at their first points
            delays = workflow.together_delays({s: workflow.together_lead_s(_lines_of(app, s, plans[s][0])) for s in ready})
            meta["sync"] = dict(ready=sorted(ready), delays=delays)
            go = time.monotonic()
            for s in sorted(sides, key=lambda x: delays.get(x, 0.0)):   # the first programs let go together: the
                while (rest := go + delays.get(s, 0.0) - time.monotonic()) > 0:   # shorter file later by its load time
                    time.sleep(min(rest, 0.02))
                try:
                    runs[s] = start_one(s, 0, staged=s in ready)
                except UserError as exc:
                    stop_all(f"{s.upper()} could not start: {exc}")
                    raise UserError(f"{s.upper()} did not start: {exc}", exc.hint) from None
            optimize.write_meta(folder, meta)
            while True:                                    # then each arm on to its next program as its last one ends
                for s in list(runs):
                    j = app.jobs.get(runs[s])
                    if j is not None and j.state == "running":
                        continue
                    row = meta["sides"][s]["programs"][at[s]]
                    row.update(state=j.state if j else "unknown", error=j.error if j else None, t_end=time.monotonic())
                    del runs[s]
                    if not j or j.state != "done":
                        failed.append(f"{s.upper()} program {row['program_id']}: {(j.error if j else None) or 'did not finish'}")
                        stop_all(f"{s.upper()} program {row['program_id']} did not finish")
                        continue
                    if not failed and at[s] + 1 < len(plans[s]):
                        at[s] += 1
                        try:
                            runs[s] = start_one(s, at[s])
                        except UserError as exc:
                            failed.append(f"{s.upper()} program {plans[s][at[s]]['pid']} did not start: {exc}")
                            stop_all(f"{s.upper()} could not go on: {exc}")
                    optimize.write_meta(folder, meta)
                if not runs:
                    break
                total = sum(len(v) for v in plans.values())
                finished = sum(1 for s in sides for r in meta["sides"][s]["programs"] if r["t_end"] is not None)
                job.progress(" // ".join(f"{s.upper()} {at[s] + 1}/{len(plans[s])}: {j.stage}" for s, j in
                                         ((s, app.jobs.get(runs[s])) for s in runs) if j is not None), finished, total)
                try:
                    job.sleep(0.3)
                except Exception:                          # STOP: the arms' own jobs are stopped by it too
                    stop_all("STOP")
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
            for s in sides:
                rows = meta["sides"][s]["programs"]
                for r in rows:
                    if r["job"] and r["state"] == "running":
                        j = app.jobs.get(r["job"])
                        r.update(state=j.state if j else "unknown", error=j.error if j else None, t_end=time.monotonic())
                last = next((r for r in reversed(rows) if r["job"]), rows[0])
                meta["sides"][s].update(state=("done" if all(r["state"] == "done" for r in rows) else last["state"]),
                                        error=next((r["error"] for r in rows if r["error"]), None))
            meta["ended"] = time.time()
            meta["state"] = "done" if all(r["state"] == "done" for s in sides for r in meta["sides"][s]["programs"]) else "failed"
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
        idx = body.get("index")
        return optimize.edit_file(optimize.run_folder(_logs_root(app), m.group(1)), side, regions, body.get("name"),
                                  None if idx is None else int(idx))
    except (KeyError, TypeError, ValueError) as exc:
        raise UserError(f"The regions could not be read ({exc}).") from None
