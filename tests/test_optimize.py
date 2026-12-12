"""Optimization (UI 2.32, server/optimize.py, server/api_optimize.py): a stored program on each arm run together, their
feed and the IMU recorded with them, and the plots made from them (the file's joints, the contact force, the IMU)."""
from __future__ import annotations

import json
import shutil
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest

from alix_studio_lite import vendor_paths

ROOT = Path(__file__).resolve().parents[1]
LAB = ROOT / "Resources" / "Logs" / "2026-11-30"


@pytest.fixture(scope="module")
def lite(tmp_path_factory):
    vendor_paths.activate()
    from alix_studio_lite.server.app import LiteApp, make_server
    from alix_studio_lite.server.project import open_project

    data = tmp_path_factory.mktemp("lite-optimize")
    app = LiteApp(open_project(data, "commode_c"), data, projects_dir=data / "Projects", log_dir=data / "Logs")
    srv = make_server(app, 0)
    threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
    ctx = {"base": f"http://127.0.0.1:{srv.server_address[1]}", "app": app, "data": data}
    ctx["tok"] = call(ctx, "POST", "/api/auth/login", {"pin": "1234"})["token"]
    for side in ("left", "right"):
        assert call(ctx, "POST", f"/api/robots/{side}/connect", {})["connected"]
    assert call(ctx, "POST", "/api/robots/mode", {"mode": "hwsim"})["mode"] == "hwsim"
    yield ctx
    srv.shutdown()


def call(ctx, method, path, body=None):
    headers = {"Content-Type": "application/json", "X-Lite-Token": ctx.get("tok") or ""}
    r = urllib.request.Request(ctx["base"] + path, method=method, headers=headers,
                               data=None if body is None else json.dumps(body).encode())
    with urllib.request.urlopen(r, timeout=180) as resp:
        return json.loads(resp.read())


def wait(ctx, job, limit=180):
    t0 = time.time()
    while True:
        j = call(ctx, "GET", f"/api/jobs/{job['id']}")
        if j["state"] != "running":
            return j
        assert time.time() - t0 < limit, j
        time.sleep(0.1)


def content(start=0.0, n=120):
    from alix_studio_lite.motion import track

    t = np.linspace(0.0, 1.0, n)[:, None]
    md = np.round((np.array([[10, -40, 0, 80, 0, 40, 0]]) + start + 4.0 * np.sin(2 * np.pi * t)) * 1000).astype(np.int64)
    return track.track_bytes(md).decode()


def upload(ctx, side, pid, name, text):
    up = call(ctx, "POST", f"/api/robots/{side}/programs/upload",
              {"program_id": pid, "name": name, "content": text, "pole_mm": 120, "hand": "GRIP", "replace": True})
    assert up.get("unchanged") or wait(ctx, up)["state"] == "done", up


def test_both_arms_run_together_and_the_run_is_kept_with_its_files(lite):
    """On the stand-in: both programs run from their slots at once, the run's folder keeps what was run and the files
    given to compare, and the page's plots say plainly what the stand-in cannot record (no feed, no IMU)."""
    left, right = content(0.0), content(2.0, 160)
    upload(lite, "left", 31, "L_opt.txt", left)
    upload(lite, "right", 32, "R_opt.txt", right)
    out = call(lite, "POST", "/api/optimize/run", {"sides": {
        "left": {"program": 31, "file_name": "L_opt.txt", "file_content": left},
        "right": {"program": "32", "file_name": "R_opt.txt", "file_content": right}}})
    assert out["run"] and out["title"] == "Optimization: LEFT program 31 + RIGHT program 32"
    done = wait(lite, out)
    assert done["state"] == "done", done
    runs = call(lite, "GET", "/api/optimize/runs")["runs"]
    assert runs[0]["id"] == out["run"] and runs[0]["state"] == "done"
    assert runs[0]["sides"]["left"] == {"program_id": 31, "name": runs[0]["sides"]["left"]["name"], "file": "LEFT_L_opt.txt",
                                         "programs": [31]}
    d = call(lite, "GET", f"/api/optimize/runs/{out['run']}")
    assert set(d["arms"]) == {"left", "right"} and d["imu"] is None
    assert d["meta"]["sides"]["left"]["stage"]["pole_mm"] == 120 and d["meta"]["sides"]["left"]["state"] == "done"
    # the synced start (the user, 12 Dec): both arms staged and at their first points, then let go together, the
    # shorter file (LEFT, 120 lines) later by the difference in the files' reading
    sync = d["meta"]["sync"]
    assert sync["ready"] == ["left", "right"] and sync["delays"]["right"] == 0.0 and sync["delays"]["left"] > 0.0
    for side, n in (("left", 120), ("right", 160)):
        a = d["arms"][side]
        assert a["feed"] is None and a["force"] is None and a["match"] is None
        assert a["file"]["lines"] == n and a["file"]["placed"] is False and len(a["file"]["j1"]) == n
        assert any("no feed was recorded" in x for x in a["notes"])
    assert any("real arms only" in x and "stand-in" in x for x in d["notes"])

    # Phase 2: a region edited. By lines (the stand-in's file is not placed on the run's clock, so not by seconds)
    url = f"/api/optimize/runs/{out['run']}/edit"
    refused = call(lite, "POST", url, {"side": "left", "regions": [{"t0": 0.1, "t1": 0.3, "scale_pct": 200}]})
    assert "could not be placed on the run's clock" in refused["error"]
    e = call(lite, "POST", url, {"side": "left", "regions": [{"line0": 11, "line1": 60, "scale_pct": 200},
                                                            {"line0": 70, "line1": 110, "smooth_window": 9, "trim": True}]})
    from alix_studio_lite.motion import track

    assert e["name"] == "L_opt_optimized.txt" and e["lines_in"] == 120 and e["lines"] == 120 + 49
    assert e["regions"][0] == {"line0": 11, "line1": 60, "lines_in": 50, "lines_out": 99, "out0": 11, "out1": 109,
                               "done": ["scale 200 %"]}
    assert e["regions"][1]["done"][0].startswith("trim") and "smooth 9" in e["regions"][1]["done"]
    kept = (lite["data"] / "Logs").glob(f"*/optimize/{out['run'].split('_')[1]}/LEFT_L_opt_optimized.txt")
    assert len(list(kept)) == 1
    rows = [ln for ln in e["content"].splitlines() if ln.strip()]
    src = [ln for ln in left.splitlines() if ln.strip()]
    assert rows[:11] == src[:11] and rows[-10:] == src[-10:]                     # outside the regions: unchanged
    assert rows[108] == src[59]                                                  # a region's last line is kept exactly
    assert len(e["preview"]["after"]["t"]) == e["lines"]
    bad = call(lite, "POST", url, {"side": "left", "regions": [{"line0": 10, "line1": 50}, {"line0": 40, "line1": 80}]})
    assert "overlap" in bad["error"]


def test_a_program_whose_pole_and_hand_are_not_known_is_asked_for_before_anything_moves(lite):
    """A slot Lite knows nothing of: refused for that arm (code stage_<arm>), no run folder made; stated, it runs."""
    before = len(call(lite, "GET", "/api/optimize/runs")["runs"])
    up = call(lite, "POST", "/api/robots/right/programs/upload", {"program_id": 44, "name": "R_bare.txt",
                                                                 "content": content(1.0, 60), "confirmed": True})
    assert wait(lite, up)["state"] == "done"                     # sent with no pole or hand: nothing known of them
    body = call(lite, "POST", "/api/optimize/run", {"sides": {"right": {"program": 44}}})
    assert body["code"] == "stage_right" and body["error"].startswith("RIGHT: Lite does not know the pole height")
    assert len(call(lite, "GET", "/api/optimize/runs")["runs"]) == before
    out = call(lite, "POST", "/api/optimize/run", {"sides": {"right": {"program": 44, "pole_mm": 90, "hand": "OPEN"}}})
    assert wait(lite, out)["state"] == "done"
    d = call(lite, "GET", f"/api/optimize/runs/{out['run']}")
    assert list(d["arms"]) == ["right"] and d["meta"]["sides"]["right"]["stage"]["pole_mm"] == 90


def test_a_file_that_is_not_a_trajectory_is_refused_with_its_arm(lite):
    body = call(lite, "POST", "/api/optimize/run", {"sides": {"left": {"program": 31, "file_name": "notes.pdf",
                                                                        "file_content": "hello\n"}}})
    assert "notes.pdf is not a .txt trajectory" in body["error"] and "id" not in body


def test_the_plots_of_a_lab_run_line_up_force_imu_and_file_on_one_clock(tmp_path):
    """The lab's 30 Nov run (both arms' feed every 20 ms, the IMU at 400 Hz): the contact force worked out from the raw
    sensor (never the raw reading), the IMU's rates, and the file the arm followed placed where it was played."""
    from alix_studio_lite.server import optimize
    from alix_studio_lite.motion import track

    feed = LAB / "canfd" / "20261130_142857_LEFT_s2_02_PART_2.frames.jsonl"
    imu = LAB / "imu" / "142846_s2_both"
    if not feed.is_file() or not (imu / "raw.bin").is_file():
        pytest.skip("the lab's 30 Nov logs are not in this checkout")
    folder = tmp_path / "2026-11-30" / "optimize" / "142846"
    (folder / "imu").mkdir(parents=True)
    lines = feed.read_text().splitlines()[:3000]                 # a minute of the run is enough
    (folder / "LEFT.frames.jsonl").write_text("\n".join(lines) + "\n")
    shutil.copytree(imu, folder / "imu" / imu.name)
    fr = [json.loads(x) for x in lines[1500:2500]]
    tq = np.array([f["t_mono"] for f in fr])
    qq = np.array([f["frame"]["joint_status"]["joint_position"] for f in fr], dtype=float)
    tl = np.arange(tq[0], tq[-1], 0.005)                                  # a line every 5 ms, as the arm played them
    q = np.round(np.column_stack([np.interp(tl, tq, qq[:, j]) for j in range(7)])).astype(np.int64)
    (folder / "LEFT_followed.txt").write_bytes(track.track_bytes(q))   # what the arm played: the file it followed
    optimize.write_meta(folder, {"id": "2026-11-30_142846", "state": "done", "imu": f"imu/{imu.name}",
                                 "sides": {"left": {"program_id": 21, "file": "LEFT_followed.txt", "stage": {"pole_mm": 50}}}})
    d = optimize.session_data(folder)
    a = d["arms"]["left"]
    assert a["feed"]["frames"] == 3000 and len(a["feed"]["t"]) <= optimize.POINTS
    assert 5.0 < a["force"]["hand_weight_n"] < 10.0 and a["force"]["peak_n"] < 100.0      # the hand, not the raw offsets
    assert a["match"]["median_deg"] < 0.5 and a["file"]["placed"] is True
    t_mono = [json.loads(x)["t_mono"] for x in lines]
    assert abs(a["match"]["start_s"] - (t_mono[1500] - min(t_mono))) < 0.05          # placed where the arm played it
    assert a["match"]["last_line"] >= len(q) - 10
    i = d["imu"]
    assert i["rate_hz"] == 400.0 and i["t"][0] < 0.0 < i["t"][-1]        # the IMU started before this part of the run
    e = optimize.edit_file(folder, "left", [{"t0": a["match"]["start_s"] + 5.0, "t1": a["match"]["start_s"] + 10.0,
                                              "scale_pct": 50}])
    assert e["regions"][0]["line0"] == 1001 and e["regions"][0]["line1"] == 2001 and e["lines"] == len(q) - 500
    assert (folder / "data.json").is_file() and optimize.session_data(folder)["arms"]["left"]["force"] == a["force"]


def test_a_section_runs_each_arms_programs_one_after_another(lite):
    """UI 2.33 (the user, 11 Dec): a section's programs, several on an arm: both arms start their first program
    together, then each arm goes on to its next one as its last ends, each with its own pole and hand; one run, its
    section kept with it."""
    texts = {51: content(0.0, 80), 52: content(1.0, 100), 61: content(2.0, 90)}
    stages = {51: (60, "GRIP"), 52: (140, "OPEN"), 61: (200, "CLEANING")}
    for pid, side in ((51, "left"), (52, "left"), (61, "right")):
        up = call(lite, "POST", f"/api/robots/{side}/programs/upload",
                  {"program_id": pid, "name": f"P{pid}.txt", "content": texts[pid], "pole_mm": stages[pid][0],
                   "hand": stages[pid][1], "replace": True})
        assert up.get("unchanged") or wait(lite, up)["state"] == "done", up
    out = call(lite, "POST", "/api/optimize/run", {"section": "Before opening the seat", "sides": {
        "left": {"programs": [{"program": 51, "file_name": "P51.txt", "file_content": texts[51]},
                              {"program": 52, "file_name": "P52.txt", "file_content": texts[52]}]},
        "right": {"programs": [{"program": 61}]}}})
    assert out["title"] == "Optimization: LEFT programs 51, 52 + RIGHT program 61 (Before opening the seat)", out
    done = wait(lite, out)
    assert done["state"] == "done", done
    d = call(lite, "GET", f"/api/optimize/runs/{out['run']}")
    meta = d["meta"]
    assert meta["section"] == "Before opening the seat" and meta["state"] == "done"
    left = meta["sides"]["left"]["programs"]
    assert [r["program_id"] for r in left] == [51, 52] and all(r["state"] == "done" for r in left)
    assert [r["stage"]["pole_mm"] for r in left] == [60, 140]                    # each program's own pole and hand
    assert left[0]["t_end"] <= left[1]["t_start"]                               # one after the other on the arm
    right = meta["sides"]["right"]["programs"]
    assert abs(right[0]["t_start"] - left[0]["t_start"]) < 1.0                  # the first programs started together
    assert [r["file"] for r in left] == ["LEFT_P51.txt", "LEFT_2_P52.txt"]
    assert right[0]["file"] == "RIGHT_P61.txt"          # no .txt given: the copy Lite kept of the file it sent
    files = d["arms"]["left"]["files"]
    assert [f["index"] for f in files] == [0, 1] and [f["program_id"] for f in files] == [51, 52]
    runs = call(lite, "GET", "/api/optimize/runs")["runs"]
    assert runs[0]["section"] == "Before opening the seat" and runs[0]["sides"]["left"]["programs"] == [51, 52]


def test_a_program_in_a_section_whose_stage_is_not_known_is_named_by_its_place(lite):
    """The second program of a list that Lite knows no pole and hand of: refused before anything moves, its place in
    the list in the code (stage_<arm>_<k>), so the page asks for that one."""
    up = call(lite, "POST", "/api/robots/right/programs/upload", {"program_id": 45, "name": "R_bare2.txt",
                                                                 "content": content(1.0, 60), "confirmed": True})
    assert wait(lite, up)["state"] == "done"
    body = call(lite, "POST", "/api/optimize/run", {"sides": {"right": {"programs": [{"program": 61}, {"program": 45}]}}})
    assert body["code"] == "stage_right_1" and body["error"].startswith("RIGHT program 2: Lite does not know")


def test_each_programs_file_is_placed_in_the_time_its_program_ran(tmp_path):
    """Two programs one after another on an arm: each file matched to the feed only in its own time."""
    vendor_paths.activate()
    from alix_studio_lite.server import optimize

    a, b = content(0.0, 200), content(30.0, 200)
    for name, text in (("A.txt", a), ("B.txt", b)):
        (tmp_path / name).write_text(text)
    ir = optimize._tool("imu_runs")
    qa, qb = ir.read_program(tmp_path / "A.txt"), ir.read_program(tmp_path / "B.txt")
    hold = lambda q, n: np.repeat(q[-1:], n, axis=0)                              # noqa: E731
    q = np.concatenate([np.repeat(qa[:1], 100, axis=0), qa, hold(qa, 100), np.repeat(qb[:1], 100, axis=0), qb, hold(qb, 50)])
    t = 100.0 + 0.005 * np.arange(len(q))
    feed = {"t": t, "q": q}
    t_b = 100.0 + 0.005 * 400                                                    # B's program began here
    said = []
    pa = optimize._place_file(feed, tmp_path / "A.txt", {"t_start": 100.0, "t_end": t_b}, 100.0, "LEFT", said.append)
    pb = optimize._place_file(feed, tmp_path / "B.txt", {"t_start": t_b, "t_end": t[-1]}, 100.0, "LEFT", said.append)
    assert pa["file"]["placed"] and pb["file"]["placed"], said
    assert abs(pa["match"]["start_s"] - 0.5) < 0.05 and abs(pb["match"]["start_s"] - 2.5) < 0.05
