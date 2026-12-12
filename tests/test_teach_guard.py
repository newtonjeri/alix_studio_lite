"""Teach Guard (motion/teach_guard.py, server/api_guard.py, web/guard/): each joint's colour while drag teaching, the pose's
room for a UGV offset of +-30 mm / +-1 deg, and the recorded file checked along its length (the user, 11 Dec 2026)."""
from __future__ import annotations

import json
import threading
import time
import urllib.request

import numpy as np
import pytest

from alix_studio_lite import vendor_paths

BENT = [10.0, -40.0, 0.0, 80.0, 0.0, 40.0, 0.0]     # J4 well bent, every joint far from its limits


@pytest.fixture(scope="module")
def tg():
    vendor_paths.activate()
    from alix_studio_lite.motion import teach_guard

    return teach_guard


def test_joint_colours_follow_the_limits_and_j4_straight_is_red(tg):
    lo, hi = [-178, -130, -178, -135, -178, -128, -360], [178, 130, 178, 135, 178, 128, 360]
    lv = {j["j"]: j for j in tg.joint_levels(BENT, lo, hi)}
    assert all(j["level"] == "green" for j in lv.values())
    assert tg.joint_levels([0, 115, 0, 80, 0, 0, 0], lo, hi)[1]["level"] == "yellow"        # J2 15 deg from 130
    assert tg.joint_levels([0, 125, 0, 80, 0, 0, 0], lo, hi)[1]["level"] == "red"           # J2 5 deg from 130
    j4 = lambda v: tg.joint_levels([0, 0, 0, v, 0, 0, 0], lo, hi)[3]                          # noqa: E731
    assert j4(5)["level"] == "red" and "straight" in j4(5)["why"]
    assert j4(-20)["level"] == "yellow" and j4(60)["level"] == "green" and j4(-60)["level"] == "green"
    assert j4(115)["level"] == "yellow" and j4(130)["level"] == "red"


def test_a_bent_pose_keeps_room_for_30_mm_and_a_straight_one_does_not(tg):
    good = tg.live("left", 150, BENT)
    assert good["offset"]["mm"] == 30 and good["offset"]["tilt_deg"] == 1
    assert len(good["offset"]["rows"]) == 10
    assert good["level"] == "green", good["words"]
    straight = tg.live("left", 150, [0.0, -60.0, 0.0, 2.0, 0.0, 30.0, 0.0])
    assert straight["level"] == "red"
    assert any("J4" in w for w in straight["words"])
    assert straight["offset"]["level"] == "red"                    # the arm cannot reach 30 mm farther


def test_a_file_is_checked_along_its_length_with_the_seconds_to_re_teach(tg):
    t = np.linspace(0.0, 2.0, 401)[:, None]
    ok = np.round((np.array([BENT]) + 5.0 * np.sin(np.pi * t)) * 1000).astype(np.int64)
    r = tg.check_file(ok, "left", 150)
    assert r["verdict"] == "OK" and not r["advice"] and set(r["timeline"]) == {"green"}
    assert [o["name"] for o in r["offsets"]] == list(tg.OFFSETS)
    bad = ok.copy()
    bad[200:300, 3] = 3000                                          # J4 straight from 1.0 to 1.5 s
    r = tg.check_file(bad, "left", 150)
    assert r["verdict"] == "RE-TEACH"
    assert r["red_s"] and r["red_s"][0][0] == pytest.approx(1.0, abs=0.11)
    assert r["watch"][0]["j"] == 4 and r["advice"][0].startswith("J4:")


@pytest.fixture(scope="module")
def lite(tmp_path_factory):
    vendor_paths.activate()
    from alix_studio_lite.server.app import LiteApp, make_server
    from alix_studio_lite.server.project import open_project

    data = tmp_path_factory.mktemp("lite-guard")
    app = LiteApp(open_project(data, "commode_c"), data, projects_dir=data / "Projects", log_dir=data / "Logs")
    srv = make_server(app, 0)
    threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
    ctx = {"base": f"http://127.0.0.1:{srv.server_address[1]}", "app": app, "data": data}
    ctx["tok"] = call(ctx, "POST", "/api/auth/login", {"pin": "1234"})["token"]
    yield ctx
    srv.shutdown()


def call(ctx, method, path, body=None):
    headers = {"Content-Type": "application/json", "X-Lite-Token": ctx.get("tok") or ""}
    r = urllib.request.Request(ctx["base"] + path, method=method, headers=headers,
                               data=None if body is None else json.dumps(body).encode())
    with urllib.request.urlopen(r, timeout=120) as resp:
        return json.loads(resp.read())


def test_the_page_is_served_and_the_stand_in_replays_a_take_that_is_kept_and_checked(lite):
    with urllib.request.urlopen(lite["base"] + "/guard/", timeout=10) as resp:
        assert b"Teach Guard" in resp.read()
    live = call(lite, "GET", "/api/guard/live?side=left")
    assert live["source"] == "stand-in" and live["level"] in ("green", "yellow", "red") and len(live["joints"]) == 7
    start = call(lite, "POST", "/api/guard/teach/start", {"side": "left"})
    assert start["practice"]
    time.sleep(start["countdown_s"] + 1.5)
    live = call(lite, "GET", "/api/guard/live?side=left")
    assert live["teaching"] and live["source"] == "stand-in replay" and live["seen"]
    saved = call(lite, "POST", "/api/guard/teach/stop", {"side": "left", "name": "bowl inside"})
    assert saved["saved"].endswith("_bowl_inside.txt") and saved["meta"]["pole_mm"] is not None
    t0 = time.time()
    while (c := call(lite, "GET", f"/api/guard/check?side=left&file={saved['saved']}"))["state"] == "running":
        assert time.time() - t0 < 120
        time.sleep(0.5)
    assert c["state"] == "done" and c["verdict"] in ("OK", "RE-TEACH"), c
    files = call(lite, "GET", "/api/guard/files?side=left")["files"]
    assert files[0]["name"] == saved["saved"] and files[0]["verdict"] == c["verdict"]
    f = call(lite, "GET", f"/api/guard/file?side=left&file={saved['saved']}")
    assert f["content"].startswith('{"point"') and f["pole_mm"] == saved["meta"]["pole_mm"]


def test_j2_and_j6_both_near_0_is_warned_as_a_singular_pose(tg):
    lo, hi = [-178, -130, -178, -135, -178, -128, -360], [178, 130, 178, 135, 178, 128, 360]
    near = {j["j"]: j for j in tg.joint_levels([0, 3, -20, 75, 30, -2, 240], lo, hi)}
    assert near[2]["level"] == "red" and near[6]["level"] == "red" and "line up" in near[2]["why"]
    warn = {j["j"]: j for j in tg.joint_levels([0, 10, -20, 75, 30, -12, 240], lo, hi)}
    assert warn[2]["level"] == "yellow" and warn[6]["level"] == "yellow"
    apart = {j["j"]: j for j in tg.joint_levels([0, 3, -20, 75, 30, 40, 240], lo, hi)}   # J6 well away: fine
    assert apart[2]["level"] == "green" and apart[6]["level"] == "green"
    assert tg.singular([0, 3, -20, 75, 30, -2, 240])["joints"] == [2, 6]


def test_the_live_offsets_are_followed_from_one_reading_to_the_next(tg):
    first = tg.live("left", 150, BENT, reset=True)
    assert first["level"] == "green"
    key = ("left", 150, tg.OFFSET_MM, tg.TILT_DEG)
    assert set(tg._FOLLOW[key]) >= set(tg.OFFSETS)                 # each offset's moved arm kept for the next reading
    moved = list(BENT)
    moved[0] += 2.0
    assert tg.live("left", 150, moved)["offset"]["level"] == "green"
    far = list(BENT)
    far[0] += 60.0                                                   # a jump: followed again from this pose
    tg.live("left", 150, far)
    assert abs(tg._FOLLOW[key]["q"][0] - np.radians(far[0])) < 1e-9


def test_each_direction_is_tested_at_every_amount_asked_and_the_largest_it_follows_is_said(tg):
    t = np.linspace(0.0, 1.0, 201)[:, None]
    md = np.round((np.array([BENT]) + 5.0 * np.sin(np.pi * t)) * 1000).astype(np.int64)
    r = tg.check_file(md, "left", 150, need_mm=20, need_deg=1, test_mm=[10, "30", -5, "x"], test_deg=[2])
    assert r["test_mm"] == [10.0, 20.0, 30.0] and r["test_deg"] == [1.0, 2.0]
    assert r["offset_mm"] == 20 and all(o["value"] in (20.0, 1.0) for o in r["offsets"]) and len(r["offsets"]) == 10
    front = next(g for g in r["grid"] if g["name"] == "front")
    assert [c["value"] for c in front["cells"]] == [10.0, 20.0, 30.0] and front["max_ok"] == 30.0
    assert next(g for g in r["grid"] if g["name"] == "tilt clockwise")["unit"] == "deg"


def test_a_moved_arm_that_flips_to_another_shape_between_two_poses_is_refused(tg, monkeypatch):
    """Each pose alone may be solvable while the moved arm flips shape between two of them (12 Dec, Rim_inside_02: front
    25 mm "followed" with joints 120 deg from the taught ones): that offset cannot run."""
    t = np.linspace(0.0, 1.0, 201)[:, None]
    md = np.round((np.array([BENT]) + 5.0 * np.sin(np.pi * t)) * 1000).astype(np.int64)
    real = tg._moved_pose
    calls = {"n": 0}

    def flip(a, q_rad, T_tip, D_ab, start_rad):
        r = real(a, q_rad, T_tip, D_ab, start_rad)
        calls["n"] += 1
        if r["ok"] and calls["n"] == 6:                       # one pose solved in another arm shape
            r = dict(r, q=r["q"] + np.radians([0, 0, 0, 0, 60, 0, 0]))
        return r

    monkeypatch.setattr(tg, "_moved_pose", flip)
    o = tg._follow(("left", 150.0, "front", 10.0, md[::20] / 1000.0, np.arange(0, 201, 20) * 0.005))
    assert not o["ok"] and "flips to another shape" in o["first"]["why"] and "J5" in o["first"]["why"]
