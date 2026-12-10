"""tools/wrist_force.py: the wrist sensor's contact force from an arm's feed, on made-up feeds.

Each feed is made with Lite's own FK: a known sensor offset, hand weight and lever, the sensor's axes turned 0 or 180 deg
about the flange, a 10 N push down on the hand for 3 s and one glitch frame. The fit must find them again."""
from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import pytest

TOOL = Path(__file__).resolve().parents[1] / "tools" / "wrist_force.py"
OFFSET = np.array([12.0, -30.0, 55.0, 0.8, -1.2, 0.3])     # N and N m, as large as the lab's (docs/wrist_force)
WEIGHT = 8.5                                                # N, the hand's weight on the sensor
LEVER = np.array([0.004, -0.006, 0.075])                    # m, from the sensor to the hand's centre of mass
PUSH = (20.0, 23.0)                                         # s, a 10 N push down (base_link -z) on the hand
DT = 0.02                                                   # the feed's period in S2


@pytest.fixture(scope="module")
def wf():
    spec = importlib.util.spec_from_file_location("wrist_force", TOOL)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    mod._lite()
    yield mod
    sys.modules.pop(spec.name, None)


def make_feed(wf, path: Path, turn_deg: float, glitch: bool = True) -> Path:
    """60 s of the LEFT arm turning its wrist slowly every way, written as the feed's frames."""
    rng = np.random.default_rng(7)
    t = np.arange(0.0, 60.0, DT)
    q0 = np.array([10.0, -60.0, 0.0, 90.0, 0.0, 60.0, 0.0])
    amp = np.array([30.0, 20.0, 40.0, 25.0, 80.0, 50.0, 120.0])
    freq = np.array([0.011, 0.017, 0.013, 0.019, 0.023, 0.029, 0.031])
    q = q0 + amp * np.sin(2 * np.pi * np.outer(t, freq))
    fr = wf.frames("left", q, 150.0)
    u = wf.gravity_dirs(fr["R7"])
    P = wf.rot_z(turn_deg)
    Fg = WEIGHT * u @ P.T
    push = np.zeros((len(t), 3))
    on = (t >= PUSH[0]) & (t < PUSH[1])
    push[on] = np.einsum("nji,j->ni", fr["R7"][on], np.array([0.0, 0.0, -10.0])) @ P.T   # base -z, in the sensor's axes
    raw = np.column_stack([OFFSET[:3] + Fg + push, OFFSET[3:] + np.cross(LEVER, Fg)])
    raw += rng.normal(0.0, [0.2, 0.2, 0.2, 0.01, 0.01, 0.01], raw.shape)
    if glitch:
        raw[1000, 2] += 744.0                                   # 24 Nov LEFT: one frame of 744 N
    zero = raw - np.array([3.0, -2.0, 40.0, 0.0, 0.0, 0.0])     # the controller's own: one size, contact cancels
    with open(path, "w", encoding="utf-8") as fh:
        for i in range(len(t)):
            frame = {"joint_status": {"joint_position": [int(round(v * 1000)) for v in q[i]]},
                     "waypoint": {"position": [0, 0, 0]},
                     "six_force_sensor": {"force": [int(round(v * 1000)) for v in raw[i]],
                                          "zero_force": [int(round(v * 1000)) for v in zero[i]], "coordinate": 0}}
            fh.write(json.dumps({"t_mono": 5000.0 + t[i], "frame": frame}) + "\n")
    return path


@pytest.mark.parametrize("turn", [0.0, 180.0])
def test_the_fit_finds_the_offset_weight_turn_and_the_push(wf, tmp_path, turn):
    feed = wf.read_feed(make_feed(wf, tmp_path / f"2026-12-08_LEFT_{int(turn)}.frames.jsonl", turn))
    assert feed["side"] == "left" and len(feed["t"]) == 3000
    res = wf.analyse(feed, 150.0)
    f = res["fit"]
    assert res["feed"]["spikes"] == 1                            # the glitch frame, replaced
    assert abs(f["weight_n"] - WEIGHT) < 0.1
    assert abs(((f["turn_deg"] - turn + 180.0) % 360.0) - 180.0) < 1.0 and f["turn_margin"] > 1.3
    assert np.allclose(f["b"][:3], OFFSET[:3], atol=0.3) and np.allclose(f["b"][3:], OFFSET[3:], atol=0.03)
    assert np.allclose(f["lever_m"], LEVER, atol=0.003)
    on = (feed["t"] - feed["t"][0] >= PUSH[0] + 0.1) & (feed["t"] - feed["t"][0] < PUSH[1] - 0.1)
    push = np.median(res["force"][on], axis=0)
    assert np.allclose(push, [0.0, 0.0, -10.0], atol=0.5)          # the push, in base_link
    assert np.median(np.linalg.norm(res["force"][~on], axis=1)) < 0.6
    assert res["controller_comp_n"]["p95"] - res["controller_comp_n"]["p5"] < 0.1   # force - zero_force: flat


def test_a_calibration_feed_keeps_its_weight_and_turn_and_the_run_fits_only_its_offsets(wf, tmp_path):
    cal = wf.analyse(wf.read_feed(make_feed(wf, tmp_path / "cal_LEFT_.frames.jsonl", 180.0, glitch=False)), 150.0)
    gravity = dict(cal["fit"], M_from_name="cal_LEFT_.frames.jsonl")
    res = wf.analyse(wf.read_feed(make_feed(wf, tmp_path / "run_LEFT_.frames.jsonl", 180.0)), 150.0, gravity)
    f = res["fit"]
    assert f["M_from"] == "cal_LEFT_.frames.jsonl" and f["weight_n"] == cal["fit"]["weight_n"]
    assert f["turn_deg"] == cal["fit"]["turn_deg"] and np.allclose(f["b"][:3], OFFSET[:3], atol=0.3)


def test_the_command_line_writes_the_fit(wf, tmp_path, capsys):
    path = make_feed(wf, tmp_path / "2026-12-08_LEFT_0.frames.jsonl", 0.0)
    assert wf.main(["fit", str(path), "--out", str(tmp_path / "out")]) == 0
    out = json.loads((tmp_path / "out" / "2026-12-08_LEFT_0.force_fit.json").read_text())
    assert abs(out["fit"]["weight_n"] - WEIGHT) < 0.1
    assert "hand's weight on the sensor" in capsys.readouterr().out
