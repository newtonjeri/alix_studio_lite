"""How far a recorded Program can be moved (motion/offset_limits.py, tools/program_offset.py --limits): the joints'
margins and the largest offsets along each direction, on a slice of the lab's five-point file."""
import importlib.util
import json
import sys

import pytest

from alix_studio_lite import vendor_paths
from alix_studio_lite.motion import offset_limits as ol
from alix_studio_lite.motion import program_offset as po

FIVE_POINT = vendor_paths.LITE_ROOT / "Resources" / "Programs" / "offset_tests" / "OFF_5P_TES.txt"
TOOL = vendor_paths.LITE_ROOT / "tools" / "program_offset.py"


@pytest.fixture(scope="module")
def slice_md():
    md, _ = po.read_program(FIVE_POINT.read_text())
    return md[:400]                                            # the first 2 s: the move to the centre dot


@pytest.fixture(scope="module")
def back(slice_md):
    """The UGV further and further back (-X): the path goes forward until the arm is straight."""
    return ol.offset_limits(slice_md, "right", 0.150, directions=["-X"])


def test_the_path_limit_lies_between_a_pass_and_a_refusal_one_step_apart(slice_md, back):
    d = back["directions"]["-X"]
    p = d["path"]
    assert not p["beyond_ladder"] and p["first_fail"]["at"] - p["max"] <= 1.0
    inside = po.shift_program(slice_md, "right", 0.150, po.UgvOffset(-p["max"], 0, 0))["report"]
    outside = po.shift_program(slice_md, "right", 0.150, po.UgvOffset(-p["first_fail"]["at"], 0, 0))["report"]
    assert inside["verdict"] != "CANNOT" and outside["verdict"] == "CANNOT"
    assert ol.cause(p["first_fail"]).startswith("past the arm's reach")


def test_runs_as_timed_never_further_than_the_path_and_the_reach_margin_closes(back):
    d = back["directions"]["-X"]
    assert d["as_timed"]["max"] <= d["path"]["max"]
    solved = [c for c in d["curve"] if c["reach_mm"] is not None]
    assert solved[0]["reach_mm"] > solved[-1]["reach_mm"] and solved[-1]["reach_mm"] < 2.0     # straight at the limit
    assert all(len(c["margins"]) == 7 for c in solved)


def test_the_taught_margins_are_the_offset_report_s(slice_md, back):
    rep = po.shift_program(slice_md, "right", 0.150, po.UgvOffset())["report"]
    assert min(back["taught_margins"]) == pytest.approx(rep["taught"]["joint_margin_deg"]["min"], abs=0.01)
    assert back["taught_reach_mm"] > 0


def test_the_tool_keeps_the_limits_as_json_and_a_table(tmp_path, capsys):
    spec = importlib.util.spec_from_file_location("program_offset_tool_limits", TOOL)
    tool = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = tool
    spec.loader.exec_module(tool)
    f = tmp_path / "five.txt"
    f.write_text("".join(FIVE_POINT.read_text().splitlines(keepends=True)[:200]))
    real = ol.DIRECTIONS
    try:
        ol.DIRECTIONS = {k: real[k] for k in ("-X", "+yaw")}   # two directions keep the test short
        assert tool.main([str(f), "--limits", "--pole", "150", "--workers", "1", "--out", str(tmp_path)]) == 0
    finally:
        ol.DIRECTIONS = real
        sys.modules.pop(spec.name, None)
    run = next(tmp_path.glob("*/program_offset/limits_*_five"))
    lim = json.loads((run / "limits.json").read_text())
    assert set(lim["directions"]) == {"-X", "+yaw"} and lim["file"] == "five.txt"
    table = (run / "limits.md").read_text()
    assert "| -X |" in table and "| +yaw |" in table and "Taught file" in table
    assert "kept:" in capsys.readouterr().out


# ─────────────────────────────────────────────────────────────── the Monte Carlo over a set of Programs

R65 = vendor_paths.LITE_ROOT / "Resources" / "Programs" / "lab_25_pct_19_nov" / "right" / \
    "65_R_P3_pole50_grip_39.8s_new_R07_R08P2_30pct_slowstart.txt"


@pytest.fixture(scope="module")
def mc():
    good, _ = po.read_program(FIVE_POINT.read_text())
    flip, _ = po.read_program(R65.read_text())
    files = [("five", "right", 0.150, good[:300]),
             ("flip", "right", 0.050, flip[4750:4950])]       # right 65 at 23.8-24.7 s: the elbow through the straight arm
    return ol.monte_carlo(files, levels=[(1.0, 0.1), (5.0, 0.5)], samples=4, seed=7)


def test_the_set_passes_a_sample_only_when_every_program_does(mc):
    for k, level in enumerate(mc["summary"]):
        rows = [f["levels"][k]["rows"] for f in mc["per_file"] if k < len(f["levels"])]
        if len(rows) < len(mc["per_file"]):
            assert level["set_executable"] == 0.0                  # a Program not tried passes nothing
            continue
        both = sum(all(r[i]["executable"] for r in rows) for i in range(mc["samples"]))
        assert level["set_executable"] == pytest.approx(100.0 * both / mc["samples"])
    first = mc["summary"][0]
    assert first["files"]["five"]["executable"] == 100.0
    assert first["files"]["flip"]["executable"] < 100.0          # through the straight arm: most offsets cannot follow
    assert first["set_executable"] <= first["files"]["flip"]["executable"]


def test_a_program_that_passes_nothing_is_not_tried_in_bigger_boxes(monkeypatch):
    good, _ = po.read_program(FIVE_POINT.read_text())
    ok, bad = good[:3].copy(), good[3:6].copy()

    def fake(md, side, pole_m, offset):                           # stands in for the IK: one file always refused
        refused = md is bad
        return dict(offset=[offset.dx_mm, offset.dy_mm, offset.yaw_deg], verdict="CANNOT" if refused else "FOLLOWS",
                    reasons=["3 lines have no arm pose near the taught one: past reach (the arm straight: J4 at 0) from 0.00 s"]
                    if refused else [], unsolved=3 if refused else 0, margins=None if refused else [50.0] * 7,
                    reach_mm=None if refused else 100.0, step_deg=0.1)

    monkeypatch.setattr(ol, "evaluate", fake)
    mc = ol.monte_carlo([("ok", "right", 0.15, ok), ("bad", "right", 0.15, bad)], levels=[(1.0, 0.1), (5.0, 0.5)],
                        samples=3, seed=1)
    lengths = {f["file"]: len(f["levels"]) for f in mc["per_file"]}
    assert lengths == {"ok": 2, "bad": 1}
    assert mc["summary"][1]["files"]["bad"]["note"].startswith("not tried")
    assert mc["summary"][0]["files"]["ok"]["comfortable"] == 100.0 and mc["summary"][0]["set_executable"] == 0.0
    assert "past the arm's reach" in next(iter(mc["summary"][0]["files"]["bad"]["causes"]))


def test_every_program_gets_the_same_offsets(mc):
    a, b = (f["levels"][0]["rows"] for f in mc["per_file"])
    assert [r["offset"] for r in a] == [r["offset"] for r in b]
