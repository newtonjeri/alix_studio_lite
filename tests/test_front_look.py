"""tools/front_look.py (10 Dec): the model's view against two real lab frames of 13 Nov, and the proposed look."""
import importlib.util
import json
from functools import lru_cache
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")        # the tool's z-buffer; the project .venv has no OpenCV
pytest.importorskip("trimesh")

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools" / "front_look.py"
CHECKS = ROOT / "Resources/Logs/2026-11-13/checks"
POSE4 = CHECKS / "20261113_014216_542_gap_check_lid_closed_lid_closed"       # INSPECT, pose 4, pole 50
POSE1 = CHECKS / "20261113_014631_631_gap_check_lid_closed_lid_closed"       # Close the lid's end, pose 1, pole 150


@lru_cache(maxsize=None)
def _fl():
    spec = importlib.util.spec_from_file_location("front_look_under_test", TOOL)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _frame_settings(stem: Path) -> tuple[dict, dict]:
    fl = _fl()
    arms = json.loads(stem.with_suffix(".json").read_text(encoding="utf-8"))["context"]["arms"]
    return dict(fl.load_settings(fl.SETTINGS), left=arms["left"]), arms["right"]


def test_model_camera_is_the_recorded_camera():
    fl = _fl()
    s, right = _frame_settings(POSE4)
    rec = np.array(json.loads(POSE4.with_suffix(".json").read_text(encoding="utf-8"))["camera_to_world"])
    left_cam, _ = fl.camera_frames(fl.links(right, s["left"]), s["camera_mount_correction"])
    assert np.abs(left_cam - rec).max() < 1e-4


def test_pose4_frame_left_half_seen_right_half_under_the_glove():
    """13 Nov: from pose 4 the lid's front edge is seen on the robot's left, hidden by the glove on its right."""
    fl = _fl()
    s, right = _frame_settings(POSE4)
    row = fl.evaluate(right, s, [(0.0, 0.0, 0.0)])["rows"][0]
    assert row["left"] >= 0.9 and row["right"] <= 0.3


def test_pose1_frame_sees_the_whole_front_edge():
    fl = _fl()
    s, right = _frame_settings(POSE1)
    row = fl.evaluate(right, s, [(0.0, 0.0, 0.0)])["rows"][0]
    assert row["left"] >= 0.9 and row["right"] >= 0.9


def test_proposed_front_look_passes_over_the_offsets():
    fl = _fl()
    s = fl.load_settings(fl.SETTINGS)
    e = fl.evaluate(s["looks"]["front_look"], s)
    assert e["passes"] and e["outline_worst"] >= 0.9 and e["clear_mm"] >= s["clearance_mm"]
