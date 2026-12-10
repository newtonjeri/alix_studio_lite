"""FIND STAINS (mechanism.camera_stains, POST /api/mechanism/camera/stains, 9 Dec): the wrist camera's frame, the right
arm's reading at ALIX's inspection pose 4 (its pose by Lite's FK), the stain model (replayed from a test frame's record)
-> the stain detections file in <logs>/<day>/stains/<HHMMSS_mmm>/ and <logs>/stains_latest.json, and what the page
draws. No camera, no robot: both are stand-ins here."""
import json
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from alix_studio_lite import vendor_paths
from alix_studio_lite.server import mechanism
from alix_studio_lite.server.gap_check import GapCheck, Intrinsics, load_params

from test_alix_stain_equivalence import DATA, replay


class _Camera:
    def __init__(self, shot):
        self._shot = shot

    @contextmanager
    def using(self):
        yield self

    def shot(self, wait_s=2.0):
        return self._shot


class _Link:
    def __init__(self, reading):
        self._reading = reading

    def read_fresh(self):
        return dict(self._reading)


def _robot_and_kit(tmp_path, monkeypatch, linked: bool):
    cv2 = pytest.importorskip("cv2")
    vendor_paths.activate()
    import alix_perception_core.backends as backends

    rec = json.loads((DATA / "render_000140.json").read_text(encoding="utf-8"))
    monkeypatch.setattr(backends, "create", lambda *a, **k: replay(rec))
    gap = GapCheck(params=load_params(), records=tmp_path / "checks")
    colour = cv2.imread(str(DATA / "render_000140.jpg"))
    aligned = cv2.imread(str(DATA / "render_000140_depth.png"), cv2.IMREAD_UNCHANGED)
    k = rec["intrinsics"]
    shot = SimpleNamespace(depth=aligned, intrinsics=None, colour=colour, aligned=aligned,
                           colour_intrinsics=Intrinsics(k["fx"], k["fy"], k["cx"], k["cy"], k["width"], k["height"]))
    logs = tmp_path / "Resources" / "Logs"
    kit = SimpleNamespace(camera=_Camera(shot), gap=gap,
                          records_dir=lambda what: logs / time.strftime("%Y-%m-%d") / what)
    monkeypatch.setattr(mechanism, "kit", lambda robot: kit)
    pose4 = next(p for p in mechanism.poses(gap) if p["name"] == "inspection_pose_4")
    links = {"right": _Link(dict(joints_deg=pose4["joints_deg"], pole_mm=150.0, hand=[0] * 6))} if linked else {}
    return SimpleNamespace(links=links, log=SimpleNamespace(root=logs)), logs


def test_find_stains_writes_the_file_another_process_reads_and_gives_the_page_its_boxes(tmp_path, monkeypatch):
    robot, logs = _robot_and_kit(tmp_path, monkeypatch, linked=True)
    from alix_perception_core import stain_detections as sd

    r = mechanism.camera_stains(robot)
    assert r["ok"], r["message"]
    assert r["posed"] and r["pose"] == "inspection_pose_4" and r["frame_id"] == "base_link"
    assert r["file"].startswith("Resources/Logs/") and r["file"].endswith("/stains/" + Path(r["path"]).parent.name
                                                                         + "/detections.json")
    doc = sd.load(r["path"])
    latest = sd.load(logs / "stains_latest.json")
    assert latest["detection_id"] == doc["detection_id"] and latest["producer"]["program"] == "alix_studio_lite"
    assert (logs / "stains_latest.json").parent.joinpath(latest["files"]["colour"]).is_file()
    pytest.importorskip("jsonschema")
    assert sd.validate(doc) == []
    assert len(r["detections"]) == len(doc["detections"]) >= 1
    d = r["detections"][0]
    assert d["decision"] in ("clean", "leave", "clear", "escalate", "rejected") and len(d["corners_mm"]) == 4
    assert d["corners_mm"][0] == [round(v * 1000) for v in doc["detections"][0]["corners"][0]]
    assert np.allclose(np.array(d["box"]) * 2.0, doc["detections"][0]["corners_px"], atol=0.11)   # half-size picture
    assert r["picture"].startswith("data:image/png;base64,") and r["picture_size"] == [640, 360]


def test_find_stains_without_the_right_arm_s_reading_refuses_and_writes_nothing(tmp_path, monkeypatch):
    robot, logs = _robot_and_kit(tmp_path, monkeypatch, linked=False)
    r = mechanism.camera_stains(robot)
    assert not r["ok"] and "no camera pose" in r["message"] and r["detections"] == []
    assert not (logs / "stains_latest.json").exists()
    assert r["picture"]                                          # the page still shows what the camera saw
