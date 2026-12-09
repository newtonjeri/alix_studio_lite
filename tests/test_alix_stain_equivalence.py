"""ALIX's node and Lite write the same stain detections file for the same frame (9 Dec: the stain model's boxes with their
four corners in 3D, in alix.stain_detections; the owner, 24 Oct: "the same result for the same input in both").

ALIX's perception node, the ROS service's own code, answered stain_detection on the stain test frames
(vendor/alix/core/python/alix_perception_core/test/data/stains: Isaac soil renders at the D435's 1280 x 720 with D435-like
depth) into vendor/alix/Resource/reports/2026-12-09_stain_corners/golden_node_stains.json, the files it wrote included.
Lite's GapCheck.stains, given the same frames as its D435 and FK would give them, must write the same document: every
detection, corner, corner source, surface, transform, the camera and the model; only who wrote it (producer,
detection_id) and the image file names may differ. Both replay the models' recorded answers (no ultralytics needed) and
route regions by the bands (golden_node_stains.py says why)."""
import json

import numpy as np
import pytest

from alix_studio_lite import vendor_paths
from alix_studio_lite.server.gap_check import DepthFrame, GapCheck, Intrinsics, load_params

GOLDEN = vendor_paths.ALIX / "Resource" / "reports" / "2026-12-09_stain_corners" / "golden_node_stains.json"
DATA = vendor_paths.ALIX / "core" / "python" / "alix_perception_core" / "test" / "data" / "stains"
WHO = ("producer", "detection_id", "files")


def replay(frame: dict):
    vendor_paths.activate()
    from alix_perception_core.backends.base import Backend
    from alix_perception_core.types import Detection, FixtureStatus

    class Replay(Backend):
        name = "local"
        min_stain_mm = float(frame["model"]["min_stain_mm"])
        supports_state_classification = supports_escalation = supports_permanent_detection = True

        def check_status(self, image, fixture_hint="", **kw):
            st = frame["status"]
            return FixtureStatus(**{**st, "bbox": tuple(st["bbox"]) if st.get("bbox") else None})

        def detect_stains(self, image, status=None, **kw):
            return [Detection(**{**d, "bbox": tuple(d["bbox"])}) for d in frame["detections"]]

        def stain_model_info(self):
            return dict(frame["model"])

    return Replay()


def test_lite_writes_the_stain_file_alix_s_node_wrote_for_every_frame(tmp_path, monkeypatch):
    cv2 = pytest.importorskip("cv2")
    vendor_paths.activate()
    import alix_perception_core.backends as backends
    from alix_perception_core import stain_detections as sd

    golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
    current = {}
    monkeypatch.setattr(backends, "create", lambda *a, **k: _Switch(current))
    gc = GapCheck(params=load_params(), records=tmp_path / "checks")
    gc.core().locator = None                                 # the bands, as the golden run
    gc._fixture_in_world = None
    for row in golden["rows"]:
        frame_rec = json.loads((DATA / f"{row['stem']}.json").read_text(encoding="utf-8"))
        current["backend"] = replay(frame_rec)
        colour = cv2.imread(str(DATA / f"{row['stem']}.jpg"))
        aligned = cv2.imread(str(DATA / f"{row['stem']}_depth.png"), cv2.IMREAD_UNCHANGED)
        k = frame_rec["intrinsics"]
        frame = DepthFrame(depth=aligned, intrinsics=None, cam_to_base=None, colour=colour, aligned=aligned,
                           colour_intrinsics=Intrinsics(k["fx"], k["fy"], k["cx"], k["cy"], k["width"], k["height"]),
                           colour_to_base=np.asarray(frame_rec["camera_to_base"], dtype=float),
                           ref_to_base=np.asarray(frame_rec["ref_to_base"], dtype=float))
        out = gc.stains(frame, tmp_path / row["stem"], latest=tmp_path / "stains_latest.json", stamp_s=row["stamp_s"])
        assert out["ok"], out["message"]
        got = sd.load(out["path"])
        want = row["document"]
        assert {k: v for k, v in got.items() if k not in WHO} == {k: v for k, v in want.items() if k not in WHO}, row["stem"]
        assert got["producer"]["program"] == "alix_studio_lite" and want["producer"]["program"] == "alix_perception_node"
        assert set(got["files"]) == {"colour", "depth"}
        assert np.array_equal(cv2.imread(str(tmp_path / row["stem"] / "depth.png"), cv2.IMREAD_UNCHANGED), aligned)
    assert len(golden["rows"]) == 4
    assert sum(len(r["document"]["detections"]) for r in golden["rows"]) >= 6
    assert sd.load(tmp_path / "stains_latest.json")["stamp_unix_s"] == golden["rows"][-1]["stamp_s"]


class _Switch:
    """The one backend GapCheck builds its core with, answering for the frame in `current`."""
    name = "local"
    min_stain_mm = 15.0
    supports_state_classification = supports_escalation = supports_permanent_detection = True

    def __init__(self, current):
        self._current = current

    def check_status(self, *a, **k):
        return self._current["backend"].check_status(*a, **k)

    def detect_stains(self, *a, **k):
        return self._current["backend"].detect_stains(*a, **k)

    def stain_model_info(self):
        return self._current["backend"].stain_model_info()


def test_the_stain_file_refuses_without_the_camera_s_pose(tmp_path, monkeypatch):
    """As the node refuses without TF: no pose, no positions, no file."""
    cv2 = pytest.importorskip("cv2")
    vendor_paths.activate()
    import alix_perception_core.backends as backends

    frame_rec = json.loads((DATA / "render_000140.json").read_text(encoding="utf-8"))
    monkeypatch.setattr(backends, "create", lambda *a, **k: replay(frame_rec))
    gc = GapCheck(params=load_params(), records=tmp_path / "checks")
    colour = cv2.imread(str(DATA / "render_000140.jpg"))
    frame = DepthFrame(depth=np.zeros((2, 2), np.uint16), intrinsics=None, cam_to_base=None, colour=colour)
    out = gc.stains(frame, tmp_path / "x", latest=tmp_path / "latest.json")
    assert not out["ok"] and "no camera pose" in out["message"]
    assert not (tmp_path / "x").exists() and not (tmp_path / "latest.json").exists()
