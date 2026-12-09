"""The stain detections file: one frame's stains, each box's four corners in 3D, in one versioned format.

Another process reads these files (Newton, 2026-12-09: "it will be used by another
process, make sure they are saved in a well standardised format"), so the format
is fixed and checkable:

* JSON, described by a JSON Schema (draft 2020-12):
  `schemas/stain_detections.schema.json`, explained in `schemas/STAIN_DETECTIONS.md`.
* `format` = "alix.stain_detections", `format_version` = "1.0": a reader accepts
  any 1.x (a minor version only adds fields); a new major is a different format.
* SI units (metres), ISO 8601 UTC times, every 3D value in the file's `frame_id`
  (base_link when the camera's pose was known), REP 103 frames.
* Written atomically (a temporary file renamed over the name), so a reader never
  sees half a file; `latest` is a copy of the newest, replaced the same way.
* The images beside it are plain PNG: 8-bit RGB colour and 16-bit depth in
  millimetres (0 = no data), written here with zlib only, so ALIX's node and ALIX
  Studio Lite write the same bytes without OpenCV or Pillow.

ALIX's perception node (stain_detection requests) and ALIX Studio Lite (FIND
STAINS) both call `build` and `write`: the same frame gives the same file.
"""

from __future__ import annotations

import json
import os
import struct
import tempfile
import zlib
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

FORMAT = "alix.stain_detections"
FORMAT_VERSION = "1.0"
SCHEMA_PATH = Path(__file__).resolve().parent / "schemas" / "stain_detections.schema.json"
CORNER_ORDER = ["top_left", "top_right", "bottom_right", "bottom_left"]
DOCUMENT_NAME = "detections.json"

#: Which list of a SceneAssessment a detection came from -> its `decision`.
#: Waste carries its own action (clear | escalate).
_DECISIONS = (("rois", "clean"), ("permanent", "leave"), ("waste", None),
              ("escalations", "escalate"), ("rejected", "rejected"))


def _r(x: float, places: int = 6) -> float:
    return float(round(float(x), places))


def _vec(v, places: int = 6) -> list:
    return [_r(x, places) for x in v]


def _apply(matrix: np.ndarray, point) -> list:
    p = matrix @ np.array([point[0], point[1], point[2], 1.0])
    return _vec(p[:3])


def _matrix(m) -> list:
    return [[_r(x, 9) for x in row] for row in np.asarray(m, dtype=float)]


def model_info(backend) -> dict:
    """The stain model a backend runs (`LocalBackend.stain_model_info`), or what can be said of another backend."""
    if hasattr(backend, "stain_model_info"):
        return dict(backend.stain_model_info())
    caps = backend.capabilities() if hasattr(backend, "capabilities") else {}
    return {"backend": str(getattr(backend, "name", "") or caps.get("backend") or "unknown"),
            "manifest": caps.get("manifest"), "stain_model": caps.get("stain_model"), "weights": None,
            "weights_sha256": None, "confidence_min": None,
            "min_stain_mm": float(getattr(backend, "min_stain_mm", caps.get("min_stain_mm", 15.0)) or 15.0)}


def detection_id(stamp_s: float, program: str) -> str:
    """`<UTC time to the millisecond>_<program>`: unique for one producer's frame."""
    t = datetime.fromtimestamp(float(stamp_s), tz=timezone.utc)
    return t.strftime("%Y%m%dT%H%M%S.") + f"{t.microsecond // 1000:03d}Z_{program}"


def build(result, *, intrinsics, camera_to_frame: np.ndarray, frame_id: str, stamp_s: float,
          producer: dict, model: dict, frame_from_target: np.ndarray | None = None,
          ref_to_frame: np.ndarray | None = None, camera_frame: str = "camera_color_optical_frame") -> dict:
    """The document for one `PerceptionCore.analyse` result.

    Args:
        result: the SceneAssessment; its 3D values are in the analysis's target frame.
        intrinsics: the colour image's (the image the detections' pixels are in).
        camera_to_frame: 4 x 4, frame_id <- the colour camera's optical frame.
        frame_id: the frame every 3D value is written in.
        stamp_s: when the frame was analysed, seconds since 1970 (UTC).
        producer: {"program", "version", "alix_core"}.
        model: `model_info(backend)`.
        frame_from_target: 4 x 4, frame_id <- the analysis's target frame (None: the same frame).
        ref_to_frame: 4 x 4, frame_id <- alix_ref_frame at capture, when known (it rides the pole).
        camera_frame: the colour camera's optical frame's name.
    """
    to_frame = np.eye(4) if frame_from_target is None else np.asarray(frame_from_target, dtype=float)
    rotation = to_frame[:3, :3]
    detections, seen = [], set()
    for attr, decision in _DECISIONS:
        for roi in getattr(result, attr, None) or []:
            if id(roi) in seen:
                continue
            seen.add(id(roi))
            corners = roi.corners or ()
            normal = roi.surface_normal
            x0, y0, x1, y1 = roi.bbox_px or (0.0, 0.0, 0.0, 0.0)
            corners_px = roi.corners_px or ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
            detections.append({
                "index": len(detections),
                "decision": decision or ("escalate" if roi.action == "escalate" else "clear"),
                "kind": roi.kind,
                "label": roi.label,
                "confidence": _r(roi.confidence, 4),
                "severity": roi.severity,
                "region": roi.region,
                "region_source": roi.region_source,
                "corners": [_apply(to_frame, c) for c in corners],
                "corner_sources": list(roi.corner_sources or ()),
                "corners_px": [_vec(p, 2) for p in corners_px],
                "center": _apply(to_frame, roi.center),
                "center_source": roi.depth_source,
                "range_m": _r(roi.depth_m),
                "bbox_px": _vec((min(p[0] for p in corners_px), min(p[1] for p in corners_px),
                                 max(p[0] for p in corners_px), max(p[1] for p in corners_px)), 2),
                "surface": (None if normal is None else
                            {"normal": _vec(rotation @ np.asarray(normal, dtype=float)),
                             "rms_m": _r(roi.surface_rms_m or 0.0), "points": int(roi.surface_points)}),
                "size_m": {"width": _r(roi.width), "height": _r(roi.height)},
                "action": roi.action,
                "hazard": bool(roi.hazard),
                "rejected_reason": roi.rejected_reason,
            })
    transforms = {"camera": _matrix(camera_to_frame)}
    if ref_to_frame is not None:
        transforms["alix_ref_frame"] = _matrix(ref_to_frame)
    program = str(producer.get("program") or "unknown")
    return {
        "format": FORMAT,
        "format_version": FORMAT_VERSION,
        "detection_id": detection_id(stamp_s, program),
        "stamp_utc": datetime.fromtimestamp(float(stamp_s), tz=timezone.utc).isoformat(timespec="milliseconds")
                     .replace("+00:00", "Z"),
        "stamp_unix_s": _r(stamp_s, 3),
        "producer": {"program": program, "version": producer.get("version"), "alix_core": producer.get("alix_core")},
        "frame_id": frame_id,
        "corner_order": list(CORNER_ORDER),
        "camera": {"frame": camera_frame,
                   "intrinsics": {"fx": _r(intrinsics.fx, 4), "fy": _r(intrinsics.fy, 4), "cx": _r(intrinsics.cx, 4),
                                  "cy": _r(intrinsics.cy, 4), "width": int(intrinsics.width),
                                  "height": int(intrinsics.height)},
                   "image_roll_deg": _r(getattr(result, "image_roll_deg", 0.0) or 0.0, 3),
                   "derotated": bool((getattr(result, "diagnostics", None) or {}).get("derotated", False))},
        "transforms": transforms,
        "model": dict(model),
        "fixture": {"type": result.fixture_type, "state": result.fixture_state,
                    "state_confidence": _r(result.state_confidence, 4), "state_source": result.state_source},
        "recommendation": result.recommendation,
        "success": bool(result.success),
        "message": result.message,
        "detections": detections,
        "files": {},
    }


# ── writing ───────────────────────────────────────────────────────────
def png_bytes(image: np.ndarray) -> bytes:
    """A PNG of an H x W x 3 uint8 (RGB), H x W uint8 (grey) or H x W uint16 (grey, 16 bits) image, zlib only."""
    a = np.asarray(image)
    if a.dtype == np.uint16 and a.ndim == 2:
        depth, colour, rows = 16, 0, a.astype(">u2")
    elif a.dtype == np.uint8 and a.ndim in (2, 3):
        depth, colour, rows = 8, (2 if a.ndim == 3 else 0), a
        if a.ndim == 3 and a.shape[2] != 3:
            raise ValueError(f"a colour PNG needs 3 channels, got {a.shape[2]}")
    else:
        raise ValueError(f"cannot write {a.dtype} {a.shape} as PNG")
    rows = np.ascontiguousarray(rows)
    h, w = a.shape[:2]
    raw = b"".join(b"\x00" + rows[y].tobytes() for y in range(h))

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, depth, colour, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def depth_millimetres(depth: np.ndarray) -> np.ndarray:
    """A depth image as uint16 millimetres (0 = no data): z16 passes through, metres are converted."""
    a = np.asarray(depth)
    if a.dtype == np.uint16:
        return a
    mm = np.nan_to_num(a.astype(np.float64), nan=0.0, posinf=0.0, neginf=0.0) * 1000.0
    return np.clip(np.round(mm), 0, 65535).astype(np.uint16)


def _atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _dumps(doc: dict) -> bytes:
    return (json.dumps(doc, indent=1, ensure_ascii=False) + "\n").encode("utf-8")


def write(doc: dict, directory, *, colour_rgb: np.ndarray | None = None, depth: np.ndarray | None = None,
          latest=None) -> Path:
    """Write `doc` as `<directory>/detections.json`, with `colour.png` and `depth.png` beside it when given.

    `colour_rgb`: the colour frame, RGB. `depth`: the depth aligned to it (metres or z16 millimetres).
    `latest`: a path to keep a copy of the newest document at (its `files` re-pointed relative to it, and
    `document` naming the original). Every file is replaced atomically. Returns the document's path.
    """
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    doc = dict(doc)
    files = dict(doc.get("files") or {})
    if colour_rgb is not None:
        _atomic_write(directory / "colour.png", png_bytes(np.asarray(colour_rgb, dtype=np.uint8)))
        files["colour"] = "colour.png"
    if depth is not None:
        _atomic_write(directory / "depth.png", png_bytes(depth_millimetres(depth)))
        files["depth"] = "depth.png"
    doc["files"] = files
    path = directory / DOCUMENT_NAME
    _atomic_write(path, _dumps(doc))
    if latest is not None:
        latest = Path(latest)
        copy = dict(doc)
        copy["files"] = {k: os.path.relpath(directory / v, latest.parent) for k, v in files.items()}
        copy["files"]["document"] = os.path.relpath(path, latest.parent)
        _atomic_write(latest, _dumps(copy))
    return path


# ── reading ───────────────────────────────────────────────────────────
def load(path) -> dict:
    """A detections file, its format and major version checked (ValueError otherwise)."""
    doc = json.loads(Path(path).read_text(encoding="utf-8"))
    if doc.get("format") != FORMAT:
        raise ValueError(f"{path}: not an {FORMAT} file (format {doc.get('format')!r})")
    major = str(doc.get("format_version", "")).split(".")[0]
    if major != FORMAT_VERSION.split(".")[0]:
        raise ValueError(f"{path}: format version {doc.get('format_version')!r}; this reader reads "
                         f"{FORMAT_VERSION.split('.')[0]}.x")
    return doc


def schema() -> dict:
    return json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))


def validate(doc: dict) -> list[str]:
    """Every way `doc` breaks the JSON Schema (empty = valid). Needs the `jsonschema` package."""
    import jsonschema

    validator = jsonschema.Draft202012Validator(schema(), format_checker=jsonschema.FormatChecker())
    return [f"{'/'.join(str(p) for p in e.absolute_path) or '(top)'}: {e.message}"
            for e in sorted(validator.iter_errors(doc), key=lambda e: list(e.absolute_path))]
