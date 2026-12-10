"""Pixels to metres: the one part of butterfli's perception that was correct.

Ported near-verbatim from `butterfli_perception/scripts/frame_transformer.py`,
with the ROS taken out — it took a `tf2_ros.Buffer` and `TransformStamped`, so it
could not be exercised without a graph. Here it takes a 4x4 matrix and returns
tuples, which is the same arithmetic with a testable boundary.

Three behaviours are kept deliberately, because each was right:

* **Depth is sampled as a patch median, not a pixel.** A single pixel on wet
  porcelain is frequently a dropout or a specular spike. The median of a 7x7
  patch over valid samples only is the difference between a usable range and an
  outlier that lands the arm somewhere else.
* **Colour and depth resolutions are allowed to differ**, and the sample point is
  rescaled. They *do* differ here — the recommended pairing is 1280x720 colour
  with 848x480 depth (`camera.DEFAULT_DEPTH_PROFILE`).
* **An invalid sample falls back rather than failing.** But unlike the original,
  the fallback is *labelled* (`ROI3D.depth_source`), because a caller that cannot
  distinguish a measurement from a guess will act on both.

What is NOT kept: the original inferred a stain's physical size by projecting its
bbox corners at the CENTRE's depth. On a curved bowl that is wrong at the edges,
and it was reported to 1 mm. It is still the only estimate available from one
view, so it is still computed — but `roi_from_detection` says so in a comment and
the value is documented as an upper bound on a plane through the centre.

Added 2026-12-09: the box's four corners in 3D (`ROI3D.corners`), each on the
surface the stain lies on (`lift_corners`: its own measured depth where the depth
runs on to it from the box centre, else the plane fitted inside the box), with how
each corner was placed.
"""

from __future__ import annotations

import math

import numpy as np

from .camera import Intrinsics
from .types import Detection, ROI3D


def pixel_to_camera(u: float, v: float, depth_m: float, intr: Intrinsics
                    ) -> tuple[float, float, float]:
    """Back-project a pixel to the camera optical frame (+X right, +Y down, +Z fwd)."""
    return (
        (u - intr.cx) * depth_m / intr.fx,
        (v - intr.cy) * depth_m / intr.fy,
        depth_m,
    )


def transform_point(point: tuple[float, float, float], transform: np.ndarray
                    ) -> tuple[float, float, float]:
    """Apply a 4x4 homogeneous transform to a point."""
    p = np.asarray(transform, dtype=float) @ np.array(
        [point[0], point[1], point[2], 1.0], dtype=float)
    return float(p[0]), float(p[1]), float(p[2])


def sample_depth(depth_image: np.ndarray, u: float, v: float,
                 color_width: int, color_height: int,
                 patch_radius: int = 3) -> float:
    """Median valid depth near a COLOUR pixel, in metres. NaN if nothing valid.

    `u, v` are colour-image coordinates; the depth image may be a different
    resolution and is rescaled. Zero, negative and non-finite samples are
    rejected before the median — on a RealSense, 0 IS the no-data value, so
    averaging without that filter pulls every range toward the camera.
    """
    if depth_image is None or depth_image.size == 0:
        return float("nan")

    dh, dw = depth_image.shape[:2]
    u_d = int(round(u * dw / color_width))
    v_d = int(round(v * dh / color_height))
    u_d = max(0, min(u_d, dw - 1))
    v_d = max(0, min(v_d, dh - 1))

    y0, y1 = max(0, v_d - patch_radius), min(dh, v_d + patch_radius + 1)
    x0, x1 = max(0, u_d - patch_radius), min(dw, u_d + patch_radius + 1)
    patch = np.asarray(depth_image[y0:y1, x0:x1], dtype=np.float64).ravel()

    valid = patch[(patch > 0.0) & np.isfinite(patch)]
    if valid.size == 0:
        return float("nan")
    return float(np.median(valid))


def to_metres(depth_image: np.ndarray) -> np.ndarray:
    """Normalise a depth image to metres.

    16UC1 is millimetres (the RealSense driver's native encoding), 32FC1 is
    already metres (what the Isaac bridge and the Gazebo plugin publish). Getting
    this backwards is a factor of 1000, which is obvious — the dangerous case is
    a pipeline that only ever sees one of them and hard-codes the other.
    """
    arr = np.asarray(depth_image)
    if arr.dtype == np.uint16:
        return arr.astype(np.float32) / 1000.0
    return arr.astype(np.float32, copy=False)


def roi_from_detection(det: Detection, intr: Intrinsics,
                       camera_to_target: np.ndarray,
                       depth_image: np.ndarray | None = None,
                       fallback_depth_m: float = 0.9) -> ROI3D:
    """Lift one detection into the target frame.

    Args:
        det: the 2D detection, in pixels of an image with `intr`'s dimensions.
        intr: intrinsics of the image the detection came from.
        camera_to_target: 4x4 transform, camera optical frame -> target frame.
        depth_image: aligned depth in metres. None uses `fallback_depth_m`.
        fallback_depth_m: range used when depth is unavailable or invalid.
            Default 0.9 m — the measured range from the inspection pose to the
            bowl interior (0.892-1.032 m over 8 field runs). butterfli's 0.5 m
            was roughly 0.4 m short.
    """
    u, v = det.center
    x0, y0, x1, y1 = det.bbox

    if depth_image is None:
        depth, source = fallback_depth_m, "fallback"
    else:
        depth = sample_depth(depth_image, u, v, intr.width, intr.height)
        if math.isnan(depth) or depth <= 0.0:
            depth, source = fallback_depth_m, "invalid"
        else:
            source = "measured"

    center_cam = pixel_to_camera(u, v, depth, intr)

    # Physical extent, from the corners projected at the CENTRE's depth. Exact
    # only for a fronto-parallel plane through the centre; on a bowl wall it
    # over-states the far edge. Kept because one view supports nothing better,
    # and flagged because it is reported in millimetres.
    c_min = pixel_to_camera(x0, y0, depth, intr)
    c_max = pixel_to_camera(x1, y1, depth, intr)

    # The box's four corners in 3D, on the surface the stain lies on (see
    # SURFACE_INLIER_M). The fit is anchored at the centre's point only when
    # that point was measured: a fallback range anchors nothing.
    corners_px = det.corners_px
    surface = None
    if depth_image is not None:
        surface = surface_in_box(depth_image, corners_px, intr,
                                 anchor=center_cam if source == "measured" else None)
    corners_cam, corner_sources = lift_corners(corners_px, intr, surface, depth,
                                               measured=(source == "measured"), depth_image=depth_image,
                                               centre_px=(u, v))
    rotation = np.asarray(camera_to_target, dtype=float)[:3, :3]

    return ROI3D(
        center=transform_point(center_cam, camera_to_target),
        width=abs(c_max[0] - c_min[0]),
        height=abs(c_max[1] - c_min[1]),
        confidence=det.confidence,
        region=det.region,
        depth_m=depth,
        depth_source=source,
        label=det.label,
        kind=det.kind,
        severity=det.severity,
        # The pixels, carried forward. Everything downstream that has to SHOW a
        # person what the robot reacted to needs the box, and re-deriving it from
        # the 3D centre would round-trip through every approximation above.
        bbox_px=(float(x0), float(y0), float(x1), float(y1)),
        corners=tuple(transform_point(c, camera_to_target) for c in corners_cam),
        corner_sources=tuple(corner_sources),
        corners_px=tuple(corners_px),
        surface_normal=(None if surface is None else
                        tuple(float(x) for x in rotation @ surface["normal"])),
        surface_rms_m=None if surface is None else float(surface["rms_m"]),
        surface_points=0 if surface is None else int(surface["points"]),
    )


# ── The box's corners in 3D (2026-12-09) ────────────────────────────────
# A corner goes on the surface the stain lies on. Where the depth from the box's
# centre to the corner runs on without a jump, the corner pixel shows that same
# surface, and its own measured depth places it ("measured"): right on a curved
# bowl wall too. Where it jumps (the corner fell into the bowl's opening, onto the
# floor, past the rim) or is missing, the corner goes where its ray meets the plane
# fitted to the measured depth INSIDE the box, anchored at the box centre's
# measured point ("surface": the surface the stain is on, not whichever one most
# of the box covers). Measured on Isaac renders whose stains are known
# (Resource/reports/2026-12-09_stain_corners): the plane alone was 1 mm off on the
# lid and seat but up to 62 mm on the bowl's inside rim, where a box spans the
# curve. The plane's trials use a fixed seed: the same frame gives the same
# corners, on the robot and in ALIX Studio Lite alike.
CORNER_JUMP_M = 0.025         #: a depth step above this between path samples (~2 px apart) is another surface
CORNER_HOLE_SAMPLES = 5       #: a run of missing depth longer than this on the path: continuity unknown
CORNER_PATH_STEP_PX = 2.0     #: path samples every 2 depth pixels
SURFACE_INLIER_M = 0.005      #: a depth point within 5 mm of the plane lies on it
SURFACE_ANCHOR_M = 0.010      #: the plane passes within 10 mm of the centre's measured point
SURFACE_MIN_POINTS = 30       #: fewer depth points on the plane: no surface
SURFACE_MIN_FRACTION = 0.2    #: ... or fewer than this share of the box's depth points
SURFACE_MIN_SPAN = 0.25       #: ... or its points span less than this share of the box along either side
#:                               (a plane from a small patch has an unknown tilt: extrapolated to the
#:                               corners, it would place them anywhere)
SURFACE_MAX_RAY_DEG = 80.0    #: a ray further than this from the normal grazes: its corner is not placed on it
SURFACE_MAX_POINTS = 4000     #: the box's depth points, thinned evenly to at most this many
SURFACE_TRIALS = 256          #: plane hypotheses from point triples


def _inside_quad(us: np.ndarray, vs: np.ndarray, quad: np.ndarray) -> np.ndarray:
    """Which pixels lie inside a convex quadrilateral (either winding), edges included."""
    pos = np.ones(us.shape, dtype=bool)
    neg = np.ones(us.shape, dtype=bool)
    for i in range(4):
        (xa, ya), (xb, yb) = quad[i], quad[(i + 1) % 4]
        cross = (xb - xa) * (vs - ya) - (yb - ya) * (us - xa)
        pos &= cross >= 0.0
        neg &= cross <= 0.0
    return pos | neg


def surface_in_box(depth_image: np.ndarray, corners_px, intr: Intrinsics,
                   anchor=None) -> dict | None:
    """The plane the measured depth inside a box lies on, camera frame; None if there is none.

    Args:
        depth_image: depth in metres, aligned to the image `intr` describes; any
            resolution (pixels are rescaled, as `sample_depth` does).
        corners_px: the box's four corners in that image's pixels.
        intr: intrinsics of the image the box is in.
        anchor: a camera-frame point the plane must pass within
            `SURFACE_ANCHOR_M` of (the box centre's measured point), or None.

    Returns {"normal": unit (3,) toward the camera, "offset": d with normal . p = d,
    "rms_m", "points" (depth points on the plane), "fraction" (of the box's)}.
    """
    if depth_image is None or np.asarray(depth_image).size == 0:
        return None
    dh, dw = depth_image.shape[:2]
    sx, sy = dw / float(intr.width), dh / float(intr.height)
    quad = np.asarray(corners_px, dtype=float) * np.array([sx, sy])
    x_lo, x_hi = max(0, int(np.floor(quad[:, 0].min()))), min(dw - 1, int(np.ceil(quad[:, 0].max())))
    y_lo, y_hi = max(0, int(np.floor(quad[:, 1].min()))), min(dh - 1, int(np.ceil(quad[:, 1].max())))
    if x_hi < x_lo or y_hi < y_lo:
        return None
    window = np.asarray(depth_image[y_lo:y_hi + 1, x_lo:x_hi + 1], dtype=np.float64)
    vs, us = np.mgrid[y_lo:y_hi + 1, x_lo:x_hi + 1]
    keep = _inside_quad(us, vs, quad) & np.isfinite(window) & (window > 0.0)
    z, u, v = window[keep], us[keep].astype(float), vs[keep].astype(float)
    if z.size < SURFACE_MIN_POINTS:
        return None
    if z.size > SURFACE_MAX_POINTS:
        pick = np.linspace(0, z.size - 1, SURFACE_MAX_POINTS).round().astype(int)
        z, u, v = z[pick], u[pick], v[pick]
    fx, fy, cx, cy = intr.fx * sx, intr.fy * sy, intr.cx * sx, intr.cy * sy
    points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))

    # Plane guesses: through the anchor and two depth points when there is an
    # anchor (every guess then lies on the stain's surface whenever its two points
    # do: f^2 of them for a surface covering f of the box), else through three.
    rng = np.random.default_rng(0)
    if anchor is not None:
        anchor = np.asarray(anchor, dtype=float)
        pairs = rng.integers(0, len(points), size=(SURFACE_TRIALS, 2))
        a = np.broadcast_to(anchor, (SURFACE_TRIALS, 3))
        b, c = points[pairs[:, 0]], points[pairs[:, 1]]
    else:
        trios = rng.integers(0, len(points), size=(SURFACE_TRIALS, 3))
        a, b, c = points[trios[:, 0]], points[trios[:, 1]], points[trios[:, 2]]
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    usable = lengths > 1e-12
    normals, a = normals[usable] / lengths[usable, None], a[usable]
    offsets = np.einsum("ij,ij->i", normals, a)
    if not len(normals):
        return None
    counts = (np.abs(points @ normals.T - offsets) <= SURFACE_INLIER_M).sum(axis=0)
    best = int(np.argmax(counts))
    normal, offset = normals[best], float(offsets[best])
    on = np.abs(points @ normal - offset) <= SURFACE_INLIER_M
    for _ in range(2):                          # least squares on the plane's own points, twice
        if on.sum() < 3:
            return None
        centroid = points[on].mean(axis=0)
        normal = np.linalg.svd(points[on] - centroid, full_matrices=False)[2][-1]
        offset = float(normal @ centroid)
        on = np.abs(points @ normal - offset) <= SURFACE_INLIER_M
    count = int(on.sum())
    if count < SURFACE_MIN_POINTS or count < SURFACE_MIN_FRACTION * len(points):
        return None
    if anchor is not None and abs(float(normal @ anchor) - offset) > SURFACE_ANCHOR_M:
        return None                             # the refit left the stain's surface
    pixels = np.column_stack((u[on], v[on]))
    for side in (quad[1] - quad[0], quad[2] - quad[1]):     # the box's two sides, in depth pixels
        length = float(np.linalg.norm(side))
        if length > 0.0:
            along = pixels @ (side / length)
            lo, hi = np.percentile(along, [5.0, 95.0])
            if hi - lo < SURFACE_MIN_SPAN * length:
                return None                     # too small a patch to tilt a plane by
    if offset > 0.0:                            # the camera is at the origin: face it
        normal, offset = -normal, -offset
    rms = float(np.sqrt(np.mean((points[on] @ normal - offset) ** 2)))
    return {"normal": normal, "offset": offset, "rms_m": rms, "points": count,
            "fraction": count / float(len(points))}


def continuous_depth(depth_image: np.ndarray, centre_px, corner_px, intr: Intrinsics) -> float | None:
    """The corner's measured depth (m) when the depth runs on from the box centre to it without a jump; else None.

    Samples the depth every `CORNER_PATH_STEP_PX` along the straight pixel path
    (rescaled to the depth image). None when the corner is outside the image, its
    own pixel (or the last two samples before it) has no depth, the path has a run
    of more than `CORNER_HOLE_SAMPLES` missing samples, or two measured samples
    differ by more than `CORNER_JUMP_M` per sample between them.
    """
    dh, dw = depth_image.shape[:2]
    sx, sy = dw / float(intr.width), dh / float(intr.height)
    uc, vc = centre_px[0] * sx, centre_px[1] * sy
    uk, vk = corner_px[0] * sx, corner_px[1] * sy
    if not (0.0 <= uk <= dw - 1 and 0.0 <= vk <= dh - 1):
        return None
    n = int(min(400, max(8, math.ceil(math.hypot(uk - uc, vk - vc) / CORNER_PATH_STEP_PX)))) + 1
    t = np.linspace(0.0, 1.0, n)
    us = np.clip(np.round(uc + t * (uk - uc)).astype(int), 0, dw - 1)
    vs = np.clip(np.round(vc + t * (vk - vc)).astype(int), 0, dh - 1)
    z = np.asarray(depth_image[vs, us], dtype=np.float64)
    ok = np.isfinite(z) & (z > 0.0)
    if not ok[-3:].any():
        return None
    at = np.flatnonzero(ok)
    gaps = np.diff(at)
    if gaps.size and (gaps.max() - 1) > CORNER_HOLE_SAMPLES:
        return None
    if gaps.size and np.any(np.abs(np.diff(z[at])) > CORNER_JUMP_M * gaps):
        return None
    return float(z[at[-1]]) if at[-1] == n - 1 else float(np.median(z[at[at >= n - 3]]))


def lift_corners(corners_px, intr: Intrinsics, surface: dict | None,
                 centre_depth_m: float, measured: bool, depth_image: np.ndarray | None = None,
                 centre_px=None):
    """The box's corners in the camera frame, and how each was placed.

    A corner is at its own measured depth when the depth runs on to it from the
    box centre without a jump ("measured", `continuous_depth`); else on `surface`
    where its ray meets it in front of the camera at no more than
    `SURFACE_MAX_RAY_DEG` from the normal ("surface"); else at the centre's range,
    square to the camera ("centre_depth" when that range was measured, "fallback"
    when it is the constant).
    """
    cos_max = math.cos(math.radians(SURFACE_MAX_RAY_DEG))
    points, sources = [], []
    for u, v in corners_px:
        if measured and depth_image is not None and centre_px is not None:
            z = continuous_depth(depth_image, centre_px, (u, v), intr)
            if z is not None:
                points.append(pixel_to_camera(u, v, z, intr))
                sources.append("measured")
                continue
        if surface is not None:
            ray = np.array([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0])
            along = float(surface["normal"] @ ray)
            if abs(along) >= cos_max * float(np.linalg.norm(ray)):
                t = surface["offset"] / along
                if t > 0.0:
                    points.append(tuple(float(x) for x in ray * t))
                    sources.append("surface")
                    continue
        points.append(pixel_to_camera(u, v, centre_depth_m, intr))
        sources.append("centre_depth" if measured else "fallback")
    return points, sources


def rotate_image_upright(image: np.ndarray, roll_deg: float
                         ) -> tuple[np.ndarray, np.ndarray]:
    """De-rotate an image by its measured roll, and return the inverse mapping.

    The camera is rigid to the wrist roll (`camera.image_roll_deg`), so at alix's
    own inspection poses the scene arrives 64-106 degrees over. Every reference
    image and every prompt in the inherited VLM path assumes upright, and a
    detector trained on upright crops has the same assumption whether or not
    anyone wrote it down.

    Returns `(rotated, inverse_2x3)`. Apply `inverse_2x3` to any point found in
    the rotated image to get back to original pixel coordinates — detections must
    be mapped back before they are projected, because the intrinsics belong to the
    ORIGINAL image.

    The canvas is expanded so nothing is cropped; the caller's intrinsics are
    therefore not valid in the rotated frame, which is exactly why the inverse is
    returned rather than left to the caller to reconstruct.
    """
    import cv2

    h, w = image.shape[:2]
    center = (w / 2.0, h / 2.0)
    m = cv2.getRotationMatrix2D(center, -roll_deg, 1.0)

    cos, sin = abs(m[0, 0]), abs(m[0, 1])
    new_w = int(h * sin + w * cos)
    new_h = int(h * cos + w * sin)
    m[0, 2] += new_w / 2.0 - center[0]
    m[1, 2] += new_h / 2.0 - center[1]

    rotated = cv2.warpAffine(image, m, (new_w, new_h),
                             flags=cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT,
                             borderValue=(0, 0, 0))
    inverse = cv2.invertAffineTransform(m)
    return rotated, inverse


def map_points(points, affine_2x3: np.ndarray) -> list[tuple[float, float]]:
    """Apply a 2x3 affine to (x, y) points — the inverse from `rotate_image_upright`."""
    out = []
    for x, y in points:
        p = np.asarray(affine_2x3, dtype=float) @ np.array([x, y, 1.0])
        out.append((float(p[0]), float(p[1])))
    return out


def unrotate_detection(det: Detection, inverse_2x3: np.ndarray) -> Detection:
    """Map a detection found in a de-rotated image back to original pixels.

    The rotated box's corners do not stay axis-aligned, so the result is the
    axis-aligned bound of the mapped corners. That is slightly larger than the
    true footprint — the safe direction for something that will be cleaned.
    The model's own box is kept too, as `quad_px` (its four corners mapped
    back): the 3D corners are lifted from it, not from the larger bound.
    """
    x0, y0, x1, y1 = det.bbox
    corners = map_points([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], inverse_2x3)
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    return Detection(bbox=(min(xs), min(ys), max(xs), max(ys)),
                     confidence=det.confidence, label=det.label, region=det.region,
                     kind=det.kind, severity=det.severity, quad_px=tuple(corners))
