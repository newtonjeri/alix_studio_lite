#!/usr/bin/env python3
"""The wrist camera's FRONT LOOK: a right-arm pose from which the D435 sees the commode's front whole, so a camera
reading of where the commode stands can be fed back to the UGV. Offline: the robot model (ALIX's URDF, both arms,
their visual meshes) and the commode model, rendered into the camera's two imagers. No robot, no camera.

    PYTHONPATH=src python3 tools/front_look.py check                  # the look in the settings file
    PYTHONPATH=src python3 tools/front_look.py check --frame STEM     # a recorded frame: its own arms, drawn on it
    PYTHONPATH=src python3 tools/front_look.py search                 # nearby looks, one or two items changed

Settings: Resources/Calibration/front_look.json (the look pose, the left arm, the camera mount correction, the glove,
the offsets to cover). Edit it and run ``check`` again. Results go to --out (default docs/camera_offset/<today>_front_look).

What a look must give, for every commode place within the offsets (default +-20 mm in x and y, +-2 deg):
- the front OUTLINE seen from above, both halves (the robot's left and right of the commode's middle): its points seen
  by BOTH imagers (the D435's depth needs the two; a near object, the glove, hides a band on its left), inside the
  image, nothing nearer in front of them. Needed: MIN_OUTLINE of each half.
- the right arm CLEAR of the commode by CLEARANCE (the UGV may move while the arm holds the look).
Also reported: the front FACE (the bowl's surface facing the robot, seen at under 70 deg), which only a camera nearer
the robot than the commode's front tip can see.

Checked against the lab (13 Nov INSPECT frame, pose 4, pole 50): the model's camera = the recorded camera exactly;
depth on the commode 1.8 mm apart (median); the hidden band beside the glove within about 20 px; a 10 mm glove fits best.
"""
from __future__ import annotations

import argparse
import datetime as dt
import itertools
import json
import math
import sys
import time
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from alix_studio_lite import vendor_paths  # noqa: E402
from alix_studio_lite.server import fixtures, robot_fk  # noqa: E402

SETTINGS = ROOT / "Resources/Calibration/front_look.json"
W, H = 848, 480                       # the depth stream Lite records
SPACING_M = 0.004                     # surface samples
STRIDE = 2                            # z-buffer at half resolution
TOL_M = 0.012                         # a point is seen when nothing is nearer than this at its pixel
MARGIN_PX = 10                        # ... and it lies this far inside the image
MIN_OUTLINE = 0.90                    # share of each outline half a look must see, at every offset
FRONT_BAND_M = 0.15                   # the "front": this far back from the front tip
FACE_MAX_DEG = 70.0
EDGE_BAND_M = 0.025                   # the edge seen: the top surface within this of an outline point ...
EDGE_SEEN = 0.30                      # ... this share of it seen
CAMERA_LINKS = ("camera", "CameraHolder")
HAND_PREFIX = ("IRH", "R_glove", "R_Link7")
ARM_PREFIX = ("R_Link4", "R_Link5", "R_Link6", "R_Link7", "IRH", "R_glove")
CHANGES = dict(pole_mm=[-50, -25, 25, 50, 75, 100, 150, 200], j1=[-20, -15, -10, -5, 5, 10, 15, 20],
               j4=[-20, -10, 10, 20], j5=[-30, -20, -10, 10, 20, 30], j6=[-30, -20, -10, 10, 20, 30],
               j7=[-90, -60, -30, 30, 60, 90])
LIMIT_MARGIN_DEG = 3.0


# ── settings ──────────────────────────────────────────────────────────────

def load_settings(path: Path) -> dict:
    s = json.loads(path.read_text(encoding="utf-8"))
    for k in ("looks", "left", "camera_mount_correction", "glove_mm", "offsets", "clearance_mm"):
        if k not in s:
            raise SystemExit(f"{path}: no {k!r}")
    return s


# ── the robot ─────────────────────────────────────────────────────────────

def _sample(mesh, seed=0):
    import trimesh
    n = int(max(50, mesh.area / SPACING_M ** 2))
    p, fi = trimesh.sample.sample_surface(mesh, n, seed=seed)
    return np.asarray(p), np.asarray(mesh.face_normals[fi])


@lru_cache(maxsize=None)
def robot_points() -> dict:
    """{link: points in the link frame} of every visual mesh but the camera's own."""
    import trimesh
    from alix_workspace.collision import RobotCollisionModel
    rcm = RobotCollisionModel.from_file(str(vendor_paths.URDF), "visual")
    out: dict = {}
    for e in rcm.local_meshes(link_filter=lambda ln: not any(c in ln for c in CAMERA_LINKS), max_faces=4000):
        m = trimesh.Trimesh(e["vertices"], e["faces"], process=False)
        if m.area > 0:
            p, _ = _sample(m)
            out[e["link"]] = np.vstack([out[e["link"]], p]) if e["link"] in out else p
    return out


def links(right: dict, left: dict) -> dict:
    v, _ = robot_fk.joint_values({"right": right, "left": left})
    return robot_fk.model().link_world_transforms(v)


def robot_world(L: dict, glove_m: float) -> tuple[np.ndarray, np.ndarray]:
    """(every robot point, the right forearm and hand's points) in base_link; the hand pushed out by the glove."""
    rest, hand, arm = [], [], []
    for ln, p in robot_points().items():
        T = L.get(ln)
        if T is None:
            continue
        w = p @ T[:3, :3].T + T[:3, 3]
        (hand if ln.startswith(HAND_PREFIX) else rest).append(w)
        if ln.startswith(ARM_PREFIX) and not ln.startswith(HAND_PREFIX):
            arm.append(w)
    hand = np.vstack(hand)
    if glove_m:
        c = hand.mean(0); d = hand - c; n = np.linalg.norm(d, axis=1, keepdims=True)
        hand = c + d * (1 + glove_m / np.maximum(n, 1e-6))
    return np.vstack(rest + [hand]), np.vstack(arm + [hand])


def camera_frames(L: dict, corr: dict) -> tuple[np.ndarray, np.ndarray]:
    """(left imager = depth optical, right imager) in base_link, the camera moved by the mount correction: mm and deg
    in camera_link's own frame (x out of the lens, y to the camera's left, z up), the whole camera as one body."""
    from scipy.spatial.transform import Rotation
    C = np.eye(4)
    C[:3, :3] = Rotation.from_euler("xyz", [corr.get(k, 0.0) for k in ("roll_deg", "pitch_deg", "yaw_deg")], degrees=True).as_matrix()
    C[:3, 3] = [corr.get(k, 0.0) / 1000.0 for k in ("x_mm", "y_mm", "z_mm")]
    Tcl = L["camera_link"]
    move = Tcl @ C @ np.linalg.inv(Tcl)
    return move @ L["camera_depth_optical_frame"], move @ L["camera_infra2_optical_frame"]


# ── the commode ───────────────────────────────────────────────────────────

@lru_cache(maxsize=None)
def commode(fid: str, phase: str) -> dict:
    """The commode at its scene place in base_link: points, normals, and the targets: the front outline seen from
    above (indices, and which half: +1 the robot's left, -1 its right) and the front face."""
    import trimesh
    sp = fixtures.spec(fid)
    pts, nrm = [], []
    for i, p in enumerate(sp["parts"]):
        url = (p.get("state_meshes") or {}).get(phase) or p.get("mesh")
        path = fixtures.mesh_path(fid, url.rsplit("/", 1)[-1]) if url else None
        if path is None:
            continue
        m = trimesh.load(path, force="mesh")
        m.apply_scale(np.asarray(p.get("scale") or [1, 1, 1], float))
        if np.abs(m.vertices).max() > 10:
            m.apply_scale(0.001)
        m.apply_transform(np.asarray(p["matrices"][phase], float).reshape(4, 4))
        a, n = _sample(m, seed=i)
        pts.append(a); nrm.append(n)
    P, N = np.vstack(pts), np.vstack(nrm)
    front = P[:, 0].min()
    # the outline a camera above sees is the edge of the TOPMOST surface seen from straight above (a 4 mm height map),
    # not the outermost points: those are on walls facing away, or on the bowl's rim under the lid's rounded edge
    cell = np.floor(P[:, :2] / 0.004).astype(int)
    key = cell[:, 0] * 100000 + cell[:, 1]
    _, inv = np.unique(key, return_inverse=True)
    top_z = np.full(inv.max() + 1, -np.inf)
    np.maximum.at(top_z, inv, P[:, 2])
    on_top = P[:, 2] >= top_z[inv] - 0.005
    upper = np.where(on_top & (N[:, 2] > 0.3) & (P[:, 2] > P[:, 2].max() - 0.06) & (P[:, 0] < front + FRONT_BAND_M))[0]
    outline = set()
    for y0 in np.arange(P[:, 1].min(), P[:, 1].max(), 0.01):            # the nearest point in each 10 mm of y
        k = upper[(P[upper, 1] >= y0) & (P[upper, 1] < y0 + 0.01)]
        if len(k):
            outline.add(int(k[np.argmin(P[k, 0])]))
    for x0 in np.arange(front, front + FRONT_BAND_M, 0.01):             # the outermost each side in each 10 mm of x
        k = upper[(P[upper, 0] >= x0) & (P[upper, 0] < x0 + 0.01)]
        if len(k):
            outline.add(int(k[np.argmax(P[k, 1])])); outline.add(int(k[np.argmin(P[k, 1])]))
    outline = np.array(sorted(outline))
    # the edge the camera sees lies a little inside the outline (a rounded edge curves away from a camera looking out
    # over it): each outline point's BAND = the top surface within EDGE_BAND_M of it, seen when EDGE_SEEN of it is
    from scipy.spatial import cKDTree
    top = np.where(on_top & (P[:, 2] > P[:, 2].max() - 0.06))[0]
    near = cKDTree(P[top, :2]).query_ball_point(P[outline, :2], EDGE_BAND_M)
    band = np.concatenate([top[n] for n in near]); owner = np.concatenate([np.full(len(n), i) for i, n in enumerate(near)])
    face = np.where((N[:, 0] < -0.5) & (P[:, 0] < front + 0.10) & (P[:, 2] > 0.10))[0]
    return dict(P=P, N=N, front_x=float(front), outline=outline, half=np.sign(P[outline, 1]).astype(int), face=face,
                band=band, owner=owner)


def edge_seen(cams, robot_zb, P, cm) -> np.ndarray:
    """Per outline point: whether the camera sees the commode's edge there (EDGE_SEEN of its band seen)."""
    s = seen(cams, robot_zb, P, cm["band"])
    n = np.bincount(cm["owner"], minlength=len(cm["outline"]))
    k = np.bincount(cm["owner"], weights=s.astype(float), minlength=len(cm["outline"]))
    return k >= EDGE_SEEN * np.maximum(n, 1)


def moved(dx_mm: float, dy_mm: float, dyaw_deg: float) -> np.ndarray:
    """The commode's move in base_link: turned about base_link's origin, then shifted."""
    c, s = math.cos(math.radians(dyaw_deg)), math.sin(math.radians(dyaw_deg))
    T = np.eye(4); T[:2, :2] = [[c, -s], [s, c]]; T[:2, 3] = [dx_mm / 1000.0, dy_mm / 1000.0]
    return T


def offsets(s: dict) -> list:
    xy, yaw = float(s["offsets"]["xy_mm"]), float(s["offsets"]["yaw_deg"])
    return [(dx, dy, dz) for dx in (-xy, 0.0, xy) for dy in (-xy, 0.0, xy) for dz in (-yaw, 0.0, yaw)]


# ── seeing ────────────────────────────────────────────────────────────────

def project(T: np.ndarray, P: np.ndarray):
    inv = np.linalg.inv(T)
    C = P @ inv[:3, :3].T + inv[:3, 3]
    z = C[:, 2]
    K = KD
    with np.errstate(divide="ignore", invalid="ignore"):
        return K["fx"] * C[:, 0] / z + K["cx"], K["fy"] * C[:, 1] / z + K["cy"], z


KD = dict(fx=432.665, fy=432.665, cx=420.213, cy=237.487)           # the lab's D435 depth stream (13 Nov records)


def zbuffer(u, v, z) -> np.ndarray:
    import cv2
    w, h = W // STRIDE, H // STRIDE
    ok = (z > 0.1) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
    idx = (v[ok] // STRIDE).astype(int) * w + (u[ok] // STRIDE).astype(int)
    zb = np.full(w * h, 99.0, np.float32)
    np.minimum.at(zb, idx, z[ok].astype(np.float32))
    return cv2.erode(zb.reshape(h, w), np.ones((3, 3), np.uint8))   # close the holes between samples


def seen(cams, robot_zb, P, targets) -> np.ndarray:
    """Which target points both imagers see: inside the image, nothing nearer (robot or commode) at their pixel."""
    ok = np.ones(len(targets), bool)
    for T, rzb in zip(cams, robot_zb):
        u, v, z = project(T, P)
        zb = np.minimum(rzb, zbuffer(u, v, z))
        ut, vt, zt = u[targets], v[targets], z[targets]
        inside = (zt > 0.1) & (ut >= MARGIN_PX) & (ut < W - MARGIN_PX) & (vt >= MARGIN_PX) & (vt < H - MARGIN_PX)
        iu = np.clip(np.nan_to_num(ut // STRIDE).astype(int), 0, zb.shape[1] - 1)
        iv = np.clip(np.nan_to_num(vt // STRIDE).astype(int), 0, zb.shape[0] - 1)
        ok &= inside & (zt <= zb[iv, iu] + TOL_M)
    return ok


def evaluate(look: dict, s: dict, offs: list | None = None) -> dict:
    """One look: per commode offset, the share of each outline half and of the face seen, and the arm's clearance."""
    from scipy.spatial import cKDTree
    cm = commode(s.get("fixture", "commode_c"), s.get("phase", "lid_closed"))
    L = links(look, s["left"])
    cams = camera_frames(L, s["camera_mount_correction"])
    robot, arm = robot_world(L, s["glove_mm"] / 1000.0)
    robot_zb = [zbuffer(*project(T, robot)) for T in cams]
    tree = cKDTree(cm["P"])
    rows = []
    for off in (offs if offs is not None else offsets(s)):
        M = moved(*off)
        P = cm["P"] @ M[:3, :3].T + M[:3, 3]
        o = edge_seen(cams, robot_zb, P, cm)
        f = seen(cams, robot_zb, P, cm["face"])
        if len(cm["face"]):
            to_cam = cams[0][:3, 3] - P[cm["face"]]
            cosang = np.einsum("ij,ij->i", cm["N"][cm["face"]] @ M[:3, :3].T, to_cam) / np.linalg.norm(to_cam, axis=1)
            f &= cosang > math.cos(math.radians(FACE_MAX_DEG))
        inv = np.linalg.inv(M)
        d, _ = tree.query(arm @ inv[:3, :3].T + inv[:3, 3], distance_upper_bound=1.0)
        rows.append(dict(offset=off, left=float(o[cm["half"] > 0].mean()), right=float(o[cm["half"] < 0].mean()),
                         face=float(f.mean()) if len(f) else 0.0, clear_mm=float(d.min() * 1000)))
    worst = min(min(r["left"], r["right"]) for r in rows)
    clear = min(r["clear_mm"] for r in rows)
    cam = cams[0][:3, 3]
    return dict(rows=rows, outline_worst=round(worst, 3), face_worst=round(min(r["face"] for r in rows), 3),
                face_nominal=round(next(r["face"] for r in rows if r["offset"] == (0.0, 0.0, 0.0)) if any(
                    r["offset"] == (0.0, 0.0, 0.0) for r in rows) else rows[0]["face"], 3),
                clear_mm=round(clear, 1), camera_mm=[round(float(c) * 1000, 1) for c in cam],
                passes=bool(worst >= MIN_OUTLINE and clear >= s["clearance_mm"]))


# ── nearby looks ──────────────────────────────────────────────────────────

def nearby(base: dict) -> list[dict]:
    """The base look with one or two of pole, J1, J4, J5, J6, J7 changed, within the limits."""
    from alix_studio_lite.server.hand_eye_cal import limits_deg
    lo, hi = limits_deg()
    keys = list(CHANGES)
    out = []
    for n in (1, 2):
        for ks in itertools.combinations(keys, n):
            for vals in itertools.product(*(CHANGES[k] for k in ks)):
                q = list(map(float, base["q_deg"])); pole = float(base["pole_mm"])
                for k, d in zip(ks, vals):
                    if k == "pole_mm":
                        pole += d
                    else:
                        q[int(k[1]) - 1] += d
                if not 0.0 <= pole <= 315.0:
                    continue
                if any(a < l + LIMIT_MARGIN_DEG or a > h - LIMIT_MARGIN_DEG for a, l, h in zip(q, lo, hi)):
                    continue
                out.append(dict(base["look"], q_deg=[round(a, 3) for a in q], pole_mm=pole,
                                changed={k: d for k, d in zip(ks, vals)}))
    return out


def search(s: dict, top: int, only: str | None = None) -> list[dict]:
    nominal = [(0.0, 0.0, 0.0)]
    found = []
    for name, look in s["looks"].items():
        if only and name != only:
            continue
        base = dict(look=look, q_deg=look["q_deg"], pole_mm=look["pole_mm"])
        cands = nearby(base)
        print(f"{name}: {len(cands)} nearby looks", flush=True)
        t = time.time()
        for c in cands:
            look_c = dict(q_deg=c["q_deg"], pole_mm=c["pole_mm"], hand=look.get("hand"))
            e = evaluate(look_c, s, nominal)
            found.append(dict(base=name, changed=c["changed"], q_deg=c["q_deg"], pole_mm=c["pole_mm"], hand=look.get("hand"),
                              screen=min(e["rows"][0]["left"], e["rows"][0]["right"]), clear0=e["clear_mm"]))
        print(f"  screened in {time.time() - t:.0f} s", flush=True)
    found = [f for f in found if f["screen"] >= MIN_OUTLINE and f["clear0"] >= s["clearance_mm"]]
    found.sort(key=lambda f: (len(f["changed"]), -f["screen"]))
    out = []
    for f in found[: max(top * 8, 40)]:
        e = evaluate(dict(q_deg=f["q_deg"], pole_mm=f["pole_mm"], hand=f["hand"]), s)
        out.append(dict(f, **{k: e[k] for k in ("outline_worst", "face_worst", "face_nominal", "clear_mm", "camera_mm", "passes")}))
    out.sort(key=lambda f: (not f["passes"], len(f["changed"]), sum(abs(v) / (10.0 if k == "pole_mm" else 1.0)
                                                                     for k, v in f["changed"].items()), -f["outline_worst"]))
    return out


# ── pictures ──────────────────────────────────────────────────────────────

def picture(look: dict, s: dict, out: Path, frame: str | None = None, title: str = "") -> None:
    """The look's depth view (the model, or a recorded frame), the front outline drawn: green seen, red hidden."""
    import cv2
    cm = commode(s.get("fixture", "commode_c"), s.get("phase", "lid_closed"))
    L = links(look, s["left"])
    cams = camera_frames(L, s["camera_mount_correction"])
    robot, _ = robot_world(L, s["glove_mm"] / 1000.0)
    robot_zb = [zbuffer(*project(T, robot)) for T in cams]
    ok = edge_seen(cams, robot_zb, cm["P"], cm)
    if frame:
        depth = np.load(frame + "_depth.npy").astype(float)
        depth = depth / 1000.0 if depth.max() > 50 else depth
    else:
        u, v, z = project(cams[0], np.vstack([robot, cm["P"]]))
        depth = cv2.resize(zbuffer(u, v, z), (W, H), interpolation=cv2.INTER_NEAREST).astype(float)
        depth[depth > 50] = 0
    x = np.clip((depth - 0.2) / 0.8, 0, 1)
    img = cv2.applyColorMap((255 * (1 - x)).astype(np.uint8), cv2.COLORMAP_JET)
    img[depth <= 0.1] = 0
    u, v, _ = project(cams[0], cm["P"][cm["outline"]])
    for uu, vv, good in zip(u, v, ok):
        if np.isfinite(uu) and 0 <= uu < W and 0 <= vv < H:
            cv2.circle(img, (int(uu), int(vv)), 3, (0, 200, 0) if good else (0, 0, 255), -1)
    cv2.putText(img, title, (8, 20), 0, 0.5, (255, 255, 255), 1)
    cv2.putText(img, "front outline of the commode at its scene place: green seen by both imagers, red hidden",
                (8, H - 10), 0, 0.42, (255, 255, 255), 1)
    cv2.imwrite(str(out), img)


# ── main ──────────────────────────────────────────────────────────────────

def _line(e: dict) -> str:
    return (f"outline seen, worst half over the offsets {e['outline_worst'] * 100:.0f} % (need {MIN_OUTLINE * 100:.0f}); "
            f"front face {e['face_nominal'] * 100:.0f} % at the scene place; arm clear by {e['clear_mm']:.0f} mm; "
            f"camera at {e['camera_mm']} mm; {'PASSES' if e['passes'] else 'does not pass'}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("what", choices=("check", "search"))
    ap.add_argument("--settings", type=Path, default=SETTINGS)
    ap.add_argument("--look", help="check or search around only this look of the settings (default: every look)")
    ap.add_argument("--frame", help="check: draw on this recorded frame (a check record's path without .json)")
    ap.add_argument("--top", type=int, default=5)
    ap.add_argument("--out", type=Path, default=ROOT / "docs/camera_offset" / f"{dt.date.today():%Y-%m-%d}_front_look")
    a = ap.parse_args(argv)
    s = load_settings(a.settings)
    if a.frame:            # a recorded frame: its own arms (joints, poles, hands), so the model is drawn as it stood
        arms = json.loads(Path(a.frame + ".json").read_text(encoding="utf-8"))["context"]["arms"]
        s = dict(s, left=arms["left"], looks={"frame": arms["right"]})
    a.out.mkdir(parents=True, exist_ok=True)
    if a.what == "check":
        res = {}
        for name, look in s["looks"].items():
            if a.look and name != a.look:
                continue
            e = evaluate(look, s)
            res[name] = e
            print(f"{name}: {_line(e)}")
            picture(look, s, a.out / f"check_{name}.png", a.frame, f"{name}: pole {look['pole_mm']:.0f} mm")
        (a.out / "check.json").write_text(json.dumps(dict(settings=s, results=res), indent=1), encoding="utf-8")
    else:
        res = search(s, a.top, a.look)
        for i, f in enumerate(res[: a.top], 1):
            ch = ", ".join(f"{k} {v:+g}" for k, v in f["changed"].items())
            print(f"{i}. from {f['base']}, {ch}: {_line(f)}")
            look = dict(q_deg=f["q_deg"], pole_mm=f["pole_mm"], hand=f["hand"])
            picture(look, s, a.out / f"search_{i}.png", None, f"{i}. from {f['base']}: {ch}")
        (a.out / "search.json").write_text(json.dumps(dict(settings=s, found=res), indent=1), encoding="utf-8")
    print(f"written: {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
