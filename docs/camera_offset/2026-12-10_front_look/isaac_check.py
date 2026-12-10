"""The front looks in Isaac Sim: an independent renderer of the same URDF scene (ALIX's isaac_camera_server.py of 2 Nov,
the colour camera with its depth, the commode moved rigidly). Each look at the commode's scene place and ten places
around it; the front edge judged on Isaac's depth with front_look's own rule (an outline point's band seen when its
points lie at Isaac's depth at their pixels, within 12 mm). Isaac's colour camera sees a narrower field than the depth
camera, and its depth has no stereo shadow: it checks framing and line of sight, not the D435's shadow.

    (Isaac server on 127.0.0.1:18911, see isaac_camera_server.py's header)
    PYTHONPATH=src /usr/bin/python3 docs/camera_offset/2026-12-10_front_look/isaac_check.py OUT_DIR
"""
import importlib.util
import json
import math
import socket
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("front_look", ROOT / "tools/front_look.py")
fl = importlib.util.module_from_spec(spec); spec.loader.exec_module(fl)
from alix_studio_lite.server import robot_fk  # noqa: E402

MIDDLE = np.array([0.735, 0.0])          # Isaac turns the commode about its middle; front_look about base_link
OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
s = fl.load_settings(fl.SETTINGS)
cm = fl.commode(s.get("fixture", "commode_c"), s.get("phase", "lid_closed"))
PLACES = [(0, 0, 0), (-20, 0, 0), (20, 0, 0), (0, -20, 0), (0, 20, 0), (-20, -20, 0), (20, 20, 0), (-20, 20, 0),
          (20, -20, 0), (0, 0, -2), (0, 0, 2)]
LOOKS = ("inspection_pose_4", "front_look", "inspection_pose_1")
f = socket.create_connection(("127.0.0.1", 18911)).makefile("rw")


def isaac_move(dx, dy, dyaw):
    """front_look's move (turn about base_link, then shift) as Isaac's (turn about MIDDLE, then shift), mm and deg."""
    t = math.radians(dyaw); R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    sh = np.array([dx, dy]) / 1000.0 + R @ MIDDLE - MIDDLE
    return [sh[0] * 1000.0, sh[1] * 1000.0, 0.0, dyaw]


rows, cam_check = [], {}
for name in LOOKS:
    look = s["looks"][name]
    values, _ = robot_fk.joint_values({"right": look, "left": s["left"]})
    L = robot_fk.model().link_world_transforms(values)
    for place in PLACES:
        tag = f"{name}_{place[0]:+d}_{place[1]:+d}_{place[2]:+d}"
        f.write(json.dumps(dict(joints={k: float(v) for k, v in values.items()}, lid_deg=0.0, seat_deg=0.0,
                                move=isaac_move(*place), name=tag)) + "\n"); f.flush()
        rep = json.loads(f.readline())
        if not rep.get("ok"):
            raise SystemExit(f"Isaac could not render {tag}: {rep.get('error')}")
        z = np.load(rep["npz"]); depth = z["depth_m"]; K = rep["intrinsics"]; T = np.array(rep["camera_to_base"])
        if name not in cam_check:
            cam_check[name] = round(float(np.abs(T[:3, 3] - L["camera_color_optical_frame"][:3, 3]).max() * 1000), 2)
        M = fl.moved(*place)
        P = cm["P"][cm["band"]] @ M[:3, :3].T + M[:3, 3]
        inv = np.linalg.inv(T); C = P @ inv[:3, :3].T + inv[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = K["fx"] * C[:, 0] / C[:, 2] + K["cx"]; v = K["fy"] * C[:, 1] / C[:, 2] + K["cy"]
        w, h = K["width"], K["height"]
        inside = (C[:, 2] > 0.1) & (u >= 10) & (u < w - 10) & (v >= 10) & (v < h - 10)
        d = np.full(len(P), np.nan)
        d[inside] = depth[v[inside].astype(int), u[inside].astype(int)]
        ok = inside & (np.abs(d - C[:, 2]) < 0.012)
        n = np.bincount(cm["owner"], minlength=len(cm["outline"]))
        k = np.bincount(cm["owner"], weights=ok.astype(float), minlength=len(cm["outline"]))
        edge = k >= fl.EDGE_SEEN * np.maximum(n, 1)
        left, right = float(edge[cm["half"] > 0].mean()), float(edge[cm["half"] < 0].mean())
        rows.append(dict(look=name, place=place, left=round(left, 3), right=round(right, 3)))
        print(f"{tag:34s} left {left * 100:5.1f} %  right {right * 100:5.1f} %", flush=True)
        if place == (0, 0, 0):
            import cv2
            img = cv2.cvtColor(z["rgb"], cv2.COLOR_RGB2BGR)
            Q = cm["P"][cm["outline"]] @ M[:3, :3].T + M[:3, 3]; Cq = Q @ inv[:3, :3].T + inv[:3, 3]
            for (x, y, zz), good in zip(Cq, edge):
                if zz > 0.1:
                    uu, vv = K["fx"] * x / zz + K["cx"], K["fy"] * y / zz + K["cy"]
                    if 0 <= uu < w and 0 <= vv < h:
                        cv2.circle(img, (int(uu), int(vv)), 5, (0, 200, 0) if good else (0, 0, 255), -1)
            cv2.putText(img, f"Isaac Sim, colour camera: {name}, pole {look['pole_mm']:.0f} mm", (12, 30), 0, 0.9, (255, 255, 255), 2)
            cv2.putText(img, "front edge at the scene place: green seen, red hidden or out of view", (12, h - 16), 0, 0.8, (255, 255, 255), 2)
            cv2.imwrite(str(OUT / f"isaac_{name}.png"), img)
f.write(json.dumps({"quit": True}) + "\n"); f.flush()
summary = {name: dict(worst=min(min(r["left"], r["right"]) for r in rows if r["look"] == name),
                      camera_vs_lite_fk_mm=cam_check[name]) for name in LOOKS}
(OUT / "isaac_check.json").write_text(json.dumps(dict(places_mm_deg=PLACES, rows=rows, summary=summary), indent=1))
for name, v in summary.items():
    print(f"{name}: worst half {v['worst'] * 100:.0f} %; Isaac's camera vs Lite's model {v['camera_vs_lite_fk_mm']} mm")
