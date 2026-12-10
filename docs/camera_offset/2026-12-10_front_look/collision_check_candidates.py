"""Lite's own collision check (both arms, the project's room, the commode lid closed) on the front-look candidates:
the MoveJ from inspection pose 4 (pole 50) to each, the left arm standing as at INSPECT."""
import json, sys
from pathlib import Path
import numpy as np
from alix_studio_lite.server import robot_model, placement, collision_check, staging, hand_eye_cal as hc

root = Path("/home/newtonjeri/alix_studio_lite_ws/alix_studio_lite")
pl = json.loads((root / "Resources/Projects/Commode_C_17_10_2026/setup/placement.json").read_text())
room_d = pl.get("room"); room_d = dict(room_d, back_mm=room_d.get("back_mm", 0.0)) if room_d else None
fid = "commode_c"
scene = placement.scene(fid, room_d, None)
home = dict(robot_model.build_robot_model(Path("/tmp/claude-1000/s/367331146815/scratchpad/tip/cache"))["home"])
s = json.loads((root / "Resources/Calibration/front_look.json").read_text())
left = s["left"]
home = staging.start_values("left", home, dict(pole_mm=left["pole_mm"], hand=left["hand"], q_deg=left["q_deg"]))
p4 = s["looks"]["inspection_pose_4"]; hand = p4["hand"]
cands = {
    "pose 4 (pole 50), as run": (p4["q_deg"], 50.0),
    "pose 4, pole 200, J6 +20": ([a + (20 if i == 5 else 0) for i, a in enumerate(p4["q_deg"])], 200.0),
    "pose 4, pole 150, J6 +20": ([a + (20 if i == 5 else 0) for i, a in enumerate(p4["q_deg"])], 150.0),
    "pose 4, J4 -20, J6 +30": ([a + {3: -20, 5: 30}.get(i, 0) for i, a in enumerate(p4["q_deg"])], 50.0),
    "pose 1 (pole 150)": (s["looks"]["inspection_pose_1"]["q_deg"], 150.0),
}
print("room:", room_d)
for name, (q, pole) in cands.items():
    legs = [list(map(float, x)) for x in hc.path(p4["q_deg"], q)] or [list(map(float, q))]
    n = len(legs)
    poles = list(np.linspace(50.0, pole, n))
    arms = {"right": dict(pole=poles, hand=[hand] * n, q=legs, known=[True] * n)}
    out = collision_check.check_states([0.02 * k for k in range(n)], arms, home, scene, fid, ["lid_closed"] * n, 1400)
    ev = [e for e in out.get("events") or [] if [w for w in e.get("what") or [] if w != "bin"]]
    touched = ((out.get("contact") or {}).get("right") or {}).get("samples")
    print(f"{name}: {n} samples from pose 4; events {len(ev)}{'; hand touches the commode' if touched else ''}")
    for e in ev[:3]:
        print("   ", e.get("what"), sorted({str(p.get('object')) for p in e.get('pairs') or []})[:4])
