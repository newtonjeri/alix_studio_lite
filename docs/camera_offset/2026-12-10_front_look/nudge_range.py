"""The front look at the UGV team's nudge limit (10 Dec feedback: nudges up to 30 mm and 3 deg).

tools/front_look.py tests a look over a 3 x 3 x 3 grid of commode moves; front_look.json's grid is +-20 mm, +-2 deg.
This runs the same check at +-30 mm, +-3 deg for each look in front_look.json and writes nudge_range.json beside it.

    PYTHONPATH=src /usr/bin/python3 docs/camera_offset/2026-12-10_front_look/nudge_range.py
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import front_look as fl  # noqa: E402

s = fl.load_settings(fl.SETTINGS)
out = {}
for xy, yaw in ((20.0, 2.0), (30.0, 3.0)):
    s["offsets"] = dict(xy_mm=xy, yaw_deg=yaw)
    for name, look in s["looks"].items():
        e = fl.evaluate(look, s)
        worst = min(e["rows"], key=lambda r: min(r["left"], r["right"]))
        out[f"{name} +-{xy:.0f} mm +-{yaw:.0f} deg"] = dict(
            passes=e["passes"], outline_worst=e["outline_worst"], clear_mm=e["clear_mm"],
            worst_offset=worst["offset"], worst_left=round(worst["left"], 3), worst_right=round(worst["right"], 3))
        print(f"{name:20s} +-{xy:.0f} mm +-{yaw:.0f} deg  passes {e['passes']!s:5s}  outline worst "
              f"{e['outline_worst']:.3f}  clear {e['clear_mm']:.0f} mm")
(HERE / "nudge_range.json").write_text(json.dumps(out, indent=1))
