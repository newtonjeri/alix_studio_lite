#!/usr/bin/env python3
"""23 Oct: the drag the 120 N stream cut was set for (robot_real.FORCE_CUT_N: "the way back dragged the seat at
160 N"). Per feed file of that day: how far force - zero_force (what the cut reads) and zero_force moved.
Output: oct23_check.txt."""
from pathlib import Path
import json, glob
LITE = Path(__file__).resolve().parents[4]
import numpy as np
rows = []
for path in sorted(glob.glob(str(LITE / "Resources/Logs/2026-10-23/canfd/*.frames.jsonl"))):
    raw, zero = [], []
    for line in open(path):
        try:
            s = (json.loads(line).get("frame") or {}).get("six_force_sensor") or {}
        except ValueError:
            continue
        if s.get("force") and s.get("zero_force"):
            raw.append(s["force"][:3]); zero.append(s["zero_force"][:3])
    if len(raw) < 10:
        continue
    raw, zero = np.array(raw) / 1000, np.array(zero) / 1000
    d = np.linalg.norm(raw - zero, axis=1)
    z = np.linalg.norm(zero, axis=1)
    rows.append((d.max(), np.ptp(d), np.ptp(z), path.split("/")[-1][:60]))
rows.sort(reverse=True)
print("files", len(rows))
for r in rows[:6]:
    print(f"|f-z| max {r[0]:6.1f}  |f-z| range {r[1]:6.1f}  |zero| range {r[2]:6.1f}  {r[3]}")
