#!/usr/bin/env python3
"""Does force - zero_force (what Lite's 120 N stream cut reads, robot_real.wrist_load_n) rise when the hand is in
contact? Contact from tools/wrist_force.py; three runs with the most contact. Output: cut_check.txt."""
import sys
from pathlib import Path
import numpy as np
LITE = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(LITE / "tools"))
import wrist_force as wf
wf._lite()
L = LITE / "Resources" / "Logs"
for rel in ["2026-11-13/canfd/20261113_001814_RIGHT_s2_02_PART_2.frames.jsonl",
            "2026-11-27/canfd/20261127_205419_LEFT_s2_02_PART_2.frames.jsonl",
            "2026-11-27/canfd/20261127_205419_RIGHT_s2_02_PART_2.frames.jsonl"]:
    res = wf.analyse(wf.read_feed(L / rel), 150.0)
    fd = res["feed"]
    mag = np.linalg.norm(res["force"], axis=1)
    d = fd["raw"][:, :3] - fd["zero"][:, :3]
    dm = np.linalg.norm(d - np.median(d, axis=0), axis=1)     # how far force - zero_force moves from its own run level
    hi, lo = mag > 15, mag < 2
    zm = np.linalg.norm(fd["zero"][:, :3] - np.median(fd["zero"][lo, :3], axis=0), axis=1)
    print(rel[-50:], f"frames contact>15N {hi.sum()}: |d - run level| median {np.median(dm[hi]):.1f} N vs {np.median(dm[lo]):.1f} at <2N;",
          f"zero_force moves {np.median(zm[hi]):.1f} vs {np.median(zm[lo]):.1f}; corr(contact, dm) {np.corrcoef(mag, dm)[0,1]:.2f}")
