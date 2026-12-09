#!/usr/bin/env python3
"""The wrist sensor's fit (tools/wrist_force.py) on one S2 run a day, both arms: 7, 13, 24 and 27 Nov.

    python3 docs/wrist_force/checks/2026-12-08_eight_s2_runs/run_fits.py

Writes fits.txt (each feed's report), fits.json (the fits) and fits.md (the table in docs/wrist_force/README.md)
next to this file. Reads Resources/Logs only."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LITE = HERE.parents[3]
sys.path.insert(0, str(LITE / "tools"))
import wrist_force as wf  # noqa: E402

RUNS = ["2026-11-07/canfd/20261107_114031_{}_s2_02_PART_2.frames.jsonl",
        "2026-11-13/canfd/20261113_001814_{}_s2_02_PART_2.frames.jsonl",
        "2026-11-24/canfd/20261124_190616_{}_s2_02_PART_2.frames.jsonl",
        "2026-11-27/canfd/20261127_205419_{}_s2_02_PART_2.frames.jsonl"]


def main() -> int:
    wf._lite()
    text, fits, rows = [], [], []
    for pattern in RUNS:
        for side in ("LEFT", "RIGHT"):
            path = LITE / "Resources" / "Logs" / pattern.format(side)
            res = wf.analyse(wf.read_feed(path), 150.0)
            text += wf.describe(res) + [""]
            f, c = res["fit"], res["check"]
            mag = np.linalg.norm(res["force"], axis=1)
            cc = res["controller_comp_n"]
            fits.append(dict(feed=path.name, fit=f, check=c, spikes=res["feed"]["spikes"], controller_comp_n=cc,
                             contact_n=dict(median=float(np.median(mag)), p95=float(np.percentile(mag, 95)),
                                            max=float(mag.max()))))
            rows.append(f"| {path.name[:15]} | {side} | {f['turn_deg']:.1f} | {f['turn_margin']:.1f} | "
                        f"{f['weight_n']:.1f} | {c['weight_n']:.1f} | " if c else
                        f"| {path.name[:15]} | {side} | {f['turn_deg']:.1f} | {f['turn_margin']:.1f} | "
                        f"{f['weight_n']:.1f} | - | ")
            rows[-1] += (f"{1000 * np.linalg.norm(f['lever_m']):.0f} | {max(f['resid_sd_n']):.2f} | "
                         f"{np.median(mag):.1f} | {np.percentile(mag, 95):.1f} | {mag.max():.0f} | "
                         f"{cc['p95'] - cc['p5']:.1f} | {res['feed']['spikes']} |")
            print(rows[-1], flush=True)
    head = ("| Run | Arm | Turn (deg) | Turn margin (x) | Hand weight (N) | Still-only check (N) | Lever (mm) | "
            "Left over, sd (N) | Contact median (N) | Contact p95 (N) | Contact max (N) | force - zero_force, "
            "p5 to p95 spread (N) | Glitch frames |\n|" + "---|" * 13)
    (HERE / "fits.md").write_text(head + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
    (HERE / "fits.txt").write_text("\n".join(text), encoding="utf-8")
    (HERE / "fits.json").write_text(json.dumps(fits, indent=1, default=float), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
