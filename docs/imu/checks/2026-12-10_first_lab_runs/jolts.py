#!/usr/bin/env python3
"""The sharpest yaw jolts of the base in Program 21 (10 Dec runs) and the hands' contact force within 0.3 s of
each. Run from the Lite repo with PYTHONPATH=src. Output: jolts.txt."""
import sys, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location("imu_runs", "tools/imu_runs.py")
runs = importlib.util.module_from_spec(spec); sys.modules["imu_runs"] = runs; spec.loader.exec_module(runs)
got = {}
def keep(png, side, arm, imu, hand, steps, t0, title):
    got[side] = (arm, imu, steps, t0)
runs._timeline_png = keep
runs._timeline_html = lambda *a, **k: "skipped"
import contextlib, io
for c in ("133058", "133256"):
    got.clear()
    with contextlib.redirect_stdout(io.StringIO()):
        runs.main(["timeline", "Resources/Logs/2026-12-10", "--match", "20261210_13", "--imu",
                   f"Resources/Logs/2026-12-10/imu/{c}_s2_both", "--out", f"/tmp/jolt_{c}"])
    armL, imu, steps, t0 = got["left"]
    armR = got["right"][0]
    p21 = [w for w in steps if w["kind"] == "PROGRAM" and w["side"] == "left"][0]
    sel = (imu["t"] >= p21["t0"]) & (imu["t"] <= p21["t1"])
    yaw = imu["rates"][:, 2]
    order = np.argsort(-np.abs(yaw[sel]))
    tt = imu["t"][sel]
    shown = []
    for i in order:
        if all(abs(tt[i] - s) > 1.0 for s in shown):
            shown.append(tt[i])
        if len(shown) == 3: break
    print(c, "left Program 21 starts", round(p21["t0"] - t0, 2), "s")
    for ts in shown:
        k = np.argmin(abs(imu["t"] - ts))
        def near(arm):
            m = np.abs(arm["t"] - ts) <= 0.3
            return np.linalg.norm(arm["force"][m], axis=1).max() if m.any() else float("nan")
        print(f"   yaw {yaw[k]:+6.1f} deg/s at {ts - t0:5.2f} s ({ts - p21['t0']:5.2f} s into P21); contact within 0.3 s: LEFT {near(armL):5.1f} N, RIGHT {near(armR):5.1f} N")
