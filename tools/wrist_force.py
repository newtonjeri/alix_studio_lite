#!/usr/bin/env python3
"""The wrist's six-axis sensor in the arms' feed, as a contact force (docs/wrist_force/README.md). Offline, on the
lab's logs: no robot.

    python3 tools/wrist_force.py fit <feed file> [--calib <feed file>] [--pole-mm 150] [--out <folder>]

What the feed holds (canfd/*.frames.jsonl, every 20 ms in S2, every 5 ms in a lid or seat stream), in 0.001 N and
0.001 N m, in the sensor's own axes (``coordinate`` 0):
- ``six_force_sensor.force``: the sensor's raw reading;
- ``six_force_sensor.zero_force``: the controller's load-compensated reading (butterfli-realman-alix
  RMDemo_ForcePointSequence: "zero_force_data (load compensated)").

Neither is the contact force as it stands. On the lab's arms both carry an offset of tens to about 1,100 N that changes
between sessions (RIGHT: about 1,090 N from 25 Oct to 13 Nov, about 64 N on 24-27 Nov), and the controller's
compensation is whatever load it was told: their difference, ``force - zero_force``, is a vector of one size per run
(LEFT about 2-3 N, RIGHT 14.6 N, then 40.5 N), so a contact, which both carry alike, never shows in it.

So the contact force is worked out here from the raw reading alone, the way a sensor is compensated by hand:

    forces  = b + k P u + contact            moments = b_tau + r x (k P u) + ...

- ``u``: gravity's direction in the arm's Link7 frame, from the feed's joints through ALIX's URDF (Lite's FK); the
  sensor sits between Link7 and the hand, so it turns with Link7;
- ``b``, ``b_tau``: the sensor's offsets; ``k``: the hand's weight (N); ``r``: the hand's lever (m);
- ``P``: the sensor's axes, the vendor's flange axes (Link7's: Link7 moved 2.8 mm along z is the vendor's Arm_Tip)
  turned about the flange's axis by an angle searched per run. Free fits on six lab runs put the sensor's z axis
  within 1-9 deg of the flange's in every one; its turn came out 0 deg on some days and 180 deg on others, decisively
  each time, so it is found per run rather than assumed;
- fitted on the frames where the hand hardly accelerates (the wrist turns every way in them, and its inertia stays
  under 0.5 N), with robust (Huber) weights, so the frames in contact weigh little. The still moments alone are fitted
  too, as a check.

The contact force is then turned into base_link: the force the surroundings put on the hand, in N. The hand's own
inertia (its mass times its acceleration, from FK) is given beside it for comparison: it is not taken off.

With ``--calib`` (a feed of the wrist held still in several directions, no contact: the lab's still-pose test), k, P
and r come from that feed and only the offsets are taken from each run's own still moments (they change between
sessions).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parent
LITE_ROOT = TOOLS.parent
G = 9.80665
STILL_DEG_S = 0.2            #: the arm is still when no joint moves faster than this (as tools/imu_runs.py)
STILL_MIN_S = 1.0            #: ... for at least this long
SETTLE_S = 0.3               #: and this much after it stops is left out (the hand may still swing)
HUBER_K = 1.5                #: the robust fit's knee, in units of the residuals' spread
ACC_LOWPASS_HZ = 5.0         #: the hand's acceleration (from FK) is read below this
ACC_FREE_M_S2 = 0.5          #: frames where Link7 accelerates less than this are fitted (the hand's inertia under 0.5 N)
SPIKE_N = 50.0               #: a frame's force this far from the median of the 5 around it is a glitch (one or two frames;
                             #: 24 Nov LEFT: one frame of 744 N): it is given that median, and counted


def _lite() -> None:
    try:
        import alix_studio_lite  # noqa: F401
    except ImportError:
        sys.path.append(str(LITE_ROOT / "src"))
    from alix_studio_lite import vendor_paths

    vendor_paths.activate()


# ──────────────────────────────────────────────────────────────────────── the feed

def read_feed(path: Path) -> dict:
    """One feed file: t (laptop monotonic, s), q (N, 7) deg, raw and zero (N, 6) N and N m, tcp (N, 3) mm as the
    controller reports it (its own frames), and the frames that carry no sensor block left out."""
    t, q, raw, zero, tcp = [], [], [], [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            fr = d.get("frame") or {}
            js = (fr.get("joint_status") or {}).get("joint_position")
            s = fr.get("six_force_sensor") or {}
            f, z = s.get("force"), s.get("zero_force")
            if not js or len(js) != 7 or not f or len(f) < 6 or "t_mono" not in d:
                continue
            t.append(float(d["t_mono"]))
            q.append(js)
            raw.append(f[:6])
            zero.append(z[:6] if z and len(z) >= 6 else [0] * 6)
            p = (fr.get("waypoint") or {}).get("position")
            tcp.append(p[:3] if p and len(p) >= 3 else [np.nan] * 3)
    if len(t) < 10:
        raise ValueError(f"{path}: {len(t)} frame(s) with joints and the wrist sensor: too few")
    t = np.array(t)
    order = np.argsort(t, kind="stable")
    side = "left" if "_LEFT_" in path.name.upper() else "right" if "_RIGHT_" in path.name.upper() else None
    return dict(name=path.name, side=side, t=t[order], q=np.array(q, dtype=float)[order] / 1000.0,
                raw=np.array(raw, dtype=float)[order] / 1000.0, zero=np.array(zero, dtype=float)[order] / 1000.0,
                tcp=np.array(tcp, dtype=float)[order] / 1000.0)


# ──────────────────────────────────────────────────────────────────────── the arm's frames (Lite's FK)

def frames(side: str, q_deg: np.ndarray, pole_mm) -> dict:
    """Link7's rotation (N, 3, 3) and origin (N, 3) m, and the hand tip (<X>_tip_frame) (N, 3) m, all in base_link,
    with the pole at ``pole_mm`` (a number or one per frame)."""
    _lite()
    from alix_studio_lite.server import robot_fk

    m = robot_fk.model()
    pfx = robot_fk.PREFIX[side]
    q = np.atleast_2d(q_deg)
    pole = np.broadcast_to(np.asarray(pole_mm, dtype=float), (len(q),)) / 1000.0
    Q = np.column_stack([pole, np.radians(q)])
    T7 = m.fk_batch(m.chain("base_link", f"{pfx}_Link7"), Q)
    Tt = m.fk_batch(m.chain("base_link", f"{pfx}_tip_frame"), Q)
    return dict(R7=T7[:, :3, :3], p7=T7[:, :3, 3], tip=Tt[:, :3, 3])


def despike(raw: np.ndarray) -> tuple[np.ndarray, int]:
    """Frames whose force jumps SPIKE_N or more from the median of the five around them, and back: replaced by that
    median (all six axes). (cleaned, how many)."""
    if len(raw) < 5:
        return raw, 0
    from scipy.ndimage import median_filter

    med = median_filter(raw, size=(5, 1), mode="nearest")
    bad = np.abs(raw[:, :3] - med[:, :3]).max(axis=1) >= SPIKE_N
    out = raw.copy()
    out[bad] = med[bad]
    return out, int(bad.sum())


def gravity_dirs(R7: np.ndarray) -> np.ndarray:
    """(N, 3): gravity's direction (down, unit) in Link7's frame."""
    return np.einsum("nji,j->ni", R7, np.array([0.0, 0.0, -1.0]))


def still_mask(t: np.ndarray, q: np.ndarray) -> np.ndarray:
    """The frames where no joint moves faster than STILL_DEG_S, in stretches of STILL_MIN_S or more, the first
    SETTLE_S of each left out."""
    if len(t) < 3:
        return np.zeros(len(t), dtype=bool)
    v = np.abs(np.gradient(q, t, axis=0)).max(axis=1)
    slow = v < STILL_DEG_S
    out = np.zeros(len(t), dtype=bool)
    edges = np.flatnonzero(np.diff(np.concatenate([[0], slow.astype(int), [0]])))
    for a, b in zip(edges[::2], edges[1::2]):
        if t[b - 1] - t[a] >= STILL_MIN_S:
            out[a:b] = t[a:b] >= t[a] + SETTLE_S
    return out


# ──────────────────────────────────────────────────────────────────────── the fit

def _huber(X: np.ndarray, y: np.ndarray, fixed: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Huber least squares of y on X: (coefficients, weights). With ``fixed`` (the coefficients of X's columns 1..),
    only the first (the offset) is fitted."""
    w = np.ones(len(y))
    beta = None
    for _ in range(30):
        sw = np.sqrt(w)
        if fixed is None:
            beta = np.linalg.lstsq(X * sw[:, None], y * sw, rcond=None)[0]
        else:
            rest = X[:, 1:] @ fixed
            b0 = float(np.sum(w * (y - rest)) / np.sum(w))
            beta = np.r_[b0, fixed]
        r = y - X @ beta
        s = 1.4826 * float(np.median(np.abs(r - np.median(r)))) + 1e-9
        w_new = np.minimum(1.0, HUBER_K * s / np.maximum(np.abs(r), 1e-12))
        done = np.max(np.abs(w_new - w)) < 1e-4
        w = w_new
        if done:
            break
    return beta, w


def rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _forces_at(F: np.ndarray, u: np.ndarray, P: np.ndarray) -> tuple[np.ndarray, float, np.ndarray]:
    """F = b + k P u with P given, Huber: (b, k, weights per frame)."""
    n = len(F)
    A = np.zeros((3 * n, 4))
    A[0::3, 0], A[1::3, 1], A[2::3, 2] = 1.0, 1.0, 1.0
    A[:, 3] = (u @ P.T).reshape(-1)
    beta, w = _huber(A, F.reshape(-1))
    return beta[:3], float(beta[3]), w.reshape(n, 3).min(axis=1)


def _moments(Fg: np.ndarray, tau: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """tau = b_tau + r x Fg (the hand's weight on its lever r), Huber: (b_tau, r)."""
    n = len(Fg)
    A = np.zeros((3 * n, 6))
    A[0::3, 0], A[1::3, 1], A[2::3, 2] = 1.0, 1.0, 1.0
    fx, fy, fz = Fg[:, 0], Fg[:, 1], Fg[:, 2]
    # r x F = (ry fz - rz fy, rz fx - rx fz, rx fy - ry fx)
    A[0::3, 4], A[0::3, 5] = fz, -fy
    A[1::3, 3], A[1::3, 5] = -fz, fx
    A[2::3, 3], A[2::3, 4] = fy, -fx
    beta, _ = _huber(A, tau.reshape(-1))
    return beta[:3], beta[3:]


def _median_left(F: np.ndarray, u: np.ndarray, b: np.ndarray, k: float, P: np.ndarray) -> float:
    return float(np.median(np.linalg.norm(F - b - k * u @ P.T, axis=1)))


def fit(raw: np.ndarray, u: np.ndarray, mask: np.ndarray, gravity: dict | None = None) -> dict:
    """forces = b + k P u + contact and moments = b_tau + r x (k P u) + ..., fitted on the ``mask`` frames: b, b_tau
    the sensor's offsets, k the hand's weight, r its lever, and P = Rz(turn) the sensor's axes in Link7's (the vendor's
    flange axes: Link7 turned 2.8 mm along z is the vendor's Arm_Tip), turned about the flange's axis. The turn is
    searched (every 2 deg, then every 0.25 deg); ``turn_margin``: how much worse the turn 180 deg away explains the
    whole feed (its median: the frames in contact weigh little). ``gravity``: an earlier fit (the lab's still-pose test, --calib) whose k, turn and r are kept; only the
    offsets are fitted then."""
    n = int(mask.sum())
    if n < 20:
        raise ValueError(f"{n} frame(s) to fit: too few to fit the sensor's offset and the hand's weight")
    F, tau, uu = raw[mask, :3], raw[mask, 3:], u[mask]
    spread = np.linalg.svd(uu - uu.mean(axis=0), compute_uv=False) / math.sqrt(n)
    if gravity is None:
        def score(deg, whole=False):                     # fitted on the mask's frames, judged on them or the whole feed
            P = rot_z(deg)
            b, k, w = _forces_at(F, uu, P)
            return (_median_left(raw[:, :3], u, b, k, P) if whole else _median_left(F, uu, b, k, P)), deg, b, k, w
        coarse = min((score(d) for d in np.arange(0.0, 360.0, 2.0)), key=lambda c: c[0])
        fine = min((score(d % 360.0) for d in coarse[1] + np.arange(-2.0, 2.01, 0.25)), key=lambda c: c[0])
        # which way round: the turn found or 180 deg from it, judged on the whole feed (the frames in motion turn the
        # wrist further than the slow ones; a median, so the frames in contact weigh little)
        here, there = score(fine[1], True), score((fine[1] + 180.0) % 360.0, True)
        if there[0] < here[0]:
            there, here = here, min((score((there[1] + d) % 360.0) for d in np.arange(-2.0, 2.01, 0.25)),
                                    key=lambda c: c[0])
            here = score(here[1], True)
        med, turn, b, k, w = here
        margin = there[0] / max(med, 1e-9)
        if k < 0:                                         # the sensor gives the reaction: the same axes, the sign
            k, sign = -k, -1.0                            # carried in P (a reflection through the origin)
        else:
            sign = 1.0
        P = sign * rot_z(turn)
    else:
        turn, sign = float(gravity["turn_deg"]), float(gravity["sign"])
        P, k = sign * rot_z(turn), float(gravity["weight_n"])
        left = F - k * uu @ P.T
        b = np.array([_huber(np.ones((n, 1)), left[:, i], np.zeros(0))[0][0] for i in range(3)])
        r = np.linalg.norm(left - b, axis=1)
        w = np.minimum(1.0, HUBER_K * (1.4826 * np.median(r) + 1e-9) / np.maximum(r, 1e-12))
        med, margin = _median_left(F, uu, b, k, P), float("nan")
    Fg = k * uu @ P.T
    if gravity is None:
        b_tau, lever = _moments(Fg, tau)
    else:
        lever = np.asarray(gravity["lever_m"], dtype=float)
        left = tau - np.cross(lever, Fg)
        b_tau = np.array([_huber(np.ones((n, 1)), left[:, i], np.zeros(0))[0][0] for i in range(3)])
    inl = w >= 0.999
    rf = F - b - Fg
    rt = tau - b_tau - np.cross(lever, Fg)
    return dict(b=list(b) + list(b_tau), P=P.tolist(), turn_deg=float(turn), sign=sign, weight_n=float(k),
                mass_kg=float(k) / G, lever_m=lever.tolist(), frames=n, inliers=int(inl.sum()),
                spread=spread.tolist(), median_left_n=med, turn_margin=margin,
                resid_sd_n=[float(np.std(rf[inl, i])) if inl.any() else float("nan") for i in range(3)],
                resid_sd_nm=[float(np.std(rt[inl, i])) if inl.any() else float("nan") for i in range(3)],
                M_from="this feed" if gravity is None else gravity.get("M_from_name", "--calib"))


def gravity_load(u: np.ndarray, f: dict) -> np.ndarray:
    """(N, 6): what the hand's weight puts on the sensor, forces then moments, for gravity directions ``u``."""
    P, k, r = np.asarray(f["P"], dtype=float), float(f["weight_n"]), np.asarray(f["lever_m"], dtype=float)
    Fg = k * u @ P.T
    return np.column_stack([Fg, np.cross(r, Fg)])


def contact(raw: np.ndarray, u: np.ndarray, R7: np.ndarray, f: dict) -> dict:
    """The force the surroundings put on the hand, in base_link (N, 3) N, and the moments left over in the sensor's
    axes (N, 3) N m: what the fit does not explain (the offsets and the hand's weight taken off)."""
    left = raw - np.asarray(f["b"], dtype=float) - gravity_load(u, f)
    P = np.asarray(f["P"], dtype=float)
    f7 = left[:, :3] @ P                                  # P^T x, row by row: the sensor's axes to Link7's (P is
                                                          # orthogonal, its sign included)
    return dict(force=np.einsum("nij,nj->ni", R7, f7), moment=left[:, 3:], sensor=left)


def inertia(t: np.ndarray, p7: np.ndarray, mass_kg: float, lowpass: float = ACC_LOWPASS_HZ) -> np.ndarray:
    """(N, 3) N in base_link: the hand's mass times the acceleration of Link7's origin, the frames' own clock, read
    below ``lowpass`` (a feed differentiated twice is noisy). It leaves out the hand's turning."""
    if len(t) < 8:
        return np.zeros_like(p7)
    dt = float(np.median(np.diff(t)))
    grid = np.arange(t[0], t[-1] + dt / 2, dt)
    pg = np.column_stack([np.interp(grid, t, p7[:, k]) for k in range(3)])
    from scipy.signal import butter, filtfilt

    if len(grid) > 30 and lowpass < 0.5 / dt:
        bb, aa = butter(2, lowpass * 2 * dt)
        pg = filtfilt(bb, aa, pg, axis=0)
    acc = np.gradient(np.gradient(pg, dt, axis=0), dt, axis=0)
    return mass_kg * np.column_stack([np.interp(t, grid, acc[:, k]) for k in range(3)])


def analyse(feed: dict, pole_mm=150.0, gravity: dict | None = None) -> dict:
    """A feed's frames, the fit and the contact force: everything the timeline draws. The fit takes the frames where
    the hand hardly accelerates (ACC_FREE_M_S2; the wrist turns every way in them, and its inertia stays small), with
    robust weights for the ones in contact; the still moments alone are fitted too, as a check (``check``)."""
    raw, spikes = despike(feed["raw"])
    feed = dict(feed, raw=raw, spikes=spikes)
    fr = frames(feed["side"], feed["q"], pole_mm)
    u = gravity_dirs(fr["R7"])
    still = still_mask(feed["t"], feed["q"])
    acc = inertia(feed["t"], fr["p7"], 1.0)
    slow = np.linalg.norm(acc, axis=1) < ACC_FREE_M_S2
    f = fit(feed["raw"], u, slow, gravity)
    check = None
    if gravity is None and still.sum() >= 20:
        try:
            check = fit(feed["raw"], u, still)
        except ValueError:
            check = None
    c = contact(feed["raw"], u, fr["R7"], f)
    comp = np.linalg.norm(feed["raw"][:, :3] - feed["zero"][:, :3], axis=1)
    return dict(feed=feed, fit=f, check=check, still=still, slow=slow, u=u, tip_mm=fr["tip"] * 1000.0,
                force=c["force"], moment=c["moment"], inertia=f["mass_kg"] * acc,
                controller_comp_n=dict(p5=float(np.percentile(comp, 5)), p50=float(np.median(comp)),
                                       p95=float(np.percentile(comp, 95))))


def describe(res: dict) -> list[str]:
    f, feed = res["fit"], res["feed"]
    mag = np.linalg.norm(res["force"], axis=1)
    still = res["still"]
    cc = res["controller_comp_n"]
    out = [f"{feed['name']}: {len(feed['t'])} frames over {feed['t'][-1] - feed['t'][0]:.1f} s, "
           f"{int(res['slow'].sum())} with the hand hardly accelerating ({f['inliers']} of them fitted as free of "
           f"contact), {int(still.sum())} still; {feed.get('spikes', 0)} one-frame glitch(es) replaced",
           f"  hand's weight on the sensor: {f['weight_n']:.2f} N ({f['mass_kg']:.3f} kg), lever "
           f"{1000 * np.linalg.norm(f['lever_m']):.0f} mm; from {f['M_from']}",
           f"  the sensor's axes: the flange's (Link7's), turned {f['turn_deg']:.1f} deg about its axis"
           + (", the reaction's sign" if f.get("sign", 1.0) < 0 else "")
           + (f"; turned 180 deg more, they explain the whole feed {f['turn_margin']:.1f} x worse"
              + (" (NOT SETTLED: give --calib)" if f["turn_margin"] < 1.3 else "")
              if math.isfinite(f.get("turn_margin", float("nan"))) else ""),
           f"  sensor offset (N): {', '.join(f'{v:+.1f}' for v in f['b'][:3])}; (N m): "
           f"{', '.join(f'{v:+.2f}' for v in f['b'][3:])}",
           f"  left over on the frames free of contact, sd (N): {', '.join(f'{v:.2f}' for v in f['resid_sd_n'])}",
           (f"  check, the still moments alone: weight {res['check']['weight_n']:.2f} N, lever "
            f"{1000 * np.linalg.norm(res['check']['lever_m']):.0f} mm, turn {res['check']['turn_deg']:.1f} deg"
            if res.get("check") else "  check, the still moments alone: too few"),
           f"  contact force, size (N): median {np.median(mag):.2f}, still {np.median(mag[still]) if still.any() else float('nan'):.2f}, "
           f"p95 {np.percentile(mag, 95):.2f}, max {mag.max():.1f}",
           f"  the controller's own compensation, |force - zero_force| (N): p5 {cc['p5']:.1f}, p50 {cc['p50']:.1f}, "
           f"p95 {cc['p95']:.1f} (one size per run: it never carries a contact)"]
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="The wrist sensor's contact force from an arm's feed file.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    fp = sub.add_parser("fit", help="fit the sensor's offset and the hand's weight, and report the contact force")
    fp.add_argument("feed", help="a canfd/*.frames.jsonl file")
    fp.add_argument("--calib", help="a feed of the wrist held still in several directions: the hand's weight from it")
    fp.add_argument("--pole-mm", type=float, default=150.0, help="the pole's height (it does not turn the wrist)")
    fp.add_argument("--out", help="a folder to write <feed>.force_fit.json to")
    a = ap.parse_args(argv)
    gravity = None
    if a.calib:
        cal = analyse(read_feed(Path(a.calib)), a.pole_mm)
        gravity = dict(cal["fit"], M_from_name=Path(a.calib).name)
        print("\n".join(describe(cal)))
    res = analyse(read_feed(Path(a.feed)), a.pole_mm, gravity)
    print("\n".join(describe(res)))
    if a.out:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        path = out / (Path(a.feed).name.replace(".frames.jsonl", "") + ".force_fit.json")
        path.write_text(json.dumps(dict(feed=str(a.feed), fit=res["fit"], controller_comp_n=res["controller_comp_n"]),
                                   indent=1))
        print(f"written: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
