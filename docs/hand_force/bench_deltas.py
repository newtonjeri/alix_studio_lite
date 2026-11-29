"""Recompute the 31 Jul 2026 Inspire hand grasp-cycle numbers from the raw bench logs.

Reads the bench_hand_modbus_rtu logs (butterfli_ws, 31 Jul 2026), pairs each GRASPING line with the RELEASED line
before it, and prints per-finger force deltas (grams, FORCE_ACT register 1582) and ALIX's grasp rule
(at least 2 of little/ring/middle/index above 100 g over the released baseline).

The logs do not say what object each cycle held. A cycle whose little, ring and middle fingers all reached
10 counts or less while none of them carried more than 50 g is labelled "closed on nothing"; fingers that closed
fully under load squeezed something soft ("squeezed shut"); the rest stopped on an object ("stopped on object").

    python3 docs/hand_force/bench_deltas.py [LOG ...]
"""
import re
import sys
from pathlib import Path

DEFAULT = sorted(Path.home().glob(
    "butterfli_ws/src/butterfli-ai-ros-jazzy/butterfli_hw/bench/results/bench_hand_modbus_rtu_192.168.1.1*.log"))
NAMES = ["little", "ring", "middle", "index", "thumb_bend", "thumb_rot"]
LINE = re.compile(r"cycle (\d+) (RELEASED|GRASPING)\s+ANGLE\s+([-\d ]+)\|\s*FORCE\s+([-\d ]+)\|")
THRESHOLD_G, MIN_FINGERS = 100, 2


def main(paths):
    rows = []
    for path in paths:
        arm = {"192.168.1.10": "left", "192.168.1.11": "right"}.get(path.stem.split("_")[-1], path.stem)
        run, released = 0, None
        for line in path.read_text(errors="replace").splitlines():
            if line.startswith("# cmd:") and "--grasp-cycles" in line:
                run += 1
            m = LINE.search(line)
            if not m:
                continue
            angle = [int(v) for v in m.group(3).split()]
            force = [int(v) for v in m.group(4).split()]
            if m.group(2) == "RELEASED":
                released = (angle, force)
                continue
            base = released[1]
            delta = [f - b for f, b in zip(force, base)]
            shut = all(a <= 10 for a in angle[:3])
            free = shut and all(d <= 50 for d in delta[:3])
            kind = "closed on nothing" if free else ("squeezed shut" if shut else "stopped on object")
            loaded = sum(1 for d in delta[:4] if d > THRESHOLD_G)
            rows.append(dict(arm=arm, run=run, cycle=int(m.group(1)), base=base, angle=angle, force=force,
                             delta=delta, kind=kind, loaded=loaded))
    print(f"{len(rows)} grasp cycles. Channels: {' '.join(NAMES)}. Force in grams (FORCE_ACT 1582).")
    print("rule: grasp = at least 2 of little/ring/middle/index more than 100 g over the released reading before it\n")
    for r in rows:
        kind = r["kind"]
        verdict = "grasp" if r["loaded"] >= MIN_FINGERS else "no grasp"
        print(f"{r['arm']:5} run {r['run']} cycle {r['cycle']}  {kind:17}  released {r['base']}  "
              f"delta {r['delta']}  fingers over 100 g: {r['loaded']}/4 -> {verdict}")
    print()
    for arm in ("left", "right"):
        bases = [r["base"] for r in rows if r["arm"] == arm]
        if bases:
            spread = [max(b[i] for b in bases) - min(b[i] for b in bases) for i in range(6)]
            lo = [min(b[i] for b in bases) for i in range(6)]
            hi = [max(b[i] for b in bases) for i in range(6)]
            print(f"{arm} released readings, per channel min..max: "
                  + ", ".join(f"{n} {a}..{b}" for n, a, b in zip(NAMES, lo, hi))
                  + f"  (largest spread {max(spread[:4])} g on the four gripping fingers)")
    for kind in ("stopped on object", "squeezed shut", "closed on nothing"):
        sel = [r for r in rows if r["kind"] == kind]
        if sel:
            d = [x for r in sel for x in r["delta"][:4]]
            idx = [r["delta"][3] for r in sel]
            rot = [r["delta"][5] for r in sel]
            print(f"{kind}: {len(sel)} cycles, gripping-finger deltas {min(d)}..{max(d)} g, index {min(idx)}..{max(idx)} g, "
                  f"thumb_rot {min(rot)}..{max(rot)} g, called a grasp by the rule: "
                  f"{sum(r['loaded'] >= MIN_FINGERS for r in sel)}/{len(sel)}")


if __name__ == "__main__":
    main([Path(p) for p in sys.argv[1:]] or DEFAULT)
