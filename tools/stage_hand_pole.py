#!/usr/bin/env python3
"""Move one arm's hand and pole to where a Program starts, before it runs (the user, 9 Dec 2026: "before run with
RealMan, collect the hand and pole values and apply them; move the hand and pole before running the program; the hand
only 3 poses: cleaning pose, grip and all open").

    .venv/bin/python tools/stage_hand_pole.py --side right --pole 150 --hand CLEANING
    .venv/bin/python tools/stage_hand_pole.py --side left --ip 192.168.1.10 --pole 120 --hand GRIP

The Program Offset page (tools/program_offset.py --ui) runs this before every run. It uses ALIX's own pole and hand
code, the same Lite moves them with (vendor/alix/.../alix_dispatch/peripherals.py: Pole, HandModbus):

- the hand is sent first and moves while the pole travels (as Lite's pole_and_hand does), then it is confirmed:
  arrived (every finger within 15 counts) or settled (stopped moving, e.g. closed on a tool);
- the pole at 100 % (Lite's speed), done when it stands idle within 5 mm of the height and its travel time has run out;
- Ctrl+C (the page's STOP): the pole is stopped where it is and the hand frozen where it is.

The hand poses are Lite's (src/alix_studio_lite/server/staging.py PRESETS), six channels 0-1000 (1000 = open), in the
order little, ring, middle, index, thumb bend, thumb turn. Exit code 0 only when both arrived.
"""
from __future__ import annotations

import argparse
import ipaddress
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ALIX = ROOT / "vendor" / "alix"
SDK = ALIX / "external" / "butterfli-realman-alix" / "Python"
for p in (ALIX / "core/python/alix_dispatch/src", SDK):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

#: Lite's hand presets (staging.py PRESETS)
HAND_POSES = {
    "CLEANING": ("Cleaning pose", [1000, 1000, 1000, 1000, 0, 1000]),     # fingers open, thumb bent
    "GRIP": ("Grip", [0, 0, 0, 0, 150, 1000]),
    "OPEN": ("All open", [1000, 1000, 1000, 1000, 1000, 1000]),
}
ARM_IPS = {"left": "192.168.1.10", "right": "192.168.1.103"}
PORT = 8080
POLE_MAX_MM = 315.0                    # the pole's full stroke
POLE_SPEED_PCT = 100                   # Lite's pole speed (the owner, 27 Oct)


def say(text: str) -> None:
    print(text, flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--side", choices=["left", "right"], required=True)
    ap.add_argument("--ip", help="the arm's controller (default: left 192.168.1.10, right 192.168.1.103)")
    ap.add_argument("--pole", type=float, required=True, help="pole height, mm (0 to 315)")
    ap.add_argument("--hand", choices=sorted(HAND_POSES), required=True, help="CLEANING, GRIP or OPEN")
    a = ap.parse_args(argv)
    ip = a.ip or ARM_IPS[a.side]
    ipaddress.IPv4Address(ip)
    if not 0.0 <= a.pole <= POLE_MAX_MM:
        say(f"** the pole height must be 0 to {POLE_MAX_MM:.0f} mm, not {a.pole:g}")
        return 2
    name, counts = HAND_POSES[a.hand]

    from Robotic_Arm.rm_ctypes_wrap import rm_thread_mode_e
    from Robotic_Arm.rm_robot_interface import RoboticArm
    from alix_dispatch import peripherals

    say(f"{a.side.upper()} arm ({ip}): pole to {a.pole:.0f} mm, hand to {name} {counts}")
    robot = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
    handle = robot.rm_create_robot_arm(ip, PORT, 3)
    if getattr(handle, "id", -1) == -1:
        say(f"** no connection to the {a.side} controller at {ip}:{PORT}")
        return 1
    pole = peripherals.Pole(robot, log=say)
    hand = peripherals.HandModbus(robot, a.side, log=say)
    try:
        robot.rm_set_timeout(1500)
        if hand.open() != 0:
            say("** the hand did not answer (end-port Modbus): nothing moved")
            return 1
        sent = hand.command(counts, wait=False)                      # the hand moves while the pole travels
        if not sent.get("ok"):
            say(f"** the hand refused the pose (ret={sent.get('ret')}): the pole is not moved")
            return 1
        t_hand = time.monotonic()
        pm = pole.move(a.pole / 1000.0, speed_pct=POLE_SPEED_PCT)
        pole_ok = bool(pm.get("ok"))
        final = pm.get("final_m")
        say(f"pole: {'ARRIVED' if pole_ok else 'NOT ARRIVED'} at "
            f"{'?' if final is None else f'{final * 1000:.0f}'} mm (asked {a.pole:.0f} mm)")
        # the hand: arrived (all within 15 counts) or settled (two reads within 3 counts after its stroke time)
        target = sent.get("target") or counts
        law = float(sent.get("law_s") or 1.0)
        timeout = max(3.0 * law + 1.0, 2.0)
        prev, cur, hand_ok, how = None, None, False, "timed out"
        while time.monotonic() - t_hand <= timeout:
            cur = hand.read()
            if cur is not None:
                if all(abs(x - y) <= peripherals.HAND_ARRIVE_COUNTS for x, y in zip(cur, target)):
                    hand_ok, how = True, "ARRIVED"
                    break
                if prev is not None and time.monotonic() - t_hand >= law and \
                        all(abs(x - y) <= peripherals.HAND_SETTLE_COUNTS for x, y in zip(cur, prev)):
                    hand_ok, how = True, "SETTLED (stopped short, e.g. on a tool)"
                    break
                prev = cur
            time.sleep(0.05)
        say(f"hand: {how} at {cur} (asked {name} {target})")
        if pole_ok and hand_ok:
            say("READY: hand and pole in place")
            return 0
        say("** hand or pole not in place: do not run")
        return 1
    except KeyboardInterrupt:                                        # the page's STOP
        say("** STOP: stopping the pole and freezing the hand where they are")
        pole.stop()
        hand.freeze()
        return 130
    finally:
        try:
            hand.close()
        except Exception:                                            # noqa: BLE001
            pass
        robot.rm_delete_robot_arm()


if __name__ == "__main__":
    sys.exit(main())
