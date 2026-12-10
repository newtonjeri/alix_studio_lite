# The wrist force sensor: what its fields hold, and the contact force on the hand

8 Dec 2026. Worked out offline from the lab's logs (`Resources/Logs/<day>/canfd/*.frames.jsonl`). No hardware was
run for it. Tool: `tools/wrist_force.py`; drawn on one clock with the arm's position, the fingers' force and the IMU
by `tools/imu_runs.py timeline` (`docs/imu/PLAN.md` section 5). Evidence: `checks/2026-12-08_eight_s2_runs/`.

## Short answer

- The contact force on the hand can be read from the feed, to about **0.2 to 0.6 N** of noise on frames with no
  contact, once two things are taken off the raw reading: the sensor's offset and the hand's weight. Both are fitted
  again for every run, from the run itself.
- **Neither field can be used as it is.** `force` and `zero_force` both carry offsets of tens of newtons that change
  from session to session. Their difference, `force - zero_force`, stays almost the same through a run, and the
  contact barely shows in it.
- **Lite's 120 N stream cut reads that difference** (`robot_real.wrist_load_n`, `FORCE_CUT_N`). On 23 Oct, the
  day the cut was set for ("the way back dragged the seat at 160 N"), `zero_force` moved 115 N on that way back, while
  `force - zero_force` never passed 19 N (`checks/.../oct23_check.txt`). Nothing has been changed; this is a finding.
- Still to settle: the size of the contact force in newtons (a known weight hung on the hand), and which way the
  sensor is turned on the flange (section 4).

## 1. What the feed carries

Each frame of the arm's feed (`six_force_sensor`) has:

| Field | Unit in the file | What it is |
|---|---|---|
| `force` | 0.001 N, 0.001 N m | the sensor's reading: forces x, y, z, then moments |
| `zero_force` | the same | the controller's reading after its own load compensation |
| `coordinate` | - | 0 on every frame seen: the sensor's own axes |

The feed is every 20 ms in S2 and every 5 ms in lid and seat streams. It is stamped with the laptop's monotonic clock
(`t_mono`), the same clock as the IMU recording.

What the logs show (`checks/.../fits.txt`, `cut_check.txt`):
- Both fields carry an offset of tens of newtons that changes from one session to the next.
- When the hand presses on something, `force` and `zero_force` both move by the contact force. In the three S2 runs
  with the most contact, `zero_force` moved 26 to 37 N (median) while the contact was above 15 N. The difference
  moved 1.5 to 6 N, about as much as it does with no contact (0.7 to 4.5 N).
- So the difference is the controller's compensation term (its offset and load model), not the contact.

## 2. How the contact force is found

The reading is modelled as:

    forces  = b + k P u + contact
    moments = b_tau + r x (k P u) + the contact's moment

- `b`, `b_tau`: the sensor's offsets (fitted).
- `k`: the hand's weight on the sensor (fitted).
- `r`: the lever from the sensor to the hand's centre of mass (fitted).
- `u`: the direction of gravity in Link7's axes, from Lite's FK of the feed's joints (`server/robot_fk`). Link7 is
  the vendor's flange: ALIX's note puts the vendor's Arm_Tip at Link7 moved 2.8 mm along z.
- `P`: the sensor's axes, those of Link7 turned about the flange's axis by an angle. The angle is searched every
  2 deg, then every 0.25 deg.

The fit takes the frames where the hand hardly accelerates (under 0.5 m/s^2, from FK). It uses robust weights, so the
frames in contact count for little. Frames where the arm is fully still are fitted on their own as a check. A glitch
of one or two frames (50 N or more off the frames around it; 24 Nov LEFT had one of 744 N) is replaced and counted.

What is left after the fit is the contact. It is turned into base_link axes with Link7's orientation. The hand's
inertia (its mass times Link7's acceleration, read below 5 Hz) is drawn next to it, to tell a push from a swing.

With `--calib <feed>`, the hand's weight, lever and the sensor's turn come from a feed of the wrist held still in
several directions (the lab's still-pose test). Then only the offsets are fitted from the run.

Tests: `tests/test_wrist_force.py` (4). Made-up feeds use Lite's own FK, with a known offset, weight, lever and turn
(0 and 180 deg), a 10 N push and one glitch frame. All of them are found again: the weight to 0.1 N, the push to
0.5 N.

## 3. Results: one S2 run a day, both arms

Made by `checks/2026-12-08_eight_s2_runs/run_fits.py` (`fits.md`, `fits.json`, `fits.txt`).

| Run | Arm | Turn (deg) | Turn margin (x) | Hand weight (N) | Still-only check (N) | Lever (mm) | Left over, sd (N) | Contact median (N) | Contact p95 (N) | Contact max (N) | force - zero_force, p5 to p95 spread (N) | Glitch frames |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 20261107_114031 | LEFT | 1.5 | 1.5 | 9.5 | 10.2 | 95 | 0.43 | 2.0 | 5.2 | 15 | 3.4 | 0 |
| 20261107_114031 | RIGHT | 359.5 | 3.3 | 8.5 | 8.6 | 86 | 0.23 | 1.2 | 5.0 | 22 | 2.6 | 0 |
| 20261113_001814 | LEFT | 181.2 | 3.8 | 9.4 | 8.7 | 90 | 0.31 | 2.1 | 22.1 | 67 | 2.6 | 0 |
| 20261113_001814 | RIGHT | 0.2 | 3.0 | 7.6 | 8.3 | 79 | 0.38 | 2.1 | 27.5 | 88 | 8.5 | 0 |
| 20261124_190616 | LEFT | 4.0 | 1.8 | 7.2 | 8.3 | 57 | 0.40 | 1.3 | 3.6 | 45 | 2.0 | 1 |
| 20261124_190616 | RIGHT | 357.8 | 2.3 | 7.0 | 7.7 | 72 | 0.25 | 1.1 | 3.1 | 55 | 2.2 | 0 |
| 20261127_205419 | LEFT | 5.0 | 2.2 | 7.9 | 8.5 | 60 | 0.64 | 1.8 | 29.5 | 52 | 2.2 | 0 |
| 20261127_205419 | RIGHT | 182.2 | 2.6 | 7.3 | 8.6 | 77 | 0.48 | 1.3 | 15.2 | 95 | 2.7 | 0 |

How to read it:
- **Turn margin:** how much worse the turn 180 deg away explains the whole run. Over 1.3 means the turn is settled.
  7 Nov LEFT (1.5) is the closest call.
- **Hand weight:** the hand (and glove) seen by the sensor, 7.0 to 9.5 N, about 0.7 to 1.0 kg. The still-only check
  agrees within about 1.5 N.
- **Contact:** the median is the noise floor with the arm moving, 1.1 to 2.1 N. The p95 and max show where the hand
  pressed. The pictures of 27 Nov (`timeline_left.png`, `timeline_right.png`) show where: on the right arm, up to
  40 N late in Program 61 and up to 95 N in Program 63.

## 4. Open questions

1. **The sensor's turn changes between days on the same arm**: about 0 deg on most runs, but 181 deg on 13 Nov LEFT
   and 182 deg on 27 Nov RIGHT. Was the hand or the sensor taken off and put back between those days, or were the
   hands swapped? The fit finds the turn either way, but a still-pose feed (`--calib`) from the lab settles it for a
   given day.
2. **The size in newtons.** The fit gives the hand's weight from the sensor's own numbers. Whether the sensor reads
   1 N as 1 N has not been checked. A known weight hung from the hand in a still pose settles it.
3. **The 120 N cut** (section 1) reads a value in which the contact barely shows. This is a finding only; nothing
   in Lite was changed.

## 5. Running it

    # one feed: the fit and the contact force
    python3 tools/wrist_force.py fit Resources/Logs/<day>/canfd/<file>.frames.jsonl [--calib <still-pose feed>] [--out <folder>]
    # a run on one clock: position, wrist force, finger force, IMU
    python3 tools/imu_runs.py timeline Resources/Logs/<day> --match <run stamp> [--imu Resources/Logs/<day>/imu/<capture>]

Use `/usr/bin/python3` with `PYTHONPATH=src` from the repo (the .venv lacks cv2).

## Sources

| File | What was taken |
|---|---|
| Lite `Resources/Logs/2026-11-07`, `-13`, `-24`, `-27` `canfd/*_s2_02_PART_2.frames.jsonl` | the eight fits in section 3 |
| Lite `Resources/Logs/2026-10-23/canfd/*.frames.jsonl` | the 120 N cut check (`oct23_check.txt`) |
| Lite `src/alix_studio_lite/server/robot_real.py` (`wrist_load_n`, `FORCE_CUT_N`) | what the cut reads, and why it was set |
| Lite `src/alix_studio_lite/server/robot_fk.py` and the URDF it loads | Link7's pose from the feed's joints and the pole |
| ALIX d7 note (Arm_Tip = Link7 + 2.8 mm on z) | the sensor's axes are the flange's, Link7's |
