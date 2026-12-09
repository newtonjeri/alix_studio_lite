# Inspire hand finger force: can it tell us the hand is touching the surface?

28 Nov 2026. Read from the ALIX workspace, the earlier bench logs they came from, and Lite's own logs. No hardware was
run for this report.

## Short answer

**Not yet.** The hand's finger force reading works, and it was measured on 31 Jul 2026. That test asked a different
question, though: **is something gripped in the hand?** It used a bare hand closing on a sponge, a steel bar, or
nothing. Nobody has measured the hand **touching a surface during cleaning**: the glove on, the hand held in a
cleaning pose, the pad pressed on porcelain. Until that is measured, we cannot say whether finger force shows contact.

**Lite logs the hand force since 8 Dec** (`status.jsonl` `hand_force`, section 3). Before that it read the finger
angles only. The force fields in the controller's 5 ms
frames are always zero, because the controller fills them only when the hand is driven through its own hand
protocol, and Lite drives the hand through Modbus.

## 1. What was measured (31 Jul 2026)

The test ran on the earlier stack (butterfli_ws, `bench_hand_modbus_rtu`). Its findings were carried into ALIX's
hardware driver (`alix_hw`, the `hand_channel` and `rm_side_system` notes).

| Item | Value |
|---|---|
| Register | FORCE_ACT, 1582: six signed values, one per finger, in grams |
| Channel order | little, ring, middle, index, thumb_bend, thumb_rot |
| Path | Modbus RTU on the arm's end port, through the arm controller (the same path Lite reads angles on) |
| Cost | one register read of the six channels takes about 58 ms on average and 71 ms at most (ALIX `BENCHMARKS.md` section 3.8) |
| Data | 21 close-and-open cycles in the logs: 12 on the left hand, 9 on the right |

The logs do not say what each cycle held. The kinds below are worked out from the finger angles
(`bench_deltas.py` in this folder; its output is `bench_deltas.txt`). "Change" means the grasp reading minus the
reading with the hand open, just before it, finger by finger.

| What the hand did | Cycles | Index change (g) | Thumb_rot change (g) | 4 gripping fingers, change (g) | ALIX's rule says "gripped" |
|---|---|---|---|---|---|
| stopped on an object | 13 | 161 to 1549 | -263 to 1202 | 2 to 1549 | 13 of 13 |
| closed fully through something soft | 3 | 1060 to 1383 | 880 to 992 | 282 to 1383 | 3 of 3 |
| closed on nothing | 5 | 981 to 1502 | 1093 to 1520 | 9 to 1502 | 0 of 5 |

What these numbers show:

- **With the hand open, the reading is steady on each hand.** On the right hand each of the four gripping fingers
  stayed within 11 g across the cycles. The right hand rests at about 130 g on ring and middle and 168 g on thumb_bend. The left hand
  rests near zero, but its little finger read 94 g once, after a 1420 g grasp. So the reading at rest has to be
  measured on each hand; a fixed number will not do.
- **The raw reading alone misleads.** Closing on nothing loads the index to 981-1502 g and thumb_rot to
  1093-1520 g, because the thumb folds against the index. One loaded finger therefore means nothing.
- **ALIX's rule:** at least 2 of little, ring, middle and index more than 100 g above their open reading. It
  separates "gripped" from "closed on nothing" in all 21 cycles. It is built into ALIX's driver
  (`grasp_force_detection`), but it is off by default. The driver notes say it stays off "until the brush is
  measured".
- Readings went as high as 1639 g, although the register is documented as 0-1000. The scale is not settled, so do
  not convert these numbers to newtons yet.

## 2. Why this does not answer the cleaning question

1. **The load comes from a different direction.** Every 31 Jul reading came from fingers closing onto something.
   Cleaning holds the hand in a fixed pose and presses the gloved pad onto the porcelain (ALIX
   `glove_frames.yaml`):

   | Pad | Hand pose | Where it touches |
   |---|---|---|
   | glove frame 1 | open_tenth | finger fronts and palm |
   | glove frame 2 | open_tenth | palm |
   | glove frame 3 | half_grasp | rim; the thumb touches too |
   | glove frame 4 | quarter_grasp | rim |

   The force sensor sits in each finger's drive. A push on the palm goes into the hand's body, not into a finger
   drive, so frame 2 would probably show little or nothing. A push on the finger fronts tends to open the fingers.
   The 31 Jul data has no case like that, so we do not know whether the sensor sees that push, or with which sign.
   These are expectations from how the hand is built, not measurements.
2. **The glove loads the fingers by itself.** Lite's notes from the lab say the glove stops a grasp at about 450
   counts within 0.3 s, and on 14 Oct it stopped the thumb 714 counts short (`robot_real.py`). In every pose, then,
   the fingers carry some load from the glove alone. The "not touching" reading has to be taken with the glove on, in
   the same pose, just before the pad reaches the surface. ALIX's rule takes its open-hand reading only when the hand
   is commanded at least 90 % open, so it would never take one in half_grasp or quarter_grasp.
3. **It is slow.** Each reading costs a Modbus round trip of about 60 ms. ALIX reads every 200 ms; Lite reads the
   hand in its twice-a-second readings, and only when no command has ended in the last 0.5 s. That is fast enough to
   say "the pad was loaded, or was not, during this stroke". It is too slow to control how hard the pad presses.

## 3. What Lite logs (`Resources/Logs/<day>/`)

**8 Dec: the finger force is now logged** (the user: "modbus channel can log force data"). In each hand reading, right
after the angles, Lite reads FORCE_ACT (register 1582) on the same Modbus link and writes it to `status.jsonl` as
`arms.<side>.hand_force` (six signed grams, little to thumb_rot) with `hand_force_t` (the wall time it was read).
It keeps the between-commands rule: it is read in its own turn, and not when a command or a STOP came during the
angles' read, so neither ever waits longer than one register read (about 60 ms), as before. A hand that does not
answer the register is asked again only every 30 s. Nothing decides on it: it is logged for analysis
(`tools/imu_runs.py timeline` draws it with the wrist force and the IMU). Code: `robot_link.py` `_read_hand_force`;
test: `tests/test_robot_link.py` (the fingers' force ...). Not yet run at the lab. The table below is the logs before
8 Dec.

| Log | Hand data in it | Is it finger force? |
|---|---|---|
| `status.jsonl` | `arms.<side>.hand`: six counts from ANGLE_ACT (register 1546): the finger angles, 0 closed to 1000 open, twice a second. They keep updating during S2 runs (13 Nov: 2,108 readings taken while a run was going). | No. Angles only. |
| `canfd/*.frames.jsonl` | The controller's 5 ms frame, including a `hand` block with `hand_force`, `hand_state`, `hand_angle` and `hand_pos` | **Always zero.** All 4,258,588 frames from 23 days (21 Oct to 27 Nov) show `hand_force` as `[0,0,0,0,0,0]`. ALIX found the same on 31 Jul: with the end port in Modbus mode, the controller sends zeros there, even while the hand was clamped on a steel bar. |
| `hardware.jsonl`, `lite.log` | "settled short of the target: stopped on force" | No. Lite works this out from the finger angles stopping short; no force is read. |
| "checking the hands' contact forces" (S2 runs), `Resources/ContactChecks/` | Lite's contact simulation (`contact_sim.py`): a 3.5 N/mm glove spring over the plan's geometry | No. Simulated from geometry, not a sensor. |

In the code, Lite's hand reader (the vendored `alix_dispatch` `HandModbus`) reads register 1546 only; until 8 Dec
nothing in Lite read register 1582.

Lite does record one other signal related to contact: the **wrist's six-axis sensor** (`six_force_sensor`,
`force` and `zero_force`) in every canfd frame. Lite already uses it to stop a stream above 120 N and to check the
load after a hand lets go. It is looked into in `docs/wrist_force/README.md` (8 Dec).

## 4. What would settle it

- **A bench test on the real arms** (Newton runs it; not prepared here). Glove on, both hands. In each cleaning
  pose (open_tenth, half_grasp, quarter_grasp), read register 1582 in the air, then with the pad pressed on porcelain
  at a few loads read from the wrist sensor. Test the palm pad and the finger pads separately. Finger force can show
  contact in a pose only if the change on touching is clearly larger than the spread of the in-air readings, every
  time.
- **Logging it in Lite** means reading register 1582 next to 1546 in each hand reading. That is one more read of
  about 60 ms on the end port's Modbus. On the lab's first run, a hand read that overlapped a hand command made the
  command time out (`robot_link.py`), so the extra read must keep to the same between-commands rule. **Built 8 Dec**
  (section 3).

## Sources

| File | What was taken |
|---|---|
| `~/butterfli_ws/src/butterfli-ai-ros-jazzy/butterfli_hw/bench/results/bench_hand_modbus_rtu_192.168.1.10.log` and `..._192.168.1.11.log` | the raw 31 Jul grasp cycles (left and right); recomputed in `bench_deltas.txt` |
| `~/alix_ws/src/alix/ros/hw/alix_hw/bench/hand_modbus.hpp` | register map: 1582 FORCE_ACT in grams, status codes, channel order |
| `~/alix_ws/src/alix/ros/hw/alix_hw/src/hand_channel.cpp`, `include/alix_hw/hand_channel.hpp` | force poll off by default; the cost of a second round trip; open-hand drift and grasp changes |
| `~/alix_ws/src/alix/ros/hw/alix_hw/include/alix_hw/rm_side_system.hpp`, `src/rm_side_system.cpp` | the grasp rule (2 of 4 fingers, 100 g), how the threshold was chosen, off until the brush is measured, the open-hand capture at 90 % open, the 5 ms frame's hand block being zero in Modbus mode |
| `~/alix_ws/src/alix/ros/hw/alix_hw/doc/BENCHMARKS.md` sections 3.8 and 3.10 (CL-7) | read time 58 ms mean, 71 ms max; contact detection listed as an open question |
| `~/alix_ws/src/alix/core/python/alix_taskgen/src/alix_taskgen/config/glove_frames.yaml`, `ros/orchestration/alix_tasks/config/contact_links.yaml` | cleaning pads, hand pose per pad, which links touch |
| Lite `src/alix_studio_lite/server/robot_link.py`, `robot_real.py`, `contact_sim.py`; vendored `alix_dispatch/peripherals.py` | what Lite reads and logs; the glove stopping the fingers; the wrist sensor gate |
| Lite `Resources/Logs/*/status.jsonl`, `*/canfd/*.frames.jsonl` | the hand fields as logged; the count of zero `hand_force` frames |
