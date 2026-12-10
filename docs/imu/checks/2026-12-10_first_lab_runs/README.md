# First lab runs with the IMU, the wrist force and the finger force (10 Dec 2026)

Two S2 runs of the same sequence on the real arms, 13:30:58 and 13:32:56 (lab time), logs in
`Resources/Logs/2026-12-10/`. Each run: MoveJ to REST_POSE and home, the pole and hand step, then Program 21 on both
arms (`21_L_P1_pl50_cp_imu_v1p1`, `21_R_P1_pl200_cp_imu_v1p1`; 38 s left, 41 s right, both complete), then a 20 s
WAIT, stopped from the page during it. Read here on 10 Dec; nothing was run for it.

    # remade with (from the Lite repo, PYTHONPATH=src, /usr/bin/python3)
    python3 tools/imu_runs.py timeline Resources/Logs/2026-12-10 --match 20261210_13 --imu Resources/Logs/2026-12-10/imu/<133058|133256>_s2_both
    python3 tools/imu_runs.py analyse <a copy of the capture folder> --logs Resources/Logs/2026-12-10 --model-src <a checkout with motion/base_load.py>
    python3 docs/imu/checks/2026-12-10_first_lab_runs/jolts.py

## What was logged

| Data | Result |
|---|---|
| IMU | Both recordings clean: 0 frames lost or damaged, 400 frames a second, 63.2 s and 57.5 s |
| Arms' feed with the wrist sensor | Both arms, both parts of both runs, every 20 ms |
| Finger force (status.jsonl `hand_force`) | 567 readings on the left and 588 on the right from 13:26:55 to 13:34:16, but none while a Program or its WAIT ran: only in the pauses between the arm's commands (2 to 4 readings in each run's window, all before Program 21) |
| STOP | Each arm's slow-stop went out 15 to 57 ms after the page's STOP (ret=0) |

## What the data shows

1. **A repeatable jolt.** The base's sharpest movement in both runs is a yaw of about 17 deg/s, 12.2 to 12.3 s
   into Program 21. In both runs the left hand's contact force has a spike within 0.3 s of it (39.5 N in the first
   run, 17.6 N in the second). See `jolts.txt`.
2. **The same path, different contact.** Program 21's hand-tip path is the same in both runs, but the left hand
   pressed up to 92 N in the first run (most of it between 17 and 40 s) and at most 22 N in the second. On the right,
   the largest contact was at about 20 s (27 N) in the first run and at 42 to 47 s (35 N) in the second. Something in front of the hands
   differed between the runs.
3. **The base rocked while both arms were still.** In the first run, 2 to 3 s after the right arm's Program ended
   (13:31:56), the base rocked 11.9 deg/s while the feed shows both arms still in the WAIT. That is the largest peak of
   that run, and no arm motion explains it.
4. **Lite's UGV-load model explains little of the rocking.** Share explained (R^2): 0.03 to 0.08 in the first run
   (the event in point 3 included), 0.13 to 0.29 in the second. At the peaks inside Program 21 (29 and 30 of them), the
   measured rate in the model's 8 Hz band is about 2 times the model's (median 2.5 and 2.1; middle half 1.6 to 3.6).
5. **The wrist sensor today.** Hand weight 7.1 to 7.3 N on the left, 7.3 on the right. Left sensor turned about
   4 deg, right about 177 to 178 deg (about 180, as on 27 Nov). The left sensor's offsets are large (about -500, -365, -400 N
   and -70 N m) but the same in both runs. With the contact removed, noise is 0.2 to 0.6 N.
6. **The IMU's mount.** Gravity at rest reads (-0.37, -0.10, +9.77) m/s^2 in base axes with `--mount 180,0,0`: the
   axes are right to within about 2 deg (the board or the UGV is tilted about 2.2 deg about y).

## Limits of this check

- Program 21's files are not in the repo (they were not sent by Lite), so the peaks cannot be tied to file lines.
- The lag between the IMU and the arms' feed (PLAN.md step D) is not measured. The jolt lines up with the force
  spike to within 0.3 s.
- No step C capture (robot still, arms powered), so the noise floor comes from each run's quietest seconds.
- In the second run the gyro bias came from the first and last 29 s of the recording, not from still moments (too
  few). The bias differs from the first run's by 0.01 deg/s, which is small next to the peaks.
- The still-moments check of the wrist fit has only two poses here (rest and home), so its lever (190 to 420 mm) is
  not reliable. The main fit uses every slow frame.
