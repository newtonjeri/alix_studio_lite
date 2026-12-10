# Position, force and IMU on one clock: 2026-11-27 20261127_205419

- Window: 195.0 s; feed files: 20261127_205419_LEFT_s2_02_PART_2.frames.jsonl, 20261127_205419_RIGHT_s2_02_PART_2.frames.jsonl.
- IMU: none given (--imu): no run with both the IMU and the arms' feed yet; the IMU panels are left out.

## LEFT arm

- 20261127_205419_LEFT_s2_02_PART_2.frames.jsonl: 9762 frames over 194.9 s, 3712 with the hand hardly accelerating (1810 of them fitted as free of contact), 1210 still; 0 one-frame glitch(es) replaced
- hand's weight on the sensor: 7.94 N (0.810 kg), lever 60 mm; from this feed
- the sensor's axes: the flange's (Link7's), turned 5.0 deg about its axis; turned 180 deg more, they explain the whole feed 2.2 x worse
- sensor offset (N): -497.0, -364.5, -400.6; (N m): +1.43, -69.46, -2.65
- left over on the frames free of contact, sd (N): 0.32, 0.35, 0.64
- check, the still moments alone: weight 8.53 N, lever 81 mm, turn 4.8 deg
- contact force, size (N): median 1.83, still 0.93, p95 29.46, max 51.9
- the controller's own compensation, |force - zero_force| (N): p5 1.4, p50 2.3, p95 3.6 (one size per run: it never carries a contact)
- Finger force: not in this run's logs (Lite reads it since 8 Dec: status.jsonl hand_force).

## RIGHT arm

- 20261127_205419_RIGHT_s2_02_PART_2.frames.jsonl: 8384 frames over 167.6 s, 4012 with the hand hardly accelerating (2645 of them fitted as free of contact), 1068 still; 0 one-frame glitch(es) replaced
- hand's weight on the sensor: 7.31 N (0.746 kg), lever 77 mm; from this feed
- the sensor's axes: the flange's (Link7's), turned 182.2 deg about its axis; turned 180 deg more, they explain the whole feed 2.6 x worse
- sensor offset (N): -33.8, -31.9, -48.2; (N m): -0.25, +0.15, +0.23
- left over on the frames free of contact, sd (N): 0.48, 0.40, 0.25
- check, the still moments alone: weight 8.64 N, lever 56 mm, turn 159.0 deg
- contact force, size (N): median 1.35, still 0.65, p95 15.18, max 94.6
- the controller's own compensation, |force - zero_force| (N): p5 39.0, p50 40.5, p95 41.7 (one size per run: it never carries a contact)
- Finger force: not in this run's logs (Lite reads it since 8 Dec: status.jsonl hand_force).

## Written

- [timeline_left.png](timeline_left.png)
- timeline_left.html: not kept here (5 MB with its script); made by the command in README.md
- [timeline_right.png](timeline_right.png)
- timeline_right.html: not kept here (5 MB with its script); made by the command in README.md
