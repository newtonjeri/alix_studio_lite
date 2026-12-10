# Position, force and IMU on one clock: 2026-12-10 20261210_13

- Window: 62.8 s; feed files: 20261210_133058_LEFT_s2_01_PART_1.frames.jsonl, 20261210_133058_RIGHT_s2_01_PART_1.frames.jsonl, 20261210_133110_LEFT_s2_02_PART_2.frames.jsonl, 20261210_133110_RIGHT_s2_02_PART_2.frames.jsonl, 20261210_133256_LEFT_s2_01_PART_1.frames.jsonl, 20261210_133256_RIGHT_s2_01_PART_1.frames.jsonl, 20261210_133306_LEFT_s2_02_PART_2.frames.jsonl, 20261210_133306_RIGHT_s2_02_PART_2.frames.jsonl.
- IMU: 133058_s2_both, 400 frames a second, at base_link (-4, 0, 495) mm (the centre of the UGV's top plate), mount 180,0,0 (roll, pitch, yaw: sensor to base). Not shifted: the lag between the IMU and the arms' feed is not measured yet (PLAN.md step D).
- Gravity at rest in base axes (m/s^2): -0.37 -0.10 +9.77; about 0 0 +9.81 when the mount is right.

## LEFT arm

- 20261210_133058_LEFT_s2_01_PART_1.frames.jsonl + 20261210_133110_LEFT_s2_02_PART_2.frames.jsonl + 20261210_133256_LEFT_s2_01_PART_1.frames.jsonl + 20261210_133306_LEFT_s2_02_PART_2.frames.jsonl: 3110 frames over 62.1 s, 1454 with the hand hardly accelerating (826 of them fitted as free of contact), 319 still; 0 one-frame glitch(es) replaced
- hand's weight on the sensor: 7.06 N (0.720 kg), lever 87 mm; from this feed
- the sensor's axes: the flange's (Link7's), turned 4.2 deg about its axis; turned 180 deg more, they explain the whole feed 2.1 x worse
- sensor offset (N): -497.2, -365.1, -399.6; (N m): +1.45, -69.85, -2.64
- left over on the frames free of contact, sd (N): 0.35, 0.37, 0.59
- check, the still moments alone: weight 7.95 N, lever 279 mm, turn 7.5 deg
- contact force, size (N): median 2.11, still 0.82, p95 38.28, max 91.6
- the controller's own compensation, |force - zero_force| (N): p5 1.3, p50 2.3, p95 3.9 (one size per run: it never carries a contact)
- Finger force: none in the window (567 that day): the hand is read only between the arm's commands.

## RIGHT arm

- 20261210_133058_RIGHT_s2_01_PART_1.frames.jsonl + 20261210_133110_RIGHT_s2_02_PART_2.frames.jsonl + 20261210_133256_RIGHT_s2_01_PART_1.frames.jsonl + 20261210_133306_RIGHT_s2_02_PART_2.frames.jsonl: 2999 frames over 62.1 s, 1106 with the hand hardly accelerating (620 of them fitted as free of contact), 340 still; 0 one-frame glitch(es) replaced
- hand's weight on the sensor: 7.28 N (0.743 kg), lever 73 mm; from this feed
- the sensor's axes: the flange's (Link7's), turned 177.0 deg about its axis; turned 180 deg more, they explain the whole feed 2.1 x worse
- sensor offset (N): -34.1, -33.1, -48.3; (N m): -0.26, +0.10, +0.25
- left over on the frames free of contact, sd (N): 0.31, 0.20, 0.16
- check, the still moments alone: weight 9.05 N, lever 192 mm, turn 173.8 deg
- contact force, size (N): median 1.69, still 0.37, p95 6.99, max 27.4
- the controller's own compensation, |force - zero_force| (N): p5 39.0, p50 40.5, p95 41.8 (one size per run: it never carries a contact)
- Finger force: 4 reading(s) in the window.

## Written

- [timeline_left.png](timeline_left.png)
- timeline_left.html: not kept here (5 MB with its script); made by the command in ../../README.md
- [timeline_right.png](timeline_right.png)
- timeline_right.html: not kept here (5 MB with its script); made by the command in ../../README.md
