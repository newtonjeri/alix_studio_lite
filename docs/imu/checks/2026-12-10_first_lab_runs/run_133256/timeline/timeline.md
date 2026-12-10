# Position, force and IMU on one clock: 2026-12-10 20261210_13

- Window: 56.9 s; feed files: 20261210_133058_LEFT_s2_01_PART_1.frames.jsonl, 20261210_133058_RIGHT_s2_01_PART_1.frames.jsonl, 20261210_133110_LEFT_s2_02_PART_2.frames.jsonl, 20261210_133110_RIGHT_s2_02_PART_2.frames.jsonl, 20261210_133256_LEFT_s2_01_PART_1.frames.jsonl, 20261210_133256_RIGHT_s2_01_PART_1.frames.jsonl, 20261210_133306_LEFT_s2_02_PART_2.frames.jsonl, 20261210_133306_RIGHT_s2_02_PART_2.frames.jsonl.
- IMU: 133256_s2_both, 400 frames a second, at base_link (-4, 0, 495) mm (the centre of the UGV's top plate), mount 180,0,0 (roll, pitch, yaw: sensor to base). Not shifted: the lag between the IMU and the arms' feed is not measured yet (PLAN.md step D).
- Gravity at rest in base axes (m/s^2): -0.36 -0.11 +9.77; about 0 0 +9.81 when the mount is right.

## LEFT arm

- 20261210_133058_LEFT_s2_01_PART_1.frames.jsonl + 20261210_133110_LEFT_s2_02_PART_2.frames.jsonl + 20261210_133256_LEFT_s2_01_PART_1.frames.jsonl + 20261210_133306_LEFT_s2_02_PART_2.frames.jsonl: 2837 frames over 56.5 s, 1191 with the hand hardly accelerating (592 of them fitted as free of contact), 261 still; 0 one-frame glitch(es) replaced
- hand's weight on the sensor: 7.27 N (0.741 kg), lever 77 mm; from this feed
- the sensor's axes: the flange's (Link7's), turned 4.0 deg about its axis; turned 180 deg more, they explain the whole feed 3.2 x worse
- sensor offset (N): -497.2, -364.9, -399.6; (N m): +1.46, -69.84, -2.64
- left over on the frames free of contact, sd (N): 0.34, 0.39, 0.46
- check, the still moments alone: weight 8.68 N, lever 396 mm, turn 6.5 deg
- contact force, size (N): median 1.69, still 0.81, p95 5.43, max 21.7
- the controller's own compensation, |force - zero_force| (N): p5 1.2, p50 2.3, p95 3.4 (one size per run: it never carries a contact)
- Finger force: none in the window (567 that day): the hand is read only between the arm's commands.

## RIGHT arm

- 20261210_133058_RIGHT_s2_01_PART_1.frames.jsonl + 20261210_133110_RIGHT_s2_02_PART_2.frames.jsonl + 20261210_133256_RIGHT_s2_01_PART_1.frames.jsonl + 20261210_133306_RIGHT_s2_02_PART_2.frames.jsonl: 2780 frames over 56.6 s, 917 with the hand hardly accelerating (538 of them fitted as free of contact), 185 still; 0 one-frame glitch(es) replaced
- hand's weight on the sensor: 7.31 N (0.745 kg), lever 75 mm; from this feed
- the sensor's axes: the flange's (Link7's), turned 178.2 deg about its axis; turned 180 deg more, they explain the whole feed 3.8 x worse
- sensor offset (N): -33.9, -33.2, -48.4; (N m): -0.27, +0.10, +0.24
- left over on the frames free of contact, sd (N): 0.43, 0.19, 0.16
- check, the still moments alone: weight 9.68 N, lever 421 mm, turn 167.5 deg
- contact force, size (N): median 2.01, still 0.55, p95 18.73, max 63.3
- the controller's own compensation, |force - zero_force| (N): p5 38.8, p50 40.5, p95 41.9 (one size per run: it never carries a contact)
- Finger force: 2 reading(s) in the window.

## Written

- [timeline_left.png](timeline_left.png)
- timeline_left.html: not kept here (5 MB with its script); made by the command in ../../README.md
- [timeline_right.png](timeline_right.png)
- timeline_right.html: not kept here (5 MB with its script); made by the command in ../../README.md
