# Offset check: 21 series (80 % cleaning, 29 Nov)

Folder: `~/Documents/80pct_cleaning_optimize_29_nov_2026/21_series`. Checked with ALIX's offset tool (the same checks as `tools/program_offset.py`), on the computer only: nothing was sent to the robot.

- **The offset is where the UGV stops** compared with where it stood when the file was taught: front, rear, left, right of the UGV; diagonals are the same amount on both axes (e.g. rear+left 20 = 20 mm rear and 20 mm left). Tilt is the UGV turned clockwise or anticlockwise, seen from above.
- Steps: 5 mm (up to 100 mm), and 1° (up to 10°). Each direction stops at the first step the arm cannot follow.
- **Path OK up to**: the largest step where every line has an arm pose, no joint comes within 0.5° of its limit and the arm does not jump. `100+` = passed every step tried.
- **Own timing up to**: up to there the moved file also runs at its own timing (speeds, accelerations within 10 %); beyond it, up to Path OK, the file is still possible but its timing must be redone (RETIME).
- **Goal: ±40 mm in every direction.**

## Summary

| Arm | File | Smallest offset in any direction | Directions under 40 mm | Tilt clockwise / anticlockwise | Verdict |
|---|---|---|---|---|---|
| LEFT | 21_L_P1_pl50_cp_imu_v1.1.txt | 0 mm | front (25), rear (0), left (0), right (0), front+right (15), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| LEFT | 22_L_P2_pl200_cp_XY_V2.1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (0), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| LEFT | 23_L_P2_pl200_gp_XY_V2.1.txt | 20 mm | front (35), front+left (20) | 8° / 10+° | **RE-TEACH** |
| LEFT | 24_L_P3_pl200_cp_XY_V1.1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (0), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| LEFT | 25_L_P3_pl200_gp_XY_V1.1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (0), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| LEFT | 25_L_P3_pl200_gp_XY_V2.1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (0), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| RIGHT | 21_R_P1_pl200_cp_imu_v1.1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (0), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| RIGHT | 22_R_P2_pl200_gp_XY_V2.1.txt | 45 mm | — | 10+° / 10+° | OK |
| RIGHT | 23_R_P2_pl200_cp_XY_V2.1.txt | 0 mm | rear (5), left (10), rear+left (0), rear+right (5) | 4° / 6° | **RE-TEACH** |
| RIGHT | 24_1_R_P2_pl50_cp_XY_V2.1.txt | 0 mm | rear (5), left (15), rear+left (0), rear+right (5) | 6° / 8° | **RE-TEACH** |
| RIGHT | 25_R_P3_pl50_gp_XY_V1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (20), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |
| RIGHT | 25_R_P3_pl50_gp_XY_V2.1.txt | 0 mm | front (0), rear (0), left (0), right (0), front+left (0), front+right (20), rear+left (0), rear+right (0) | 0° / 0° | **RE-TEACH** |

## Why: where each file is tight

Every file runs as taught (no offset). But the arm needs room to follow a moved path. **Reach room** is how far the wrist stays inside the fully straight arm at the file's farthest point: 0 mm means the arm is fully straight at some moment, so the path cannot move away at all, and near a straight arm the arm cannot follow small moves towards it either (the elbow's angle changes fast there).

| Arm | File | Reach room (no offset) | Smallest joint margin | Times in the file where offsets fail |
|---|---|---|---|---|
| LEFT | 21_L_P1_pl50_cp_imu_v1.1.txt | 0.0 mm | J6 14.8° | 9.9 s, 10.0 s, 23.2 s, 24.9 s, 25.0 s |
| LEFT | 22_L_P2_pl200_cp_XY_V2.1.txt | 0.0 mm | J4 9.5° | 2.4 s, 2.5 s, 2.8 s, 2.9 s, 4.4 s, 14.6 s |
| LEFT | 23_L_P2_pl200_gp_XY_V2.1.txt | 70.7 mm | J4 9.5° | 0.0 s |
| LEFT | 24_L_P3_pl200_cp_XY_V1.1.txt | 0.0 mm | J4 4.3° | 2.1 s, 2.2 s, 4.0 s |
| LEFT | 25_L_P3_pl200_gp_XY_V1.1.txt | 5.5 mm | J4 10.6° | 7.8 s, 7.9 s, 8.0 s, 8.1 s, 9.2 s, 18.1 s |
| LEFT | 25_L_P3_pl200_gp_XY_V2.1.txt | 5.5 mm | J4 10.6° | 8.0 s, 8.3 s, 9.8 s, 21.4 s |
| RIGHT | 21_R_P1_pl200_cp_imu_v1.1.txt | 0.0 mm | J6 11.8° | 1.6 s, 1.7 s, 17.0 s, 18.3 s |
| RIGHT | 22_R_P2_pl200_gp_XY_V2.1.txt | 75.5 mm | J4 16.4° | 8.4 s |
| RIGHT | 23_R_P2_pl200_cp_XY_V2.1.txt | 5.0 mm | J4 27.9° | 6.7 s, 7.1 s, 7.2 s, 7.4 s |
| RIGHT | 24_1_R_P2_pl50_cp_XY_V2.1.txt | 4.9 mm | J6 25.3° | 0.0 s |
| RIGHT | 25_R_P3_pl50_gp_XY_V1.txt | 0.0 mm | J4 8.1° | 10.7 s, 17.7 s, 17.8 s, 17.9 s, 18.2 s, 19.2 s, 25.4 s |
| RIGHT | 25_R_P3_pl50_gp_XY_V2.1.txt | 0.0 mm | J4 8.1° | 10.7 s, 19.4 s, 19.5 s, 19.6 s, 19.8 s, 20.1 s, 21.4 s, 29.5 s |

**1 of 12 files reach ±40 mm in every direction.**

## LEFT · 21_L_P1_pl50_cp_imu_v1.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 25 mm ⚠ | 5 mm | 30 mm: the arm's shape jumps (12.1 deg in one line) |
| rear | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 9.94 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 24.99 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 23.20 s |
| front+left | 50+ mm | 0 mm | nothing up to the last step |
| front+right | 15 mm ⚠ | 10 mm | 20 mm: no solution near the taught arm from 23.21 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 9.98 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 9.88 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: no solution near the taught arm from 23.19 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 24.93 s |

## LEFT · 22_L_P2_pl200_cp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.41 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.44 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.85 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 14.63 s |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.40 s |
| front+right | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.41 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.46 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.44 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: a joint at its limit from 4.42 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 2.77 s |

## LEFT · 23_L_P2_pl200_gp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 35 mm ⚠ | 20 mm | 40 mm: a joint at its limit from 0.00 s |
| rear | 50+ mm | 30 mm | nothing up to the last step |
| left | 50+ mm | 50 mm | nothing up to the last step |
| right | 50+ mm | 40 mm | nothing up to the last step |
| front+left | 20 mm ⚠ | 20 mm | 25 mm: J4 at its limit (0.43 deg left) |
| front+right | 50+ mm | 20 mm | nothing up to the last step |
| rear+left | 50+ mm | 20 mm | nothing up to the last step |
| rear+right | 50+ mm | 25 mm | nothing up to the last step |
| tilt clockwise | 8 deg | 4 deg | 9 deg: the arm's shape jumps (29.3 deg in one line) |
| tilt anticlockwise | 10+ deg | 7 deg | nothing up to the last step |

## LEFT · 24_L_P3_pl200_cp_XY_V1.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.03 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.12 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.03 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.19 s |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.01 s |
| front+right | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 4.05 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.12 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 2.12 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: a joint at its limit from 4.05 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 2.16 s |

## LEFT · 25_L_P3_pl200_gp_XY_V1.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 9.23 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 7.85 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.04 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.05 s |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 9.23 s |
| front+right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 9.23 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 7.84 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 7.86 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: a joint at its limit from 18.12 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: the arm's shape jumps (69.4 deg in one line) |

## LEFT · 25_L_P3_pl200_gp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 9.83 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.03 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.26 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.29 s |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 9.83 s |
| front+right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 9.83 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.01 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: no solution near the taught arm from 8.04 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: a joint at its limit from 21.41 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: the arm's shape jumps (69.9 deg in one line) |

## RIGHT · 21_R_P1_pl200_cp_imu_v1.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 16.96 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 1.63 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 18.30 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 1.71 s |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 16.96 s |
| front+right | 0 mm ⚠ | 0 mm | 5 mm: a joint at its limit from 16.96 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 1.64 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 1.62 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 1.66 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: a joint at its limit from 16.96 s |

## RIGHT · 22_R_P2_pl200_gp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 50+ mm | 50 mm | nothing up to the last step |
| rear | 50+ mm | 35 mm | nothing up to the last step |
| left | 50+ mm | 50 mm | nothing up to the last step |
| right | 50+ mm | 50 mm | nothing up to the last step |
| front+left | 50+ mm | 50 mm | nothing up to the last step |
| front+right | 45 mm | 45 mm | 50 mm: a joint at its limit from 8.36 s |
| rear+left | 50+ mm | 35 mm | nothing up to the last step |
| rear+right | 50+ mm | 35 mm | nothing up to the last step |
| tilt clockwise | 10+ deg | 6 deg | nothing up to the last step |
| tilt anticlockwise | 10+ deg | 9 deg | nothing up to the last step |

## RIGHT · 23_R_P2_pl200_cp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 45 mm | 15 mm | 50 mm: the arm's shape jumps (14.0 deg in one line) |
| rear | 5 mm ⚠ | 5 mm | 10 mm: past the arm's reach (the arm straight) from 7.08 s |
| left | 10 mm ⚠ | 10 mm | 15 mm: past the arm's reach (the arm straight) from 7.17 s |
| right | 50+ mm | 30 mm | nothing up to the last step |
| front+left | 45 mm | 10 mm | 50 mm: the arm's shape jumps (22.2 deg in one line) |
| front+right | 40 mm | 15 mm | 45 mm: the arm's shape jumps (47.1 deg in one line) |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 7.23 s |
| rear+right | 5 mm ⚠ | 5 mm | 10 mm: past the arm's reach (the arm straight) from 7.37 s |
| tilt clockwise | 4 deg | 2 deg | 5 deg: past the arm's reach (the arm straight) from 6.67 s |
| tilt anticlockwise | 6 deg | 3 deg | 7 deg: past the arm's reach (the arm straight) from 7.11 s |

## RIGHT · 24_1_R_P2_pl50_cp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 50+ mm | 35 mm | nothing up to the last step |
| rear | 5 mm ⚠ | 5 mm | 10 mm: past the arm's reach (the arm straight) from 0.00 s |
| left | 15 mm ⚠ | 15 mm | 20 mm: past the arm's reach (the arm straight) from 0.00 s |
| right | 50+ mm | 45 mm | nothing up to the last step |
| front+left | 50+ mm | 35 mm | nothing up to the last step |
| front+right | 50+ mm | 25 mm | nothing up to the last step |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 0.00 s |
| rear+right | 5 mm ⚠ | 5 mm | 10 mm: past the arm's reach (the arm straight) from 0.00 s |
| tilt clockwise | 6 deg | 5 deg | 7 deg: past the arm's reach (the arm straight) from 0.00 s |
| tilt anticlockwise | 8 deg | 5 deg | 9 deg: the arm's shape jumps (21.9 deg in one line) |

## RIGHT · 25_R_P3_pl50_gp_XY_V1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 19.16 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 17.78 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 17.75 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: the arm's shape jumps (15.0 deg in one line) |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 18.21 s |
| front+right | 20 mm ⚠ | 0 mm | 25 mm: a joint at its limit from 10.67 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 17.70 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 17.94 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 25.39 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 17.79 s |

## RIGHT · 25_R_P3_pl50_gp_XY_V2.1.txt

| Direction | Path OK up to | Own timing up to | What stops it at the next step |
|---|---|---|---|
| front | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 21.37 s |
| rear | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 19.55 s |
| left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 19.52 s |
| right | 0 mm ⚠ | 0 mm | 5 mm: the arm's shape jumps (13.9 deg in one line) |
| front+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 20.12 s |
| front+right | 20 mm ⚠ | 0 mm | 25 mm: a joint at its limit from 10.67 s |
| rear+left | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 19.45 s |
| rear+right | 0 mm ⚠ | 0 mm | 5 mm: past the arm's reach (the arm straight) from 19.76 s |
| tilt clockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 29.50 s |
| tilt anticlockwise | 0 deg | 0 deg | 1 deg: past the arm's reach (the arm straight) from 19.57 s |
