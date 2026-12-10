# Monte Carlo: random UGV offsets on lab_25_pct_19_nov (30 offsets a box, every Program at once)

Executable: the moved Program follows (every line solved, joints over 0.5 deg inside their limits, no jump, speed,
acceleration and jerk at most 10 % above the taught file). Comfortable: also joint margin at least 5 deg and reach
margin at least 10 mm (or no worse than the taught file where it is already less). The SET passes a sample only
when every Program does.

| Box (X and Y, Rz) | set executable | set comfortable |
|---|---|---|
| ±1 mm, ±0.1 deg | 0 % | 0 % |
| ±2.5 mm, ±0.25 deg | 0 % | 0 % |
| ±5 mm, ±0.5 deg | 0 % | 0 % |
| ±10 mm, ±1 deg | 0 % | 0 % |
| ±20 mm, ±2 deg | 0 % | 0 % |
| ±30 mm, ±3 deg | 0 % | 0 % |

Each Program, executable % in each box (comfortable %):

| Program | ±1 mm, ±0.1 deg | ±2.5 mm, ±0.25 deg | ±5 mm, ±0.5 deg | ±10 mm, ±1 deg | ±20 mm, ±2 deg | ±30 mm, ±3 deg | why it fails in the smallest box it fails |
|---|---|---|---|---|---|---|---|
| L 61_L_P1_pole50_cleaningpose_48 | 0 (0) | 33.3 (33.3) | 20 (20) | 0 (0) | 3.3 (3.3) | 0 (0) | past the arm's reach (the arm straight) from x16; acceleration J4 1.99 -> 3.35 of its bar x2; acceleration J4 1.99 -> 2.92 of its bar x1 |
| L 62_L_P2_pole200_cleaningpose_2 | 0 (0) | - | - | - | - | - | past the arm's reach (the arm straight) from x17; a joint at its limit from x13 |
| L 63_L_P2_pole200_grip_10.5s_25p | 100 (100) | 100 (100) | 100 (100) | 100 (100) | 76.7 (73.3) | 66.7 (43.3) | speed J2 0.68 -> 0.78 of its bar x2; speed J2 0.68 -> 0.82 of its bar x1; speed J2 0.68 -> 0.77 of its bar x1 |
| L 64_L_P3_pole200_cleaningpose_1 | 0 (0) | - | - | - | - | - | past the arm's reach (the arm straight) from x17; a joint at its limit from x13 |
| L 65_L_P3_pole200_grip_45.3s_smo | 0 (0) | 0 (0) | 0 (0) | - | - | - | no solution near the taught arm from x7; the arm's shape jumps (53.9 deg in one line) x1; speed J5 0.66 -> 0.98 of its bar x1 |
| L 66_L_P3_pole20_grip_15.6s_25pc | 0 (0) | 0 (0) | 0 (0) | 0 (0) | 0 (0) | 0 (0) | past the arm's reach (the arm straight) from x24; speed J1 0.74 -> 0.83 of its bar x2; acceleration J1 1.76 -> 2.58 of its bar x1 |
| L 67_L_P3_pole200_allopen_12.5s_ | 0 (0) | - | - | - | - | - | past the arm's reach (the arm straight) from x29; a joint at its limit from x1 |
| R 61_R_P1_pole200_cleaningpose_5 | 0 (0) | - | - | - | - | - | past the arm's reach (the arm straight) from x26; a joint at its limit from x4 |
| R 62_R_P2_pole200_grip_13.0s_new | 100 (100) | 100 (100) | 100 (100) | 100 (100) | 100 (100) | 96.7 (96.7) | jerk J4 0.05 -> 0.05 of its bar x1 |
| R 63_R_P2_pole200_cleaningpose_9 | 100 (46.7) | 100 (46.7) | 100 (46.7) | 70 (20) | 30 (6.7) | 6.7 (3.3) | past the arm's reach (the arm straight) from x8; jerk J5 0.08 -> 0.09 of its bar x1 |
| R 64_1_R_P2_pole50_cleaningpose_ | 100 (53.3) | 100 (50) | 100 (46.7) | 70 (26.7) | 60 (36.7) | 56.7 (50) | past the arm's reach (the arm straight) from x9 |
| R 65_R_P3_pole50_grip_39.8s_new_ | 0 (0) | - | - | - | - | - | past the arm's reach (the arm straight) from x23; the arm's shape jumps (29.9 deg in one line) x1; the arm's shape jumps (18.2 deg in one line) x1 |
| R 66_R_P3_pole200_allopen_wait_7 | 0 (0) | 0 (0) | 0 (0) | 0 (0) | 0 (0) | 0 (0) | past the arm's reach (the arm straight) from x18; speed J7 0.71 -> 1.42 of its bar x2; speed J7 0.71 -> 1.49 of its bar x2 |

- : not tried, because the Program passed no offset in a smaller box.
