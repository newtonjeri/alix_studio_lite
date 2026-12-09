# How far ofset_t1.txt can be moved (right arm, pole 250 mm, 17,557 lines)

Taught file, each joint's smallest margin to its limit (deg): J1 154.24, J2 14.87, J3 135.3, J4 34.03, J5 142.35, J6 15.19, J7 353.54; reach margin 59.7 mm.

| UGV offset | path exists up to | runs at its own timing up to | what stops the path | smallest joint margin at the path limit | reach margin there |
|---|---|---|---|---|---|
| +X | 90 mm | 90 mm (then the path stops) | J6 at its limit (0.40 deg left) | 0.51 deg (J6) | 69.3 mm |
| -X | 63 mm | 57 mm (then jerk J4 0.63 -> 0.69 of its bar) | past the arm's reach (the arm straight) from 0.00 s | 22.63 deg (J6) | 0.2 mm |
| +Y | 250+ mm | 245 mm (then jerk J4 0.63 -> 0.69 of its bar) | nothing up to the end of the steps tried | 12.78 deg (J6) | 2 mm |
| -Y | 205 mm | 131 mm (then acceleration J4 1.02 -> 1.12 of its bar) | past the arm's reach (the arm straight) from 0.00 s | 0.66 deg (J6) | 0.1 mm |
| +yaw | 45+ deg | 45+ deg | nothing up to the end of the steps tried | 10.28 deg (J2) | 11 mm |
| -yaw | 17.7 deg | 15 deg (then acceleration J4 1.02 -> 1.13 of its bar) | past the arm's reach (the arm straight) from 0.00 s | 12.66 deg (J6) | 0.9 mm |
| +X+Y | 166 mm | 162 mm (then acceleration J5 1.02 -> 1.13 of its bar) | J4 at its limit (0.42 deg left) | 0.54 deg (J4) | 51.2 mm |
| +X-Y | 92 mm | 92 mm (then the path stops) | J6 at its limit (0.38 deg left) | 0.5 deg (J6) | 65.8 mm |
| -X+Y | 88 mm | 83 mm (then jerk J4 0.63 -> 0.69 of its bar) | past the arm's reach (the arm straight) from 0.00 s | 25.18 deg (J2) | 0.1 mm |
| -X-Y | 79 mm | 69 mm (then jerk J4 0.63 -> 0.69 of its bar) | past the arm's reach (the arm straight) from 0.01 s | 18.49 deg (J6) | 0.5 mm |
