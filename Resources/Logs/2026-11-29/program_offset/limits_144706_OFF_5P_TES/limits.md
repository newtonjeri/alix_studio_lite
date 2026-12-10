# How far OFF_5P_TES.txt can be moved (right arm, pole 150 mm, 8,099 lines)

Taught file, each joint's smallest margin to its limit (deg): J1 169.13, J2 17.34, J3 136.24, J4 26.57, J5 168.75, J6 28.26, J7 341.33; reach margin 126 mm.

| UGV offset | path exists up to | runs at its own timing up to | what stops the path | smallest joint margin at the path limit | reach margin there |
|---|---|---|---|---|---|
| +X | 88 mm | 38 mm (then speed J6 0.31 -> 0.34 of its bar) | J2 at its limit (0.38 deg left) | 0.5 deg (J2) | 135.4 mm |
| -X | 164 mm | 161 mm (then jerk J4 0.55 -> 0.63 of its bar) | past the arm's reach (the arm straight) from 8.23 s | 33.28 deg (J6) | 0.4 mm |
| +Y | 250+ mm | 250+ mm | nothing up to the end of the steps tried | 13.95 deg (J6) | 5.7 mm |
| -Y | 250+ mm | 250+ mm | nothing up to the end of the steps tried | 19.02 deg (J6) | 69.3 mm |
| +yaw | 45+ deg | 45+ deg | nothing up to the end of the steps tried | 6.51 deg (J2) | 17.3 mm |
| -yaw | 38.8 deg | 37.7 deg (then jerk J4 0.55 -> 0.61 of its bar) | past the arm's reach (the arm straight) from 8.20 s | 24.82 deg (J6) | 0.1 mm |
| +X+Y | 250+ mm | 115 mm (then speed J6 0.31 -> 0.34 of its bar) | nothing up to the end of the steps tried | 1.49 deg (J2) | 60.1 mm |
| +X-Y | 113 mm | 41 mm (then speed J6 0.31 -> 0.34 of its bar) | J2 at its limit (0.43 deg left) | 0.56 deg (J2) | 135.9 mm |
| -X+Y | 184 mm | 179 mm (then jerk J6 0.55 -> 0.60 of its bar) | past the arm's reach (the arm straight) from 1.16 s | 28.18 deg (J6) | 0.1 mm |
| -X-Y | 203 mm | 196 mm (then jerk J4 0.55 -> 0.61 of its bar) | past the arm's reach (the arm straight) from 6.21 s | 30.59 deg (J6) | 0.1 mm |
