# How far ofset_t2.txt can be moved (right arm, pole 250 mm, 12,371 lines)

Taught file, each joint's smallest margin to its limit (deg): J1 173.33, J2 37.3, J3 153.71, J4 31.06, J5 166.73, J6 13.92, J7 353.55; reach margin 40.9 mm.

| UGV offset | path exists up to | runs at its own timing up to | what stops the path | smallest joint margin at the path limit | reach margin there |
|---|---|---|---|---|---|
| +X | 135 mm | 99 mm (then jerk J6 0.75 -> 0.82 of its bar) | J4 at its limit (0.45 deg left) | 0.61 deg (J4) | 101.1 mm |
| -X | 61 mm | 47 mm (then jerk J6 0.75 -> 0.82 of its bar) | J6 at its limit (0.38 deg left) | 0.82 deg (J6) | 3 mm |
| +Y | 221 mm | 177 mm (then speed J4 0.38 -> 0.42 of its bar) | J6 at its limit (0.41 deg left) | 0.61 deg (J6) | 4.3 mm |
| -Y | 147 mm | 114 mm (then jerk J6 0.75 -> 0.82 of its bar) | J6 at its limit (0.25 deg left) | 0.59 deg (J6) | 3.6 mm |
| +yaw | 41.1 deg | 36.5 deg (then speed J4 0.38 -> 0.42 of its bar) | J6 at its limit (0.47 deg left) | 0.52 deg (J6) | 11.1 mm |
| -yaw | 15.4 deg | 12 deg (then jerk J6 0.75 -> 0.82 of its bar) | J6 at its limit (0.49 deg left) | 0.74 deg (J6) | 3.1 mm |
| +X+Y | 186 mm | 186 mm (then the path stops) | J4 at its limit (0.46 deg left) | 0.5 deg (J4) | 90.3 mm |
| +X-Y | 250+ mm | 120 mm (then jerk J6 0.75 -> 0.82 of its bar) | nothing up to the end of the steps tried | 8.52 deg (J6) | 52.6 mm |
| -X+Y | 89 mm | 73 mm (then jerk J6 0.75 -> 0.82 of its bar) | J6 at its limit (0.36 deg left) | 0.69 deg (J6) | 2.7 mm |
| -X-Y | 71 mm | 52 mm (then jerk J6 0.75 -> 0.82 of its bar) | J6 at its limit (0.42 deg left) | 0.81 deg (J6) | 3.1 mm |
