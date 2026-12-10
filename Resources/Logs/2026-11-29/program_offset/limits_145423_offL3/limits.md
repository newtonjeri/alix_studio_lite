# How far offL3.txt can be moved (right arm, pole 150 mm, 14,511 lines)

Taught file, each joint's smallest margin to its limit (deg): J1 155.5, J2 31.66, J3 148.01, J4 43.69, J5 159.98, J6 22.06, J7 347.97; reach margin 76.1 mm.

| UGV offset | path exists up to | runs at its own timing up to | what stops the path | smallest joint margin at the path limit | reach margin there |
|---|---|---|---|---|---|
| +X | 161 mm | 49 mm (then acceleration J3 1.65 -> 1.81 of its bar) | J2 at its limit (0.42 deg left) | 0.52 deg (J2) | 121.6 mm |
| -X | 107 mm | 107 mm (then the path stops) | past the arm's reach (the arm straight) from 25.38 s | 16.45 deg (J6) | 1.4 mm |
| +Y | 250+ mm | 88 mm (then speed J4 0.27 -> 0.30 of its bar) | nothing up to the end of the steps tried | 7.95 deg (J6) | 12.9 mm |
| -Y | 138 mm | 127 mm (then speed J4 0.27 -> 0.30 of its bar) | past the arm's reach (the arm straight) from 25.80 s | 17.31 deg (J6) | 0.5 mm |
| +yaw | 45+ deg | 16.7 deg (then speed J4 0.27 -> 0.30 of its bar) | nothing up to the end of the steps tried | 7.4 deg (J6) | 22.5 mm |
| -yaw | 18.8 deg | 18.8 deg (then speed J4 0.27 -> 0.30 of its bar) | past the arm's reach (the arm straight) from 25.75 s | 17.17 deg (J6) | 0.5 mm |
| +X+Y | 230 mm | 116 mm (then speed J4 0.27 -> 0.30 of its bar) | J2 at its limit (0.48 deg left) | 0.62 deg (J2) | 90.7 mm |
| +X-Y | 250+ mm | 58 mm (then acceleration J3 1.65 -> 1.81 of its bar) | nothing up to the end of the steps tried | 4.03 deg (J6) | 32.8 mm |
| -X+Y | 137 mm | 102 mm (then speed J4 0.27 -> 0.30 of its bar) | past the arm's reach (the arm straight) from 8.38 s | 15.47 deg (J6) | 1.1 mm |
| -X-Y | 97 mm | 97 mm (then the path stops) | past the arm's reach (the arm straight) from 25.76 s | 18.72 deg (J6) | 0.4 mm |
