# IMU against the arms: cap_133058

- Capture: 25,270 IMU frames at 400.0 per second, 0 lost, 0 damaged; 63.2 s.
- Clocks: the sensor's runs +35.3 ppm against the laptop's; frames reach the laptop 0.3 ms (median) and 61.3 ms (99 %) after the earliest.
- Gyro bias (base axes, deg/s): start +0.037 +0.008 -0.037; end +0.043 +0.014 -0.036; from 3 s when the feed shows every arm still (2 stretch(es), from 1 s after a stop).
- Gravity at rest in base axes (m/s^2): -0.37 -0.10 +9.77. With the mount right it is about 0 0 +9.81; anything else means --mount (180,0,0) is wrong.
- Noise floor 0.0846 deg/s RMS, from the run's quietest seconds (no --floor given: a step C capture is better); the bar is 5 x that: 0.4229 deg/s.
- Low-pass 30 Hz for the peaks, 8 Hz for the model check.

## Does Lite's model predict the rocking?

| Prediction | Axis | Lag, ms (IMU later +) | Gain, deg per N m | Share explained (R^2) |
|---|---|---|---|---|
| model | roll | +180 | -0.006211 | 0.038 |
| model | pitch | +60 | 0.005436 | 0.073 |
| model + weight | roll | +180 | -0.005308 | 0.033 |
| model + weight | pitch | +60 | 0.005325 | 0.076 |

"model" is the dynamic load Lite's optimiser limits; "model + weight" adds the arm's weight moving over the base, which the model leaves out. Each is compared as its rate of change; the gain is the tilt per newton metre (its sign follows the axes). Pole moves are not modelled: the model holds the pole still.

## Program runs

| Arm | Program | File | Match, deg | Note |
|---|---|---|---|---|
| RIGHT | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - | no file named 21_R_P1_pl200_cp_imu_v1p1.txt... in Resources/Programs or --programs |
| LEFT | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | - | - | no file named 21_L_P1_pl50_cp_imu_v1p1.txt... in Resources/Programs or --programs |

Match: how far the feed's joints are from the file's matched lines (median, all joints).

## Peaks above the bar (39; the 20 strongest here, in time order; all in sections.csv)

| Time s | Peak deg/s | Roll, pitch | Above the bar from s, for s | Horiz. acc m/s^2 | Jerk m/s^3 | At 8 Hz, deg/s: measured, model, model + weight | LEFT step | RIGHT step | Lines (+-0.25 s) | In the file |
|---|---|---|---|---|---|---|---|---|---|---|
| 18.07 | 2.861 | +0.748, +2.762 | 16.61, 39.75 | 1.193 | 88.10 | 2.187, 1.643, 1.580 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 20.25 | 3.352 | +1.744, +2.863 | 16.61, 39.75 | 1.717 | 129.41 | 2.227, 0.832, 0.831 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 21.92 | 2.275 | +0.648, -2.181 | 16.61, 39.75 | 1.131 | 77.34 | 1.419, 1.135, 1.061 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 23.01 | 2.728 | +1.043, +2.521 | 16.61, 39.75 | 1.111 | 132.97 | 1.296, 0.496, 0.485 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 24.96 | 5.985 | +4.368, +4.092 | 16.61, 39.75 | 2.913 | 316.37 | 2.769, 2.185, 1.941 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 27.64 | 2.212 | +0.263, +2.196 | 16.61, 39.75 | 0.930 | 65.85 | 2.014, 0.499, 0.599 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 35.84 | 3.224 | +1.862, +2.632 | 16.61, 39.75 | 1.187 | 102.61 | 2.497, 0.407, 0.390 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 36.99 | 2.257 | -1.181, -1.924 | 16.61, 39.75 | 1.229 | 112.86 | 1.912, 0.531, 0.496 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 38.65 | 2.060 | +0.774, +1.909 | 16.61, 39.75 | 0.946 | 51.37 | 1.786, 0.735, 0.721 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 40.53 | 3.965 | +1.054, +3.822 | 16.61, 39.75 | 1.522 | 114.68 | 3.329, 3.392, 3.346 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 41.79 | 5.770 | -5.768, +0.154 | 16.61, 39.75 | 4.499 | 388.48 | 2.305, 0.829, 0.828 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 43.33 | 5.563 | +5.084, +2.257 | 16.61, 39.75 | 2.049 | 75.20 | 5.162, 0.409, 0.400 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 44.64 | 5.455 | +5.400, +0.773 | 16.61, 39.75 | 2.019 | 100.26 | 4.742, 0.704, 0.707 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 46.00 | 2.285 | +0.723, +2.167 | 16.61, 39.75 | 0.765 | 61.51 | 1.752, 0.712, 0.743 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 49.91 | 3.143 | +0.171, -3.139 | 16.61, 39.75 | 1.335 | 82.27 | 2.731, 0.675, 0.651 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 51.06 | 3.282 | +1.853, +2.709 | 16.61, 39.75 | 1.082 | 80.43 | 2.306, 0.870, 0.880 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 53.45 | 8.616 | -5.505, -6.627 | 16.61, 39.75 | 2.825 | 104.20 | 7.932, 0.698, 0.710 | WAIT (ended early) | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 55.06 | 6.946 | +1.136, +6.853 | 16.61, 39.75 | 2.612 | 86.19 | 7.129, 0.682, 0.715 | WAIT (ended early) | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 57.33 | 11.854 | +11.659, +2.141 | 56.63, 2.81 | 4.984 | 216.67 | 11.139, 0.279, 0.244 | WAIT (ended early) | WAIT (ended early) | - | - |
| 58.43 | 2.716 | -1.076, +2.493 | 56.63, 2.81 | 1.569 | 42.08 | 3.457, 0.144, 0.126 | WAIT (ended early) | WAIT (ended early) | - | - |

## Graphs

![overview.png](overview.png)
![run_01_right_21_R_P1_pl200_cp_imu_v1p1_txt.png](run_01_right_21_R_P1_pl200_cp_imu_v1p1_txt.png)
![run_02_left_21_L_P1_pl50_cp_imu_v1p1_txt.png](run_02_left_21_L_P1_pl50_cp_imu_v1p1_txt.png)
