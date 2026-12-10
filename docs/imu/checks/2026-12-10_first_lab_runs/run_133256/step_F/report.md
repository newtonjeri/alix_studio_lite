# IMU against the arms: cap_133256

- Capture: 23,021 IMU frames at 400.0 per second, 0 lost, 0 damaged; 57.5 s.
- Clocks: the sensor's runs +28.1 ppm against the laptop's; frames reach the laptop 0.3 ms (median) and 68.1 ms (99 %) after the earliest.
- Gyro bias (base axes, deg/s): start +0.029 -0.001 -0.043; end +0.029 -0.001 -0.043; from the first and last 29 s.
- Gravity at rest in base axes (m/s^2): -0.36 -0.11 +9.77. With the mount right it is about 0 0 +9.81; anything else means --mount (180,0,0) is wrong.
- Noise floor 0.0582 deg/s RMS, from the run's quietest seconds (no --floor given: a step C capture is better); the bar is 5 x that: 0.2908 deg/s.
- Low-pass 30 Hz for the peaks, 8 Hz for the model check.

## Does Lite's model predict the rocking?

| Prediction | Axis | Lag, ms (IMU later +) | Gain, deg per N m | Share explained (R^2) |
|---|---|---|---|---|
| model | roll | +60 | 0.005823 | 0.285 |
| model | pitch | +230 | -0.005044 | 0.130 |
| model + weight | roll | +60 | 0.005262 | 0.283 |
| model + weight | pitch | +230 | -0.00473 | 0.122 |

"model" is the dynamic load Lite's optimiser limits; "model + weight" adds the arm's weight moving over the base, which the model leaves out. Each is compared as its rate of change; the gain is the tilt per newton metre (its sign follows the axes). Pole moves are not modelled: the model holds the pole still.

## Program runs

| Arm | Program | File | Match, deg | Note |
|---|---|---|---|---|
| LEFT | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | - | - | no file named 21_L_P1_pl50_cp_imu_v1p1.txt... in Resources/Programs or --programs |
| RIGHT | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - | no file named 21_R_P1_pl200_cp_imu_v1p1.txt... in Resources/Programs or --programs |

Match: how far the feed's joints are from the file's matched lines (median, all joints).

## Peaks above the bar (36; the 20 strongest here, in time order; all in sections.csv)

| Time s | Peak deg/s | Roll, pitch | Above the bar from s, for s | Horiz. acc m/s^2 | Jerk m/s^3 | At 8 Hz, deg/s: measured, model, model + weight | LEFT step | RIGHT step | Lines (+-0.25 s) | In the file |
|---|---|---|---|---|---|---|---|---|---|---|
| 16.36 | 2.698 | +0.719, +2.600 | 14.26, 39.65 | 1.205 | 75.55 | 2.007, 1.568, 1.405 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 17.87 | 5.001 | -2.557, -4.298 | 14.26, 39.65 | 2.049 | 84.29 | 4.279, 0.809, 0.835 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 19.00 | 3.423 | -1.555, -3.049 | 14.26, 39.65 | 1.459 | 64.06 | 2.826, 0.593, 0.597 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 20.23 | 3.897 | -1.992, -3.349 | 14.26, 39.65 | 1.769 | 117.30 | 3.113, 0.520, 0.628 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 21.91 | 3.146 | -1.866, -2.533 | 14.26, 39.65 | 1.137 | 75.61 | 2.254, 0.867, 0.852 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 23.41 | 4.090 | +3.051, +2.724 | 14.26, 39.65 | 1.715 | 95.02 | 3.221, 2.304, 2.178 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 24.85 | 1.867 | -0.317, -1.839 | 14.26, 39.65 | 0.825 | 75.80 | 0.883, 0.507, 0.555 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 26.62 | 1.455 | -0.328, +1.417 | 14.26, 39.65 | 0.797 | 87.36 | 1.015, 0.655, 0.582 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 27.69 | 2.146 | -0.220, -2.135 | 14.26, 39.65 | 0.902 | 93.51 | 1.410, 0.750, 0.771 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 29.11 | 3.064 | +1.027, +2.887 | 14.26, 39.65 | 1.463 | 91.81 | 2.497, 0.704, 0.692 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 33.91 | 2.700 | +0.046, +2.700 | 14.26, 39.65 | 1.091 | 93.55 | 1.821, 0.503, 0.480 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 36.00 | 1.976 | -0.630, +1.873 | 14.26, 39.65 | 1.122 | 104.16 | 1.007, 0.944, 0.872 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 37.74 | 1.774 | -0.516, -1.697 | 14.26, 39.65 | 0.735 | 48.07 | 1.495, 0.406, 0.410 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 39.43 | 4.179 | +1.098, +4.032 | 14.26, 39.65 | 1.651 | 85.33 | 3.858, 1.538, 1.431 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 40.61 | 1.401 | +0.332, +1.361 | 14.26, 39.65 | 0.693 | 91.82 | 0.970, 0.530, 0.482 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 43.89 | 1.570 | +0.055, -1.569 | 14.26, 39.65 | 0.659 | 65.54 | 1.221, 0.588, 0.582 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 46.58 | 1.723 | +0.309, +1.695 | 14.26, 39.65 | 0.824 | 90.47 | 1.238, 0.637, 0.608 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 49.09 | 2.467 | -1.014, -2.249 | 14.26, 39.65 | 0.963 | 82.52 | 1.916, 0.702, 0.701 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 50.75 | 3.345 | +1.478, +3.001 | 14.26, 39.65 | 1.395 | 152.46 | 2.480, 1.065, 0.995 | Program 21 21_L_P1_pl50_cp_imu_v1p1.txt | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |
| 53.05 | 1.775 | -0.303, -1.749 | 14.26, 39.65 | 0.908 | 132.76 | 0.823, 0.726, 0.735 | WAIT (ended early) | Program 21 21_R_P1_pl200_cp_imu_v1p1.txt | - | - |

## Graphs

![overview.png](overview.png)
![run_01_left_21_L_P1_pl50_cp_imu_v1p1_txt.png](run_01_left_21_L_P1_pl50_cp_imu_v1p1_txt.png)
![run_02_right_21_R_P1_pl200_cp_imu_v1p1_txt.png](run_02_right_21_R_P1_pl200_cp_imu_v1p1_txt.png)
