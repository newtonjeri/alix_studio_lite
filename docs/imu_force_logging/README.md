# IMU and force data logging in ALIX Studio Lite

This guide is for anyone who wants to record the robot's motion and forces during a cleaning run and look at them
afterwards. It covers what Lite records, how to record a run, where the files go, and the tools that put the data on
one time axis.

## In short

1. Plug the IMU's USB cable into the computer that runs Lite, and start Lite on the real arms:
   `tools/run_lite.sh --robot realman`.
2. On the S2 page, in Real Machine Mode, keep **"Record the controllers' feed every 20 ms"** ticked (it is ticked by
   default), and press Run.
3. After the run, draw it:

       PYTHONPATH=src /usr/bin/python3 tools/imu_runs.py timeline Resources/Logs/<day> --match <date_hour> \
           --imu Resources/Logs/<day>/imu/<HHMMSS>_s2_both --out <a folder of yours>

   Open `timeline_left.png` and `timeline_right.png` (or the `.html` files, which you can zoom).

## 1. What is recorded

| Data | What it is | How often | When |
|---|---|---|---|
| Arm position | the seven joint angles of each arm, and the hand tip computed from them | every 20 ms | S2 runs in Real Machine Mode with the box ticked |
| Wrist force | the six-axis sensor between the arm and the hand: 3 forces, 3 moments | every 20 ms, in the same frames | the same |
| IMU | a Wheeltec N100 on the UGV's top plate: rotation rates and acceleration of the robot's base | 400 a second | with the arm data above, when the IMU is plugged in |
| Finger force | the Inspire hand's six finger forces (Modbus register 1582) | about twice a second, only between the arm's commands (see section 7) | whenever Lite is connected to the real arms |
| Pole height, finger angles | from Lite's readings | every 0.5 s | whenever Lite is connected |
| Run steps | each MoveJ, Program, pole and hand step and wait, with start and end times | as they happen | always |

The arm data and the IMU are stamped with the same clock (the Lite computer's monotonic clock), so they line up
without any extra syncing.

## 2. Before you record

**The IMU.** It sits at the centre of the UGV's top plate (465 x 445 mm): (-4, 0, 495) mm in the robot's base frame.
The tools assume the board lies flat with its marked X to the robot's front. If it is moved or turned, tell the
people who analyse the data.

Check it is seen, once per computer (no robot motion needed):

    .venv/bin/python tools/imu_n100.py ports              # expect one line: /dev/ttyUSB0 10c4:ea60 ... CP210x
    .venv/bin/python tools/imu_n100.py watch --seconds 20  # live numbers; tap the plate and watch them jump

If `ports` says NO PERMISSION, run the command it prints (`sudo usermod -aG dialout $USER`), then log out and in.
The full first-time setup of the IMU is in `docs/imu/RUNBOOK_step_A.md`.

**Lite.** Start it with `--robot realman` (without it Lite runs a stand-in and records nothing from the robot). Do not
start it with `--feed off`, which turns the arm recording off and hides the box on the S2 page.

## 3. Recording a run

1. Open the S2 page and switch to Real Machine Mode.
2. Make sure **"Record the controllers' feed every 20 ms"** is ticked. Programs play about 4.5 % slower while it
   records.
3. Press Run as usual.

If the IMU is not plugged in (or another program holds its port), Lite asks before the run starts:
**"The IMU is not detected"**. Choose **Not now**, connect it and press Run again, or **Run without the IMU** to run
with the arm data only.

A run that the UGV starts through the release card records in the same way: it uses the box as it was when the
sequence was released. Nobody is there to answer the IMU question, so a missing IMU is only written in the run's log.

Nothing else is needed. Finger force, pole height and the run steps are logged all the time.

## 4. Where the files are

Everything for one day is in `Resources/Logs/<YYYY-MM-DD>/` on the Lite computer. Example from 10 Dec 2026:

    Resources/Logs/2026-12-10/
      canfd/
        20261210_133058_LEFT_s2_01_PART_1.frames.jsonl     # arm data, one file per arm per part of the run
        20261210_133058_RIGHT_s2_01_PART_1.frames.jsonl
        20261210_133110_LEFT_s2_02_PART_2.frames.jsonl
        20261210_133110_RIGHT_s2_02_PART_2.frames.jsonl
      imu/
        133058_s2_both/                                     # the IMU, one folder per run (start time, arms)
          raw.bin  chunks.jsonl  meta.json  report.txt  report.json
      status.jsonl                                          # Lite's readings every 0.5 s, finger force included
      hardware.jsonl                                        # every step sent to the arms and its result
      lite.log                                              # the readable log (lab time)

Each part of a run (between the sequence's meeting points) has its own pair of arm files, with its own start time.
`imu/<HHMMSS>_s2_<arms>/report.txt` says whether the IMU recording is complete (frames lost, damaged, rate).

To work on another computer, copy the day's folder, or pull the repository if the lab has committed the logs.

## 5. Looking at a run

Run the tools from the repository folder. Either Python works:
- `PYTHONPATH=src /usr/bin/python3 ...` writes both the PNG pictures and the zoomable HTML pages;
- `.venv/bin/python ...` writes the PNG pictures only (plotly is not installed in the .venv).

### Everything on one time axis: `timeline`

    PYTHONPATH=src /usr/bin/python3 tools/imu_runs.py timeline Resources/Logs/2026-12-10 \
        --match 20261210_13 --imu Resources/Logs/2026-12-10/imu/133058_s2_both --out ~/imu_runs/133058

- `--match` picks the arm files whose names contain it. With `--imu`, only the time the IMU recorded is drawn, so a
  date and hour (`20261210_13`) is enough to catch every part of the run.
- Without `--imu`, it draws the arm files alone.
- `--out` keeps the results out of the logs folder. Without it, they go into the capture's `analysis/timeline/`.

It writes, for each arm:
- `timeline_<arm>.png` and `timeline_<arm>.html`, with these panels, top to bottom:
  - hand tip (x, y, z) and pole height, mm;
  - the contact force on the hand, N, in the robot's base axes, with its size, and the hand's own inertia (dashed),
    to tell a push from a swing;
  - finger force, g, one line per finger (only when readings fall inside the run);
  - the base's rotation rates (roll, pitch, yaw), deg/s;
  - the base's acceleration with gravity removed, m/s^2.

  Programs are shaded and named.
- `timeline.md`: the run's numbers in words (hand weight, sensor offsets, contact force sizes, IMU checks).
- `timeline.json`: the same, for scripts.

### Where the base jolts, and whether Lite's model predicts it: `analyse`

    cp -r Resources/Logs/2026-12-10/imu/133058_s2_both ~/imu_runs/cap_133058      # its results go inside the folder
    PYTHONPATH=src /usr/bin/python3 tools/imu_runs.py analyse ~/imu_runs/cap_133058 --logs Resources/Logs/2026-12-10

It finds the moments the base rocks above 5 times its noise, and says which arm step was running at each. Its
results go into `analysis/` inside the capture folder: `report.md`, `sections.csv`, `summary.json`, and a picture for
each Program.
- To tie each moment to the Program's file lines, the Program files must be in `Resources/Programs/<set>/<arm>/` or
  given with `--programs <folder>`.
- To compare with Lite's UGV-load model, add `--model-src <a checkout of the lite_auto_optimization branch>`. The
  model is not on the main branch yet. Without it, everything else is still reported.

### The wrist force alone: `wrist_force.py`

    PYTHONPATH=src /usr/bin/python3 tools/wrist_force.py fit \
        Resources/Logs/2026-12-10/canfd/20261210_133110_LEFT_s2_02_PART_2.frames.jsonl --out ~/imu_runs/force

It reports the hand's weight, the sensor's offsets and turn, the noise left over, and the contact force sizes, and
writes `<file>.force_fit.json`.

### A worked example

The 10 Dec runs, with every output and what they show: `docs/imu/checks/2026-12-10_first_lab_runs/README.md`.

## 6. Reading the files yourself

**Arm files** (`canfd/*.frames.jsonl`): one JSON object per line.

| Field | Unit | What it is |
|---|---|---|
| `t_mono` | s | the Lite computer's monotonic clock (the same as the IMU's) |
| `frame.joint_status.joint_position` | 0.001 deg | the seven joint angles |
| `frame.waypoint.position` | 0.001 mm | the tool point as the controller reports it |
| `frame.six_force_sensor.force` | 0.001 N, 0.001 N m | the wrist sensor's raw reading |
| `frame.six_force_sensor.zero_force` | the same | the controller's own load-compensated reading |

Do not plot `force` or `zero_force` as the contact force. Both carry offsets of tens to hundreds of newtons that
change between sessions, and their difference does not show the contact. Use `tools/wrist_force.py`, which fits the
offset and the hand's weight for each run and leaves the contact (`analyse()` in it returns the contact force per
frame). Why: `docs/wrist_force/README.md`.

**Finger force** (`status.jsonl`): one row every 0.5 s, `t` in Unix time (seconds).
- `arms.<left|right>.hand_force`: six values in grams, in this order: little, ring, middle, index, thumb bend,
  thumb rotate. Readings with the hand open are not zero (tens to a few hundred grams, some negative).
- `arms.<left|right>.hand_force_t`: the Unix time it was read. The same reading repeats in later rows until a new
  one is taken, so count readings by this time.
- `arms.<left|right>.hand`: the finger angles, 0 closed to 1000 open.

**IMU** (`imu/<HHMMSS>_s2_<arms>/`): `raw.bin` holds the bytes as the IMU sent them. `chunks.jsonl` says when each
piece arrived (`o` offset, `n` bytes, `t` Unix time, `m` monotonic time). Decode it with `load_imu(folder)` in
`tools/imu_runs.py`. That gives `t` on the monotonic clock, `gyro` in deg/s and `acc` in m/s^2 (gravity included),
both in the sensor's own axes. `tools/imu_n100.py check <folder>` checks a recording again.

**Clocks.**
- `t_mono` and the IMU's `t` are the same monotonic clock.
- `status.jsonl` and `hardware.jsonl` use Unix time. The tools match the two from the moment each recording
  started.
- `lite.log` is written in the lab's local time (UTC+8).

## 7. Things to know

- **Finger force is not read while a Program plays.** The hand shares its connection with the arm's commands, so
  Lite reads it only when no command runs and 0.5 s after the last one ended. In a sequence, that means the pauses
  between its parts, not during the cleaning moves. Reading it during Programs has not been decided yet.
- **The contact force's size in newtons is not yet checked** against a known weight. Its pattern and timing are
  reliable: about 0.2 to 0.6 N of noise when nothing touches the hand.
- **The wrist sensor's turn can change between days** (about 0 or 180 deg about the flange). The fit finds it each
  time. A recording of the wrist held still in several directions, passed with `--calib`, fixes it for a day.
- **The lag between the IMU and the arm data is not measured.** They share a clock, and on 10 Dec a base jolt and a
  hand force spike lined up within 0.3 s. Once the lag is measured, `--lag-ms` takes it off.
- **The IMU's axes are assumed** (marked X to the front, flat, `--mount 180,0,0`). On 10 Dec, gravity read within
  about 2 deg of straight down with them.
- **The IMU is recorded only with Real Machine Mode runs** started from the S2 page or by the UGV, from the run's
  start to its end (the lid and seat tasks in the run included). Moves made elsewhere in Lite do not record it. To
  record the IMU on its own, use `tools/imu_n100.py capture` (`docs/imu/RUNBOOK_step_A.md`).

## 8. More detail

| Document | What it covers |
|---|---|
| `docs/imu/PLAN.md` | the IMU plan: the sensor, its mount, the steps to good data, the tools |
| `docs/imu/RUNBOOK_step_A.md` | setting up and checking the IMU at the lab |
| `docs/wrist_force/README.md` | what the wrist sensor's fields hold, and how the contact force is found |
| `docs/hand_force/REPORT.md` | the finger force: what has been measured, and what it can tell |
| `docs/imu/checks/2026-12-10_first_lab_runs/` | the first lab runs with all of it |

Tests for the tools: `tests/test_imu_runs.py`, `tests/test_wrist_force.py`, `tests/test_imu_n100.py`; for the finger
force logging: `tests/test_robot_link.py`.
