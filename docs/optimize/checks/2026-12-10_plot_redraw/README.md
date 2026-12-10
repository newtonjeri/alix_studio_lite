# Optimization page: plots blank after the first run shown (10 Dec 2026)

The Optimization page (UI 2.32) drew a run's six plots the first time only. Choosing another run, or the run that had
just ended, left every plot box empty: Plotly still held the traces (14 on RIGHT's trajectory, 2,500 points each) but
the box had no drawing in it. `plot()` in `web/lite/optimize.js` cleared the box and then called `Plotly.react`, which
updated its old drawing, already removed from the page. Fixed in eb67f6b7: the old plot is purged and the new one
drawn whole (Lite and Easy pages).

## What was checked

| Check | Before the fix | After |
|---|---|---|
| Lab run 10 Dec 13:32:56, shown first (both arms' feed, IMU, RIGHT's Program 21 file) | 6 plots drawn | 6 plots drawn |
| The same run chosen again | 0 of 6 drawn (`blank_before_fix.png`) | 6 drawn (`after_fix.png`) |
| Zoom RIGHT's trajectory to 20-30 s after a redraw | - | IMU and force plots follow to 20-30 s |
| RUN in Hardware sim on the stand-in: RIGHT uploads Program 21 to slot 99, pole and hand staged, program run, plots | - | done; its run shown with the trajectory, the IMU and force boxes saying why they are empty |
| Easy page | - | has 06 Optimization; draws the latest run |

On the lab's recording the page reads: RIGHT follows its file 0.33 deg (median) and 1.14 deg (p95), all 7,791 lines
reached, played in 39.7 s against the file's 38.95 s; peak contact force 63.3 N RIGHT, 21.7 N LEFT; the hand's
fitted weight 7.32 N and 7.25 N; the IMU at 400 Hz with 0 frames lost, peak rocking 5.0 deg/s.

## Running it again

1. `python3 docs/optimize/checks/2026-12-10_plot_redraw/make_lab_run.py <scratch>/logs`
2. Start a scratch Lite on a free port, its logs and projects outside Resources:
   `.venv/bin/python tools/run_lite.py --robot standin --port 8797 --no-browser --data <scratch>/data --logs <scratch>/logs --projects <scratch>/projects`
   (copy `Resources/Projects/Commode_C_17_10_2026` into `<scratch>/projects` first).
3. `node docs/optimize/checks/2026-12-10_plot_redraw/cdp_shot.mjs http://127.0.0.1:8797/ <scratch>/shots docs/optimize/checks/2026-12-10_plot_redraw/steps_redraw.json`
   logs in (operator PIN 1234), opens the project and the page, prints how many plots are drawn per box
   (`3,3,3 / 3,3,3` is all six), draws the run again, prints again, and saves a screenshot. Needs Node 22 or later
   (its WebSocket) and `/usr/bin/google-chrome`.
