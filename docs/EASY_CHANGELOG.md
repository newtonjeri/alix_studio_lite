# ALIX Studio Lite EASY: changelog

A copy of the ASL UI for non-technical operators, at `http://127.0.0.1:8766/easy/index.html`
(files in `src/alix_studio_lite/web/easy/`). The normal Lite (UI 2.32.0, `web/index.html` + `web/lite/`) and the
server are not changed: both pages use the same Lite, the same robot and the same projects.

Start: `bash tools/run_robot_easy.sh`, or the "ALIX Studio Lite Easy" desktop icon (`bash tools/install_shortcut_easy.sh` once).

## Easy 1.0.4 — 10 Dec 2026

### Added
- **06 Optimization**, the same page as the normal Lite's (UI 2.32.0): a program on each arm run together, then its
  file, the IMU and the contact force plotted per arm. With the fix for its blank plots when another run is chosen.

## Easy 1.0.3 — 10 Dec 2026

### Fixed
- **The whole page was slow (Project Manager's Open answered late).** The plain-words watcher re-read the whole page
  at every change anywhere, and the traffic light rewrote itself at every status update (about 3 times a second)
  even when nothing had changed, which set the watcher off again: the Dell logged about 90 freezes a minute
  (5-13 s of every minute) against 4-8 for the normal Lite. Now the light is only written when its message changes,
  and the watcher only looks at the part of the page that changed. Measured with the CPU slowed 6x and the status
  arriving 3 times a second: 28 freezes (2.2 s) in 15 s before, 3 (0.18 s) now, the same as the normal Lite.

## Easy 1.0.2 — 8 Dec 2026

### Removed
- **Tune: the Analyze step** (automatic speed optimisation analysis). The pipeline is now 5 steps: Source, Setup,
  Review, Generate, Compare ("Step n of 5"); Next from Review goes to Generate, Back from Generate to Review. Review no
  longer runs the analysis or shades its suggested regions on the plot; the scale regions you drag stay as before.

## Easy 1.0.1 — 8 Dec 2026

### Fixed
- **Tune: choosing a region on the plot froze the page** ("Page Unresponsive") and no region was added. Plotly's
  box-select recomputed and redrew all 7 joints' points at every mouse move, and Easy's plain-words watcher re-read
  the page at each of those plot changes. A region is now dragged with a light box of Lite's own (`tune.js`
  `dragSelect`): press on the plot, drag across the rows, release; a plain click still moves the 3D to that moment.
  The plain-words watcher now ignores plots, 3D views and drawings.

## Easy 1.0 — 8 Dec 2026 (on ASL UI 2.31.0)

### Added
- **Traffic light** in the top bar (`web/easy/lite/easy.js`, `easy.css`): one sentence and, where it helps, one Fix button.
  - green "Robot ready · Practice in 3D / Practice on the robot / LIVE: the robot moves"
  - orange, with a button: not connected → **Connect**; stopped → **Reset**; a joint off → **Switch on** (ticks asked
    first); an arm or a hand / pole not answering, or an error code → **Check** (opens Robot & mode)
  - red: an E-stop pressed (release it); opened without the real robot (start it from the desktop icon)
  - it replaces three chips (joints, Recover all, stand-in), so the top bar stays on one line
- **Plain words** on buttons, tabs, headings and table heads: Practice in 3D / Practice (robot still) / Live robot,
  Saved position(s), Robot program no., Reset all, Teach by hand, Robot files, Join recordings, Cleaning order.
  Data, file names and typed text are never changed.
- **What to do next** at the end of every warning and error message (E-stop, connection, joints, hand / pole,
  collision, camera; otherwise "try again; if it happens again, call the engineer").
- Bigger STOP BOTH, buttons and messages; window title and version chip "Easy 1.0 · v2.31.0".
