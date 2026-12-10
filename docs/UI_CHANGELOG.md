# ASL UI changelog

## v2.32.0 — 10 Dec 2026

### Added
- **06 Optimization: run a program on each arm and compare its file, the IMU and the contact force.** A new page
  after Activity Logs. Choose a stored program for each arm, or upload a .txt from this computer into a program ID,
  then RUN: both arms start together, each with its pole and hand staged first (Hardware sim or Real robot). Each
  arm's feed is recorded every 20 ms and the IMU beside it (real arms only), all on one clock. Per arm (LEFT on the
  left half, RIGHT on the right), three plots that zoom together: the file's joints with the joints the arm reached,
  the IMU's rotation rates and rocking, and the contact force on the hand (the sensor's offsets and the hand's weight
  fitted per run and taken out). Above them: the peak contact force, the fitted hand weight, how closely the arm
  followed the file, and the IMU's peak rocking. Each run is kept in the day's log folder under `optimize/` and can be
  opened again from **Runs**. Not yet run at the lab.

### Fixed
- **A run's plots were blank when another run was chosen, or when a run had just finished:** only the first run shown
  drew. Checked on the lab's 10 Dec 13:32:56 recording (Program 21, both arms, with the IMU): all six plots draw each
  time, and the three plots of an arm still zoom together.

## v2.31.0 — 8 Dec 2026

### Fixed
- **No more lag on the login and project screens after a start with the real arms.** The wrist camera's lid and seat
  checks (perception) were loaded in the background as the page opened and held Lite's server for about 25 s: the login
  answered late and the project opened only when they were ready (8 Dec: 26.3 s, the project at 13:02:20). They are now
  loaded before Lite's window opens; the terminal says "Preparing the wrist camera's lid and seat checks..." and then
  how long it took. The window opens about 15-30 s after the start, then every screen answers at once. A start
  without the real arms (stand-in) is unchanged.
- **Open answers in about 2 s and no longer seems to hang (10 Dec).** Opening a project re-read every recording of
  the fixture's library 51 times (about 5.4 million lines): 7 s on the stand-in, 13 s with the real arms, and each
  extra click started another load. The library is now read once and again only when a file changes; Open, Continue
  Last Project and Open / Manage's Open say "Opening…" and are disabled while it loads, and a second click waits for
  the first (Lite and Easy pages).

### Added
- **IMU circle in the top bar (10 Dec),** after L, R and CAM: green when the IMU (the N100's CP210x USB chip) is found
  and ready, or recording with a run; yellow when it is plugged in but cannot be used (no serial port, no permission,
  more than one chip like it); red when it is not plugged in. Its title says why. The port is never opened for it, so
  it cannot disturb a recording; a port held by another program still shows only when a run tries to record.

## v2.30.0 — 2 Dec 2026

### Added
- **S2: the speed of Global Point rows set at once.** In each arm's GLOBAL POINT tab, under + ADD GLOBAL: a "Global
  Points speed %" (1-100) with **SELECTED ROW**, **ALL LEFT / RIGHT GLOBAL POINTS** and **ALL GLOBAL POINTS, BOTH
  ARMS**. Only Global Point rows (MoveJ / MoveL) change; Programs, Poles, Hands, Waits keep theirs. The changed rows are
  highlighted 30 s; UNDO brings the old speeds back.

### Fixed
- A row without an id of its own is never highlighted as new (it could mark every such row).

## v2.29.0 — 2 Dec 2026

### Added
- **RECOVER ALL**: one press recovers every arm waiting for Recover (its E-stop released, or held after STOP), one
  after the other; an arm that is refused is named, the other still recovered. Shown in orange, naming the arms
  ("RECOVER ALL (LEFT + RIGHT)"), in **Robot & mode** beside Connect all / Disconnect all and in the **top bar** beside
  the mode chip, only while an arm needs it. Each arm's own Recover stays.

## v2.28.0 — 2 Dec 2026

### Added
- **Connecting the real arms refreshes everything read from the controllers.** After Connect / Connect all (Robot &
  mode) links an arm, Lite reads its controller completely (programs and global points) and every list follows: S2's
  programs and points (and the rows not on the controller marked), S1's program slots, the start-pose lists, the
  Trajectory Viewer's tables and Data Management when open. A message says how many programs each arm holds.

## v2.27.0 — 2 Dec 2026

### Added (S2 Sequence tab, each arm)
- **↶ UNDO / ↷ REDO** (up to 50 steps per arm): every add, move, duplicate, remove, clear and loaded file.
- **— MINIMIZE / ＋ EXPAND** beside the arm's title (expanded by default): minimized shows the first 5 rows and a
  "… n more rows: EXPAND" button, no scroll bar.
- **A new row goes below the row you clicked** (at the end when no row was clicked); the next one goes below it, so
  rows added one after another stay in order. Lid / seat tasks and INSPECT go below the clicked row on each arm.
- **A new row is highlighted green for 30 seconds** (added, duplicated, Meet, Wait-for, lid / seat, INSPECT).
- **The file name** of the arm's sequence beside its title ("File: left_seq.json", "• edited" in orange after a change
  not saved yet; "not saved yet" when it has none).
- **SAVE AS** beside SAVE: asks for a name and a folder. **SAVE** writes the file it was loaded from or last saved to
  again (Chrome keeps the file while the page is open); with no file yet it asks like SAVE AS. LOAD opens a file the
  same way, so SAVE can write it back.

## v2.26.0 — 2 Dec 2026

### Changed
- **S2's LEFT and RIGHT tables show every row**: no scroll box inside them (it held about 8 rows), rows a little more
  compact; only the page scrolls, and both arms' rows line up side by side.

## v2.25.0 — 2 Dec 2026

### Changed
- S2's POLE (MM) and HAND columns are filled **only on Program rows** (the trajectory files): each program's own pole
  and hand, or an orange "?" when not known. Pole, Hand, Wait, Meet and other rows leave them empty.

## v2.24.0 — 2 Dec 2026

### Added
- **S2's LEFT and RIGHT sequence tables show POLE (MM) and HAND** (view only): the pole and hand each row leaves the
  arm with. A Pole or Hand row sets them; a Program stages its own (where known: the controllers' list now carries each
  program's pole and hand, `api_workflow` sources `stage`); a lid or seat task puts back what was before it. Bold: set
  by this row; grey: carried on; orange "?": a Program whose pole and hand are not known. The hand shows as Cleaning
  Pose / Grip / Open, or its six values.

### Changed
- **Merge + Sequence uses the full screen width**, so the LEFT and RIGHT windows are wider.

## v2.23.0 — 2 Dec 2026

### Changed
- **The long explanation paragraphs are hidden everywhere** (e.g. S2's "Mix stored Programs, Pole, 6-channel Hand…",
  S1's "Which files merge…", the Simulation note, the page subtitles of 90 characters or more). Kept: short subtitles,
  every status line, message, warning box, alert and confirmation, and any text about safety / E-stop.
  (`web/lite/ng.js` hideHelp; it also catches text drawn later.)

## v2.22.0 — 2 Dec 2026

### Changed
- **Every confirmation with a list is a checklist**: each line has a tick box, and the button that goes ahead (Start,
  Power OFF, Yes, move…) is enabled only when all are ticked ("1 left to tick"). Cancel / Escape as before.
- **S2 Real Machine run asks once.** "Run it without simulating it first?" and "The IMU is not detected" are no longer
  separate pop-ups before the safety card: they are extra lines to tick in the one card, with the two safety checks,
  then **Start**. (In Hardware sim, where no safety card is asked, the extra lines are asked in one card.)

## v2.21.0 — 2 Dec 2026

### Changed
- **Activity Logs shows this session only**: the events since Lite was started (`/api/lite/hello` gives `started`).
  The From / To dates and the Today / Last 24 Hours buttons are removed; Category, Result, Search and Clear Filters
  stay. Earlier sessions and days stay in the log files (Resources/Logs) and are not shown on the page.

## v2.20.0 — 2 Dec 2026

### Changed
- **Activity Logs open faster and show only what matters.**
  - No longer recorded: button clicks, scrolling, typing ("Input updated", "Setting changed"), the 30 s "Session
    active" heartbeat, application hidden / visible (an error or warning among them is still kept). The server drops
    them too (`api_v2.AUDIT_NOISE`).
  - No longer logged by the server: the page's project autosaves (`PUT /api/projects/…`) and the 3D's frame reads,
    unless refused. Every other change, job result and controller command is logged as before.
  - Not shown: such events already in today's logs.
  - The table draws the newest 300 events that match the filters (it redrew every row every second); the filters,
    the search and Export still use all of them.

## v2.19.0 — 2 Dec 2026

### Fixed
- **Preview Region Workflow shows every region image whole**, scaled to fit its box (they were cut at the bottom:
  the image's height did not hold in its box). The boxes are a little taller (240 px). A click still opens the image
  full size, now always above the preview window.

## v2.18.0 — 2 Dec 2026

### Changed
- **Project Summary rearranged.** A progress bar ("n / 22 tasks complete · n in progress") and filter chips with
  counts (All, Complete, In progress, Pending) above the table. Each task row is now: Step · Source task · **Overall
  status** | a **LEFT ARM** block (image, region, status, approved setup; blue) | a **RIGHT ARM** block (orange) | Action.
  Smaller region images (more tasks on the screen), headers stay in view while scrolling, the summary cards are more
  compact. A COMPLETE task has **View** (its latest update) beside **Edit / Redo**.

## v2.17.0 — 2 Dec 2026

### Changed
- **A COMPLETE task opens to view its latest update.** Clicking it in the Cleaning Task Queue (or Go on) opens it at
  Save & Review with its latest recording, without the Edit / Redo question and without reopening it; the banner says
  it is complete and keeps **Edit / Redo Approved Task** for changing it. LEFT / RIGHT and the other stages can be
  looked at.
- **Region Teaching asks only for the pole height, the hand preset and the UGV placement (standoff)**: still required
  (Applied / saved) before Drag & Teach. No longer required:
  - Setup & Safety's five checks as a lock on Region Teaching, Drag & Teach and the moves to a start (they stay a
    checklist; a move on the real robot still asks its own confirmation);
  - the arm lock until Real Test: the other arm, an earlier stage or another task can be opened at any time (not while
    drag teaching runs);
  - the red stars on everything else in Region Teaching.

## v2.16.0 — 2 Dec 2026

### Changed
- **Data Management's status line is one short line per arm** (address · read time · programs · global points); the
  list of programs kept / not kept in the project moved to its hover text.
- **Download says first what it can include.** A program uploaded from elsewhere has no file on this computer and
  RealMan's API cannot read its points back: when none of the chosen ones can be included, Lite says so (naming them)
  and offers the list only; otherwise the message says "n of m included" and names the ones left out.
- **programs.csv** writes "not known" for an unknown pole or hand, "not Lite (uploaded elsewhere)", "not included"
  and why, instead of empty cells.

## v2.15.0 — 2 Dec 2026

### Changed
- **Data Management shows both arms side by side** (full screen): a LEFT ARM table and a RIGHT ARM table, each with its
  own status line, ↻ refresh and pages; the tabs, the search, the sorting and the tick boxes apply to both. Both arms
  are read when the window opens; **↻ Refresh both** reads them again. The LEFT ARM / RIGHT ARM switch is gone.
- To fit two tables, Graphical Program leaves out Create Time, Edit Time and File Size, and Global Points leaves out
  Work Frame, Tool Frame and Time: they are in each row's hover text.
- **Save programs to the project** saves both arms' programs at once.

## v2.14.0 — 2 Dec 2026

### Changed
- **Trajectory Viewer, Your files as two tables (LEFT | RIGHT)**, open by default: Name, Time, Pole (mm), Hand, **On
  controller** (the Program slot that holds this very file, or "not uploaded") and View / ⇪ upload / ✎ / ✕.
- Under each arm's files: **"On the controller, uploaded elsewhere"**: the programs on that controller Lite did not send
  (teach pendant, its web page, another computer), with their pole and hand where known, Set / ✎ and Run.

### Added
- **Data Management: download all or selected programs.** A tick box on each Graphical Program row (and one for the
  whole page; ticks on both arms are kept), **⬇ Download selected (n)** and **⬇ Download all**: one .zip with LEFT/ and
  RIGHT/ (each program's .txt as `<slot>_<file>`), **programs.csv** (arm, slot, name, pole, hand, sent by, note) and
  README.txt. RealMan's API cannot read a program's points back from a controller, so a program uploaded from
  elsewhere is included only when its file is on this computer (found by its name); the others are named in README.txt
  and programs.csv. API: `GET /api/library/programs/download?left=1,2&right=5` (or `all=1`).

## v2.13.0 — 2 Dec 2026

### Added
- **Upload .txt files / Upload a folder now upload to the controller too.** After the arm and the pole and hand, a
  window asks the **Program ID** (1-100) for each file, proposed from the number its name starts with (71_L_… → 71);
  untick a file to keep it only in Your files, or "Only keep in Your files" for all. Two files for the same slot are
  refused. A slot holding another program asks before it is replaced. Each file's pole and hand are recorded as the
  program's own (every run from its slot stages them first).
- **The upload status is said:** a log under the upload buttons, file by file with the time ("✓ … → LEFT program 71:
  uploaded and read back", "✕ … : why"), a summary in the status bar and a toast; the controllers' list is read again
  after it.
- **⇪ on each row of Your files:** upload that file later (asks its Program ID).
- Not in Visual sim (nothing is sent there): the window says to choose Hardware sim or Real robot.
- API: `POST /api/library/{file id}/send` `{program_id, replace, confirmed}`.

## v2.12.0 — 2 Dec 2026

### Changed
- **Trajectory Viewer, new layout:** the programs on the controllers come first, as **two tables side by side, LEFT |
  RIGHT**, with the columns #, Name, Time, **Pole (mm)**, **Hand** (its name and its six values), Sent by (Lite / Other;
  hover for the full note) and the buttons (Set or ✎ pole and hand, View, Run). Headers stay in view while scrolling.
- **Filters beside the search:** pole and hand known / not known, sent by Lite / not by Lite, pole height (the heights
  the programs have), sort by number, name, pole or run time, and Clear filters. The search also finds hand values.
- **Your uploaded files** fold under the tables; the **replay (simulation)** — 3D, Play / Pause, the joint plot and the
  checks — is below them. View scrolls down to it.

## v2.11.0 — 2 Dec 2026

### Fixed
- **The chosen button is highlighted again** in S2's Execution mode and What to run (the macOS buttons had covered the
  page's own highlight): Simulation Mode and the chosen "What to run" in blue, **Real Machine Mode in red** (as the
  REAL ROBOT chip), in light and dark.

## v2.10.0 — 2 Dec 2026

### Changed
- **The speed slider now sets the controllers' own speed** (what the teach pendant's speed shows), for both arms:
  when the slider is moved and when an arm connects. Lite no longer puts back the speed the controller had before:
  after every move, on disconnecting and when Lite closes, each controller keeps the slider's speed. An arm that is
  running or drag-teaching gets it when that ends. The message after moving the slider says what each arm took.

## v2.9.0 — 2 Dec 2026

### Changed
- **S2 Sequence reads the controllers by itself:** Refresh Programs and Refresh Global Points now run automatically when
  you open the Sequence page and after you load a sequence .json (loading both arms' files one after the other gives
  one read). Not while a sequence runs. The buttons still work for a read on demand.

## v2.8.0 — 2 Dec 2026

### Added
- **Joints not enabled are now shown** (the LEFT arm beeped and its pendant said "J6 not enabled" while Lite said all
  was good). Each reading also asks the controller every joint's enable state and error flag (once a second,
  `rm_get_joint_en_state`, `rm_get_joint_err_flag`). A joint not enabled or in error shows:
  - a red chip in the top bar ("L J6 NOT enabled"; click it to open Robot & mode),
  - a red box on that arm's card in Robot & mode with **Enable joints** (confirmed first; clears the joint's error and
    enables it, as the pendant's Clear Error and Enable buttons; read back),
  - "joints …" in the arm's live line. With every joint fine the card says "Joints: all 7 enabled, no joint errors".
  API: `GET /api/robots/{side}/joints`, `POST /api/robots/{side}/enable-joints` (`confirmed`).

### Fixed
- **Robot & mode's close button (✕) is always visible**: the window sits at the top and only its content scrolls.
- **Connect all no longer makes the window jump**: it no longer re-centres as the arms' cards grow.

## v2.7.0 — 2 Dec 2026

### Changed
- **New logo:** the blue Butterfli butterfly in the top bar, on the log-in screen and as the browser tab's icon
  (`web/lite/butterfli_logo.png`, background made see-through so it suits light and dark).

## v2.6.0 — 2 Dec 2026

### Changed
- **One look: macOS** (was Theme D). Themes A iOS, B Aurora and C Classic and the Theme menu are removed; the moon
  button still switches light / dark. A browser that had chosen another theme now shows macOS.

### Fixed
- **Connect all with no arm data:** when Lite was started without the real arms (the stand-in, `run_lite.sh` without
  `--robot realman`), Robot & mode now says so at the top in a warning box with the command to use
  (`bash tools/run_robot.sh`), and each arm reads "Stand-in only (no arm data)" instead of "Connected".

## v2.5.0 — 2 Dec 2026

### Added
- **Theme D — macOS** in the Theme menu (A iOS stays the default and is unchanged; B Aurora and C Classic stay too).
  macOS Sonoma's look: light window greys (no plain white), the selected step in the left menu filled blue as in
  Finder's sidebar, light "push" buttons with a fine edge and shadow, frosted top bar and sidebar, half-pixel
  separators and smaller corners than iOS. Dark mode follows macOS's dark greys. LEFT stays blue and RIGHT orange.
  Palette: `web/lite/tokens.css`, section 6.

## v2.4.0 — 2 Dec 2026

### Changed
- **The Ubuntu theme is removed.** In its place, **Theme A — iOS** (the default): Apple's iOS colours (blue for the
  main actions, iOS green, red and orange), frosted see-through surfaces over a soft pastel background (no plain
  white), rounder cards and buttons, tinted soft buttons, and true black in dark mode. On this laptop the font is
  Inter (Apple's SF font exists only on Apple devices). LEFT stays blue and RIGHT orange.
- **The Theme menu now says A, B and C:** **A** iOS, **B** Aurora (the colour lights of v2.2), **C** Classic (the original
  look). Hovering over the menu shows which is which. A browser that had chosen Ubuntu now shows A.
  iOS palette: `web/lite/tokens.css`, section 5.

## v2.3.0 — 1 Dec 2026

### Added
- **Ubuntu theme** (the default now): Ubuntu 24.04's own look (Yaru): warm greys instead of white, Ubuntu orange
  for the main buttons, the active step, the speed slider and the version label, aubergine beside it, GNOME's blue,
  green and red, flatter surfaces, and the Ubuntu Sans font the laptop already has. Light and dark both follow it.
  LEFT stays blue and RIGHT orange, as before.
- **Theme menu** in the top bar, beside the light / dark switch: **Ubuntu**, **Aurora** (v2.2's colours) or
  **Classic** (the designer's original look). Remembered in this browser. Ubuntu palette: `web/lite/tokens.css`,
  section 5.

## v2.2.0 — 1 Dec 2026

### Changed
- **Light theme "Aurora"**: no white background any more. Four soft colour lights (blue top-left, teal top-right,
  violet bottom-left, peach bottom-right) over a blue-grey base, with frosted, see-through cards, sidebar and top bar,
  so the colours show through. Dialogs (Robot & mode, Data Management, the Trajectory Viewer) stay solid so their text
  reads clearly. The dark theme gets the same four lights, dimmer. All colours: `web/lite/tokens.css`, section 4.

## v2.1.0 — 1 Dec 2026

### Changed
- **Trajectory Viewer** opens full screen; file names, folders and pole/hand lines wrap instead of being cut off, and
  the file list is wider.
- **Theme colours**: the light theme has no pure white any more (soft slate surfaces); the dark theme is a deep
  blue-slate instead of near-black.
- **Smaller 3D views** where they only confirm (Real Test's run, Drag & Teach's uploaded file, Save & Review, S1's
  merge review, Prepare's transitions, Advanced's simulation). Each still has its corner button for 90 % of the screen.
  Tune, S2 and the Trajectory Viewer keep their large views.
- **Activity Logs** open on today's events (00:00–23:59). Last 24 Hours or a From date still shows earlier ones.

### Fixed
- **Connect all needed two presses.** The panel redrew itself every second while the connection was opening, so
  the first press seemed to do nothing. Now both arms connect at the same time, the buttons show "Connecting…"
  until both answer, and a press is never lost to a redraw.

### Added
- **Data Management → Graphical Program**: two new columns, **Pole (mm)** and **Hand (6 channels)**: the pole and hand
  each program runs with, as a run from its slot stages them (Lite's record of sending it, its file found by name,
  or the project's entry). "—" when Lite does not know them. Sortable by pole. LEFT and RIGHT as before.
- **Wrist camera status** under the RIGHT arm in Robot & mode and on the Connection page (as the top bar's CAM light).
- **Arm power ON / OFF** per arm in Robot & mode, as the teach pendant's power button (RealMan `rm_set_arm_power`,
  read back with `rm_get_arm_power_state`). Always asks first; refused while the arm teaches, is in Arm Drag Mode
  or runs anything. Only the arm's joints: the controller stays on and connected, and the brakes hold the arm.
  RealMan's API has no call to shut the controller itself down: that stays on the pendant / the power switch.

## v2.0.0 — 1 Dec 2026 ("ASL NG")

The version shows in the top bar beside **ASL**, in the window title, and in the Terminal when Lite starts
(`UI version: 2.0.0`). It comes from `src/alix_studio_lite/__init__.py` (`__version__`): change it there for the
next release.

### New look
- A new-generation theme for light and dark: deeper surfaces, a frosted top bar with an accent line, gradient
  primary buttons, softer cards, clearer focus rings, an accent bar on the active journey step, thin scrollbars.
- Layout and sizes are unchanged (only the look). Files: `web/lite/theme.css` (styles), `web/lite/tokens.css`
  section 4 (all colours), `web/lite/ng.js` (loads it).
- **Double-click the version chip** to switch between the new look and the classic look (remembered in the browser).

### Added
- **STAND-IN · NO ROBOT** red chip in the top bar whenever Lite runs without the real arms, so "no data from the
  arms" is obvious at a glance.
- **`tools/run_robot.sh`**: starts Lite connected to the real arms (same as `tools/run_lite.sh --robot realman`).
  Run it with `bash tools/run_robot.sh`; any `run_lite.sh` option can follow (for example `--link 0.0.0.0:8780`).
- **Live telemetry** in Advanced Robot Controls → TELEMETRY (it showed template text): per arm, connection,
  E-stop, run mode, pole, reading age, each joint's angle / temperature / current / voltage, the six hand
  channels, the controller's voltage and current, and the arm's error codes. It uses the status the top bar
  already reads, so it asks nothing more of the controllers.

### Removed from the operator's view
- **Home** page (the journey starts at 01 Setup & Safety).
- **Guided tour** (the Restart Guided Tour button, the first-login tour and its note on the log-in screen).
- **01 Setup & Safety → Visual reference** pictures (decorative). The checks now use the full width.
- **Advanced Robot Controls** parts that were never connected: the arm's own DRAG TEACH tab (use 02 Region
  Teaching → Drag & Teach), the runner / SDK paths with Validate Paths, Multi Upload, Multi Run, Load Sequence and
  Run Both .TXT.
- **Legacy Lite** is no longer announced at start-up. Its files (`src/alix_studio_lite/web_legacy/`) are still on
  disk; delete them only together with the tests that use them (for example `tests/test_ui_theme.py`).

The designer's page (`web/index.html`) is unchanged: these parts are hidden by `theme.css` (`html.ng-trim`), so
the existing checks in `tests/test_lite_ui.py` still hold.

### Next (planned)
1. Tune + Simulation on the Trajectory Processor v4.1 rules (5 ms, 1000 units/°, 150 °/s warning, multi-file;
   time may grow up to about +10 % but never shrink; scaling from each file's joint motion).
2. Program-slot series (61 / 71 / 81) and short file names; a controller slot map per arm.
3. Series generator (for example the 81 series at 80 %) with LEFT / RIGHT timing kept matched.
4. N100 IMU vibration tab: record during a run, plot against the timeline, scale only the shaking part.
5. Log housekeeping: clean up old days, stop saving the raw depth `.npy` files.
