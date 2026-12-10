#!/usr/bin/env python3
"""Move a recorded Program for the UGV's offset and look at the result: a test tool before the GUI and the backend
(the user, 25 Nov 2026). The work is alix_studio_lite.motion.program_offset; this is its command line and its page.

    .venv/bin/python tools/program_offset.py --ui                     # the page: http://127.0.0.1:8790/, opened in Chrome
                                                                      # (--no-browser: only the address is printed)
    .venv/bin/python tools/program_offset.py Resources/Programs/offset_tests/OFF_5P_TES.txt --side right --pole 150 \\
        --x -20 --y 20 --yaw 0                                        # the same from the command line

The offset is the UGV's, in base_link: --x mm forward (back is negative), --y mm left (right is negative), --yaw deg
counter-clockwise seen from above. It is where the UGV stands now against where it stood when the Program was recorded;
the commode stays, so the hand path moves the other way.

Each run is kept in Resources/Logs/<day>/program_offset/<HHMMSS>_<name>/: the input, the moved file
(<name>_x<..>_y<..>_yaw<..>.txt, the same format), and report.json. Moving a Program sends nothing to a robot.

Measure where the UGV stopped, with the sticks (the lab's UGV Turn Calculator of 29 Nov, moved into the page on the
user's word: "the ugv turn calculator should be part of the offset program"): a stick at the centre of each side of the
UGV case marks the floor at the target; the measured moves of two or more sticks give the turn and the centre's move
(least squares, each stick's leftover as the check), and "Use these" puts them into "Where did the UGV stop?". The other
way, the panel lists where each stick lands for the offset entered. All in the page; nothing is sent.

Upload and Run (the user, 26 Nov 2026: "just show the upload and run button on this same screen, no need Lite login,
this is for testing only"): the page's buttons run the control program's own upload-and-run tool,
vendor/control_app/rm_upload.py, on the moved file, straight to the arm's controller (no ALIX Studio Lite):

- Upload: the file to a program slot, then the slot's stored size read back (VERIFIED);
- Run: the controller moves the arm to the program's first point at the move-to-start speed, then plays the program
  at its own timing; the arm's error codes are watched; the global speed is put back to 50 % at the end;
- STOP: Ctrl+C to the running tool, which slow-stops the arm (rm_set_arm_slow_stop). The red E-stop is the real stop.

Before every run (9 Dec 2026) the hand and the pole go to where the program starts, with tools/stage_hand_pole.py
(ALIX's own Pole and HandModbus, as Lite moves them): the pole the file was moved for (step 1's for a slot's run),
the hand one of three poses (Cleaning pose, Grip, All open). Upload + Run: upload, hand and pole, run; each step
only when the one before it ended well. Nothing stops another program (Lite, the pendant) from driving the same
controller at the same time: close those first.
Every upload and run is kept beside the moved file in its folder: robot_<HHMMSS>_<upload|run>.log.
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from alix_studio_lite.motion import program_offset as po  # noqa: E402

PAGE = Path(__file__).resolve().parent / "program_offset_ui.html"
PORT = 8790
LITE_PORTS = (8765, 8766)
MAX_BYTES = 30 * 1024 * 1024
RM_UPLOAD = ROOT / "vendor" / "control_app" / "rm_upload.py"
RM_SDK = ROOT / "vendor" / "alix" / "external" / "butterfli-realman-alix" / "Python"
ARM_IPS = {"left": "192.168.1.10", "right": "192.168.1.103"}      # rm_upload's and Lite's connection defaults
RESTORE_PCT = 50                                                  # the global speed put back after a run (rm_upload's)
STAGE = Path(__file__).resolve().parent / "stage_hand_pole.py"   # the hand and the pole before a run (9 Dec 2026)
HAND_POSES = {"CLEANING": "Cleaning pose", "GRIP": "Grip", "OPEN": "All open"}   # stage_hand_pole.py's three poses
POLE_MAX_MM = 315.0


def _safe(name: str) -> str:
    stem = Path(name or "program.txt").stem
    return re.sub(r"[^A-Za-z0-9._-]+", "_", stem).strip("._") or "program"


#: the moved files this server wrote, by name: the page names one to send, never a path
MOVED: dict[str, dict] = {}


def run(text: str, name: str, side: str, pole_mm: float, x_mm: float, y_mm: float, yaw_deg: float,
        out_root: str | None = None) -> dict:
    """Move the Program in ``text`` and keep everything. Returns the report, the picture, the moved file's name and text."""
    md, rows = po.read_program(text)
    r = po.shift_program(md, side, float(pole_mm) / 1000.0, po.UgvOffset(float(x_mm), float(y_mm), float(yaw_deg)))
    stem = _safe(name)
    out_name = f"{stem}_x{float(x_mm):+g}_y{float(y_mm):+g}_yaw{float(yaw_deg):+g}.txt"
    out_text = po.write_program(rows, r["md"])
    root = Path(out_root) if out_root else ROOT / "Resources" / "Logs"
    folder = root / time.strftime("%Y-%m-%d") / "program_offset" / f"{time.strftime('%H%M%S')}_{stem}"
    k = 2
    while folder.exists():
        folder = folder.with_name(f"{folder.name.split('~')[0]}~{k}")
        k += 1
    folder.mkdir(parents=True)
    (folder / f"{stem}.txt").write_text(text)
    (folder / out_name).write_text(out_text)
    report = dict(r["report"])
    picture = report.pop("picture")
    report.update(input=f"{stem}.txt", output=out_name, folder=str(folder), made=time.strftime("%Y-%m-%d %H:%M:%S"))
    (folder / "report.json").write_text(json.dumps(report, indent=1))
    MOVED[out_name] = dict(path=folder / out_name, folder=folder, verdict=report["verdict"], side=side,
                           lines=int(report["lines"]), pole_mm=float(pole_mm))
    return dict(report=report, picture=picture, output_name=out_name, output_text=out_text)


def summary(rep: dict) -> str:
    t, m = rep["taught"], rep["moved"]
    out = [f"{rep['verdict']}: {rep['words']}"]
    out += [f"  - {r}" for r in rep["reasons"]]
    out.append(f"  IK frame: {rep['ik_frame']}")
    out.append(f"  Arm_Tip from the moved path: {rep['hand_error_mm']} mm, {rep['hand_error_deg']} deg; lines unsolved: "
               f"{rep['lines_unsolved']} of {rep['lines']}")
    for k, label in (("speed", "speed share"), ("acceleration", "acceleration share"), ("jerk", "jerk share")):
        out.append(f"  {label}: {t[k]['share']} (J{t[k]['joint']}) -> {m[k]['share']} (J{m[k]['joint']})")
    out.append(f"  nearest joint limit: {t['joint_margin_deg']['min']} deg (J{t['joint_margin_deg']['joint']}) -> "
               f"{m['joint_margin_deg']['min']} deg (J{m['joint_margin_deg']['joint']})")
    out.append(f"  nearest singularity: {t['singular_margin_deg']['min']} -> {m['singular_margin_deg']['min']} deg "
               f"({m['singular_margin_deg']['type']})")
    out.append(f"  largest step between lines: {t['step_deg']} -> {m['step_deg']} deg; joints change up to "
               f"{max(rep['joint_change_deg'])} deg; the elbow moves up to {rep['elbow_move_mm']} mm")
    for i, tp in enumerate(rep["touches"], 1):
        out.append(f"  touch {i} ({tp['from_s']}-{tp['to_s']} s): {tp['taught_mm']} -> {tp['moved_mm']} mm, change "
                   f"{tp['change_mm']}")
    if "folder" in rep:
        out.append(f"  kept: {rep['folder']}")
    return "\n".join(out)


# ─────────────────────────────────────────────────────────────── the robot: rm_upload.py, one job at a time

class RobotJob:
    """One robot job: its steps (rm_upload.py for an upload or a run, stage_hand_pole.py for the hand and the pole)
    one after another, each to its end; the first that fails, or STOP, ends the job. Every printed line is kept for
    the page and in a log file."""
    _lock = threading.Lock()
    current: "RobotJob | None" = None
    _ids = 0

    def __init__(self, title: str, steps: list[tuple[str, list[str]]], log_path: Path | None):
        RobotJob._ids += 1
        self.id, self.title, self.steps, self.log_path = RobotJob._ids, title, steps, log_path
        self.lines: list[str] = []
        self.rc: int | None = None
        self.stopped = False
        self.started = time.time()
        self.proc: subprocess.Popen | None = None
        self.step = ""

    @classmethod
    def start(cls, title: str, steps: list[tuple[str, list[str]]], log_path: Path | None) -> "RobotJob":
        with cls._lock:
            if cls.current is not None and cls.current.rc is None:
                raise ValueError(f"{cls.current.title} is still going: wait for it, or press STOP.")
            job = cls(title, steps, log_path)
            cls.current = job
        threading.Thread(target=job._run, daemon=True).start()
        return job

    def say(self, line: str) -> None:
        line = line.rstrip()
        self.lines.append(line)
        print(f"{time.strftime('%H:%M:%S')}  robot  {line}", flush=True)
        if self.log_path is not None:
            try:
                with open(self.log_path, "a", encoding="utf-8") as f:
                    f.write(f"{time.strftime('%H:%M:%S')}  {line}\n")
            except OSError:
                pass

    def _run(self) -> None:
        rc = 0
        for i, (label, cmd) in enumerate(self.steps, 1):
            if self.stopped:
                break
            self.step = label
            self.say(f"── step {i} of {len(self.steps)}: {label}")
            shown = [a for a in cmd[3:] if a not in ("--sdk", str(RM_SDK))]
            self.say(f"$ {Path(cmd[2]).name} {' '.join(shown)}")
            try:
                # its own session: the terminal's Ctrl+C on this server is not sent to it (this server stops it on
                # the way out instead); Ctrl+C made the default again in it, so STOP's SIGINT always reaches its
                # handler even when this server was started where Ctrl+C is ignored (in the background, a launcher)
                self.proc = subprocess.Popen(cmd, cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, text=True, bufsize=1, start_new_session=True,
                                             preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
            except OSError as e:
                self.say(f"** {label} could not be started: {e}")
                rc = 1
                break
            for line in self.proc.stdout:
                self.say(line)
            rc = self.proc.wait()
            if rc != 0:
                self.say(f"** {label}: ended with exit code {rc}" + (" (STOP)" if self.stopped else "")
                         + (": the steps after it were not done" if i < len(self.steps) else ""))
                break
        self.rc = rc if not (self.stopped and rc == 0) else 130
        self.say("DONE" if self.rc == 0 else "** the job did not finish")

    def stop(self) -> bool:
        """Ctrl+C to the step running: a run slow-stops the arm; the hand and pole step stops the pole and freezes
        the hand. The steps after it are not started."""
        if self.rc is not None:
            return False
        self.stopped = True
        self.say("** STOP pressed: Ctrl+C sent (the arm slow-stops, the pole stops, the hand freezes)")
        try:
            if self.proc is not None and self.proc.poll() is None:
                self.proc.send_signal(signal.SIGINT)
        except OSError:
            return False
        return True

    def view(self, since: int = 0) -> dict:
        return dict(id=self.id, title=self.title, running=self.rc is None, rc=self.rc, stopped=self.stopped,
                    step=self.step, lines=self.lines[since:], next=len(self.lines),
                    elapsed_s=round(time.time() - self.started, 1))


def _upload_cmd(*args: str) -> list[str]:
    return [sys.executable, "-u", str(RM_UPLOAD), *args, "--yes"] + (["--sdk", str(RM_SDK)] if RM_SDK.is_dir() else [])


def _stage_cmd(side: str, ip: str, pole_mm: float, hand: str) -> list[str]:
    return [sys.executable, "-u", str(STAGE), "--side", side, "--ip", ip, "--pole", f"{pole_mm:g}", "--hand", hand]


def _robot_args(b: dict, need_slot: bool = True) -> tuple[str, str, int, int]:
    """The side, the controller's address, the slot and the move-to-start speed, checked."""
    side = b.get("side")
    if side not in ("left", "right"):
        raise ValueError("Say which arm: left or right.")
    ip = str(b.get("ip") or ARM_IPS[side]).strip()
    try:
        ipaddress.IPv4Address(ip)
    except ValueError:
        raise ValueError(f"{ip!r} is not an IPv4 address.") from None
    if not need_slot:
        return side, ip, 0, 0
    try:
        slot, speed = int(b.get("slot")), int(b.get("run_speed", 20))
    except (TypeError, ValueError):
        raise ValueError("The Program ID and the speed are whole numbers.") from None
    if not 1 <= slot <= 100:
        raise ValueError("The Program ID is 1 to 100.")
    if not 1 <= speed <= 100:
        raise ValueError("The move-to-start speed is 1 to 100 %.")
    return side, ip, slot, speed


def _stage_args(b: dict, pole_mm=None) -> tuple[float, str]:
    """The pole height and the hand pose a run starts with, checked."""
    hand = str(b.get("hand") or "").upper()
    if hand not in HAND_POSES:
        raise ValueError("Choose the hand pose the program starts with: Cleaning pose, Grip or All open.")
    try:
        pole = float(b.get("pole_mm") if pole_mm is None else pole_mm)
    except (TypeError, ValueError):
        raise ValueError("The pole height is a number of mm.") from None
    if not 0.0 <= pole <= POLE_MAX_MM:
        raise ValueError(f"The pole height is 0 to {POLE_MAX_MM:.0f} mm.")
    return pole, hand


def _run_args(side: str, ip: str, slot: int, speed: int, timeout_s: float) -> list[str]:
    return ["--run", str(slot), "--side", side, "--ip", ip, "--run-speed", str(speed),
            "--restore-speed", str(RESTORE_PCT), "--timeout", f"{timeout_s:.0f}"]


def _stage_label(side: str, pole: float, hand: str) -> str:
    return f"{side.upper()} hand to {HAND_POSES[hand]}, pole to {pole:g} mm"


def robot_send(b: dict) -> RobotJob:
    """Upload a moved file this server wrote, named by ``name``; with ``run``: then the hand and the pole to where it
    starts (the pole it was moved for, the hand asked), then run it."""
    side, ip, slot, speed = _robot_args(b)
    m = MOVED.get(str(b.get("name") or ""))
    if m is None:
        raise ValueError("Move the Program again: this page's server does not have that moved file.")
    if m["verdict"] == "CANNOT":
        raise ValueError("This moved file cannot be sent: the arm cannot follow it (CANNOT).")
    if m["side"] != side:
        raise ValueError(f"This file was moved for the {m['side'].upper()} arm.")
    go = bool(b.get("run"))
    steps = [(f"upload {m['path'].name} to {side.upper()} program {slot}",
              _upload_cmd(str(m["path"]), str(slot), "--side", side, "--ip", ip))]
    if go:
        pole, hand = _stage_args(b, m["pole_mm"])
        timeout = max(60.0, (m["lines"] - 1) * 0.005 * 1.5 + 60.0)
        steps += [(_stage_label(side, pole, hand), _stage_cmd(side, ip, pole, hand)),
                  (f"run {side.upper()} program {slot}", _upload_cmd(*_run_args(side, ip, slot, speed, timeout)))]
    what = "upload_run" if go else "upload"
    return RobotJob.start(f"{'Upload + run' if go else 'Upload'} of {m['path'].name} to {side.upper()} program {slot}",
                          steps, m["folder"] / f"robot_{time.strftime('%H%M%S')}_{what}.log")


def _log_folder(out_root: str | None) -> Path:
    root = Path(out_root) if out_root else ROOT / "Resources" / "Logs"
    folder = root / time.strftime("%Y-%m-%d") / "program_offset"
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def robot_run(b: dict, out_root: str | None) -> RobotJob:
    """The hand and the pole to the heights asked, then run what a slot holds."""
    side, ip, slot, speed = _robot_args(b)
    pole, hand = _stage_args(b)
    steps = [(_stage_label(side, pole, hand), _stage_cmd(side, ip, pole, hand)),
             (f"run {side.upper()} program {slot}", _upload_cmd(*_run_args(side, ip, slot, speed, 900)))]
    return RobotJob.start(f"Run of {side.upper()} program {slot}", steps,
                          _log_folder(out_root) / f"robot_{time.strftime('%H%M%S')}_run_{side}_{slot}.log")


def robot_stage(b: dict, out_root: str | None) -> RobotJob:
    """The hand and the pole only (the page's Move hand & pole now)."""
    side, ip, _, _ = _robot_args(b, need_slot=False)
    pole, hand = _stage_args(b)
    return RobotJob.start(f"{side.upper()} hand and pole", [(_stage_label(side, pole, hand), _stage_cmd(side, ip, pole, hand))],
                          _log_folder(out_root) / f"robot_{time.strftime('%H%M%S')}_hand_pole_{side}.log")


class Handler(BaseHTTPRequestHandler):
    out_root: str | None = None

    def log_message(self, fmt, *args):                       # quiet: one line per run is printed instead
        pass

    def _send(self, code: int, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code: int, obj):
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _host_ok(self) -> bool:
        """This computer only, and a browser page only from this server itself: another program's page must not
        reach the robot (Lite's own rule, app.py _host_ok)."""
        host = (self.headers.get("Host") or "").split(":")[0]
        if host not in ("127.0.0.1", "localhost"):
            return False
        origin = self.headers.get("Origin")
        if origin is None:
            return True
        m = re.match(r"^http://(127\.0\.0\.1|localhost)(?::(\d+))?$", origin)
        return m is not None and int(m.group(2) or 80) == self.server.server_address[1]

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0 or n > MAX_BYTES:
            raise ValueError("The request is empty or larger than 30 MB.")
        b = json.loads(self.rfile.read(n))
        if not isinstance(b, dict):
            raise ValueError("The request must be a JSON object.")
        return b

    def do_GET(self):
        if not self._host_ok():
            return self._send(403, b"forbidden", "text/plain")
        if self.path in ("/", "/index.html"):
            return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        m = re.fullmatch(r"/api/robot/job(?:\?since=(\d+))?", self.path)
        if m:
            job = RobotJob.current
            return self._json(200, dict(job=job.view(int(m.group(1) or 0)) if job else None,
                                        ips=ARM_IPS, tool=RM_UPLOAD.is_file()))
        self._json(404, dict(error=f"No page {self.path}"))

    def do_POST(self):
        if not self._host_ok():
            return self._send(403, b"forbidden", "text/plain")
        if self.path == "/api/robot/stop":                   # no body needed
            job = RobotJob.current
            ok = job.stop() if job else False
            return self._json(200, dict(stopped=ok, message="STOP: Ctrl+C sent to the run; the arm slow-stops." if ok
                                        else "Nothing is running from this page. Use the red E-stop if the arm moves."))
        if self.path in ("/api/robot/send", "/api/robot/run", "/api/robot/stage"):
            try:
                b = self._body()
                job = (robot_send(b) if self.path == "/api/robot/send" else robot_run(b, self.out_root)
                       if self.path == "/api/robot/run" else robot_stage(b, self.out_root))
            except (ValueError, TypeError) as e:
                return self._json(400, dict(error=str(e)))
            return self._json(200, dict(job=job.view()))
        if self.path != "/api/move":
            return self._json(404, dict(error=f"No route {self.path}"))
        try:
            b = self._body()
            out = run(b.get("text") or "", b.get("name") or "program.txt", b.get("side") or "right",
                      float(b.get("pole_mm", 150)), float(b.get("x_mm", 0)), float(b.get("y_mm", 0)),
                      float(b.get("yaw_deg", 0)), self.out_root)
        except po.ProgramError as e:
            return self._json(400, dict(error=str(e)))
        except (ValueError, TypeError) as e:
            return self._json(400, dict(error=f"A setting could not be read: {e}"))
        rep = out["report"]
        print(f"{time.strftime('%H:%M:%S')}  {rep['input']}  {rep['verdict']}  {rep['words']}  -> {rep['output']}",
              flush=True)
        self._json(200, out)


def serve(port: int, out_root: str | None = None, host: str = "127.0.0.1") -> ThreadingHTTPServer:
    if port in LITE_PORTS:
        raise SystemExit(f"Port {port} is Lite's; choose another (the default is {PORT}).")
    Handler.out_root = out_root
    return ThreadingHTTPServer((host, port), Handler)


def open_page(url: str) -> None:
    """The page in Chrome (or Chromium) when it is installed, else the default browser; the server is already
    listening, so the page loads at once. A computer with no browser (a headless one) just keeps the printed address."""
    import webbrowser

    for name in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "chrome"):
        try:
            if webbrowser.get(name).open(url, new=2):
                return
        except webbrowser.Error:
            continue
    try:
        if webbrowser.open(url, new=2):
            return
    except webbrowser.Error:
        pass
    print("No browser could be opened: open the address above yourself.", flush=True)


def limits_text(name: str, lim: dict) -> str:
    """The limits as a short table (Markdown): the taught margins, then each direction's two boundaries and causes."""
    from alix_studio_lite.motion import offset_limits as ol

    J = [f"J{j}" for j in range(1, 8)]
    out = [f"# How far {name} can be moved ({lim['side']} arm, pole {lim['pole_mm']:g} mm, {lim['lines']:,} lines)", "",
           "Taught file, each joint's smallest margin to its limit (deg): " +
           ", ".join(f"{j} {m:g}" for j, m in zip(J, lim["taught_margins"])) + f"; reach margin {lim['taught_reach_mm']:g} mm.", "",
           "| UGV offset | path exists up to | runs at its own timing up to | what stops the path | smallest joint margin at the path limit | reach margin there |",
           "|---|---|---|---|---|---|"]
    for name_, d in lim["directions"].items():
        u = d["unit"]
        p, t = d["path"], d["as_timed"]
        at = next((c for c in reversed(d["curve"]) if c["at"] <= p["max"] and c["margins"]), None)
        jm = f"{min(at['margins']):g} deg ({J[int(min(range(7), key=lambda k: at['margins'][k]))]})" if at else "-"
        rm = f"{at['reach_mm']:g} mm" if at else "-"
        more = "+" if p["beyond_ladder"] else ""
        nd = 0 if u == "mm" else 1
        ff = t["first_fail"] or {}
        then = "" if t["beyond_ladder"] else (" (then the path stops)" if ff.get("verdict") == "CANNOT" else
                                              f" (then {(ff.get('reasons') or ['RETIME'])[0]})")
        out.append(f"| {name_} | {round(p['max'], nd):g}{more} {u} | {round(t['max'], nd):g}{'+' if t['beyond_ladder'] else ''} {u}"
                   f"{then} | {ol.cause(p['first_fail'])} | {jm} | {rm} |")
    return "\n".join(out)


def limits(path: Path, side: str, pole_mm: float, out_root: str | None, workers: int) -> int:
    """--limits: work the limits out, print them, keep them beside the tool's runs."""
    from alix_studio_lite.motion import offset_limits as ol

    try:
        md, _ = po.read_program(path.read_text())
    except po.ProgramError as e:
        print(f"Cannot use {path}: {e}")
        return 2
    t0 = time.time()
    print(f"Working out how far {path.name} can be moved ({len(md):,} lines, {workers} directions at once): minutes...",
          flush=True)
    lim = ol.offset_limits(md, side, pole_mm / 1000.0, workers=workers)
    lim.update(file=path.name, made=time.strftime("%Y-%m-%d %H:%M:%S"), seconds=round(time.time() - t0, 1))
    root = Path(out_root) if out_root else ROOT / "Resources" / "Logs"
    folder = root / time.strftime("%Y-%m-%d") / "program_offset" / f"limits_{time.strftime('%H%M%S')}_{_safe(path.name)}"
    folder.mkdir(parents=True, exist_ok=True)
    text = limits_text(path.name, lim)
    (folder / "limits.json").write_text(json.dumps(lim, indent=1))
    (folder / "limits.md").write_text(text + "\n")
    print(text)
    print(f"\nkept: {folder} ({lim['seconds']:.0f} s)")
    return 0


def program_set(folder: Path, default_pole_mm: float) -> list:
    """The Programs of a folder: [(name, side, pole m, md)], the side from left/ right/ or _L_ / _R_ in the name, the pole
    from "pole<mm>" in the name (it does not change an X, Y, Rz result: it only lifts the arm's base)."""
    out = []
    for f in sorted(folder.rglob("*.txt")):
        parts = {p.lower() for p in f.relative_to(folder).parts[:-1]}
        side = "left" if "left" in parts or "_L_" in f.name else "right" if "right" in parts or "_R_" in f.name else None
        if side is None:
            print(f"skipped {f.name}: neither left nor right (put it under left/ or right/)")
            continue
        m = re.search(r"pole(\d+)", f.name)
        try:
            md, _ = po.read_program(f.read_text())
        except po.ProgramError as e:
            print(f"skipped {f.name}: {e}")
            continue
        out.append((f.name, side, (float(m.group(1)) if m else default_pole_mm) / 1000.0, md))
    return out


def monte_carlo_text(set_name: str, mc: dict) -> str:
    lv = [f"\u00b1{r:g} mm, \u00b1{t:g} deg" for r, t in mc["levels"]]
    out = [f"# Monte Carlo: random UGV offsets on {set_name} ({mc['samples']} offsets a box, every Program at once)", "",
           "Executable: the moved Program follows (every line solved, joints over 0.5 deg inside their limits, no jump, speed,",
           "acceleration and jerk at most 10 % above the taught file). Comfortable: also joint margin at least 5 deg and reach",
           "margin at least 10 mm (or no worse than the taught file where it is already less). The SET passes a sample only",
           "when every Program does.", "",
           "| Box (X and Y, Rz) | set executable | set comfortable |", "|---|---|---|"]
    for s_ in mc["summary"]:
        out.append(f"| \u00b1{s_['level'][0]:g} mm, \u00b1{s_['level'][1]:g} deg | {s_['set_executable']:g} % | {s_['set_comfortable']:g} % |")
    out += ["", "Each Program, executable % in each box (comfortable %):", "",
            "| Program | " + " | ".join(lv) + " | why it fails in the smallest box it fails |", "|---|" + "---|" * (len(lv) + 1)]
    for f in mc["per_file"]:
        cells, why = [], ""
        for s_ in mc["summary"]:
            c = s_["files"][f["file"]]
            cells.append("-" if c.get("note") else f"{c['executable']:g} ({c['comfortable']:g})")
            if not why and not c.get("note") and c["executable"] < 100 and c.get("causes"):
                why = "; ".join(f"{k} x{v}" for k, v in c["causes"].items())
        out.append(f"| {f['side'][0].upper()} {f['file'][:30]} | " + " | ".join(cells) + f" | {why} |")
    out.append("")
    out.append("- : not tried, because the Program passed no offset in a smaller box.")
    return "\n".join(out)


def monte_carlo(folder: Path, default_pole_mm: float, out_root: str | None, workers: int, samples: int) -> int:
    from alix_studio_lite.motion import offset_limits as ol

    files = program_set(folder, default_pole_mm)
    if not files:
        print(f"No Program in {folder}.")
        return 2
    t0 = time.time()
    print(f"Monte Carlo on {len(files)} Programs of {folder}, {samples} offsets a box, {workers} at once: minutes...", flush=True)
    mc = ol.monte_carlo(files, samples=samples, workers=workers)
    mc.update(folder=str(folder), made=time.strftime("%Y-%m-%d %H:%M:%S"), seconds=round(time.time() - t0, 1))
    root = Path(out_root) if out_root else ROOT / "Resources" / "Logs"
    run_dir = root / time.strftime("%Y-%m-%d") / "program_offset" / f"montecarlo_{time.strftime('%H%M%S')}_{_safe(folder.name)}"
    run_dir.mkdir(parents=True, exist_ok=True)
    text = monte_carlo_text(folder.name, mc)
    (run_dir / "montecarlo.json").write_text(json.dumps(mc, indent=1))
    (run_dir / "montecarlo.md").write_text(text + "\n")
    print(text)
    print(f"\nkept: {run_dir} ({mc['seconds']:.0f} s)")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?", help="the Program file (.txt, one {\"point\": [...]} a line)")
    ap.add_argument("--ui", action="store_true", help="open the page instead")
    ap.add_argument("--no-browser", action="store_true", help="with --ui: do not open the page in a browser")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--side", choices=["right", "left"], default="right")
    ap.add_argument("--pole", type=float, default=150.0, help="the pole height the Program runs at, mm")
    ap.add_argument("--x", type=float, default=0.0, help="UGV offset, mm forward (back: negative)")
    ap.add_argument("--y", type=float, default=0.0, help="UGV offset, mm left (right: negative)")
    ap.add_argument("--yaw", type=float, default=0.0, help="UGV offset, deg counter-clockwise seen from above")
    ap.add_argument("--out", default=None, help="the Logs folder (default: Lite's Resources/Logs)")
    ap.add_argument("--limits", action="store_true", help="how far this Program can be moved: the joints' margins and the "
                    "largest X, Y and yaw offsets (motion/offset_limits.py); --x/--y/--yaw are not used")
    ap.add_argument("--workers", type=int, default=6, help="with --limits / --monte-carlo: worked at once (at most 12)")
    ap.add_argument("--monte-carlo", action="store_true", help="FILE is a folder of Programs (left/ and right/, or files with "
                    "_L_ / _R_ in the name): random UGV offsets applied to every Program at once (motion/offset_limits.py)")
    ap.add_argument("--samples", type=int, default=30, help="with --monte-carlo: random offsets a box size")
    a = ap.parse_args(argv)
    if a.ui:
        srv = serve(a.port, a.out)
        print(f"Program offset page: http://127.0.0.1:{a.port}/  (Ctrl-C stops it)", flush=True)
        if not RM_UPLOAD.is_file():
            print(f"Upload and Run are off: {RM_UPLOAD} is missing.", flush=True)
        if not a.no_browser:
            open_page(f"http://127.0.0.1:{a.port}/")
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            job = RobotJob.current
            if job is not None and job.stop():                # a run never outlives its page's server unstopped
                job.proc.wait(timeout=10)
        finally:
            srv.server_close()
        return 0
    if not a.file:
        ap.error("give a Program file, or --ui for the page")
    path = Path(a.file)
    if a.monte_carlo:
        return monte_carlo(path, a.pole, a.out, max(1, min(12, a.workers)), a.samples)
    if a.limits:
        return limits(path, a.side, a.pole, a.out, max(1, min(12, a.workers)))
    try:
        out = run(path.read_text(), path.name, a.side, a.pole, a.x, a.y, a.yaw, a.out)
    except po.ProgramError as e:
        print(f"Cannot use {path}: {e}")
        return 2
    print(summary(out["report"]))
    return 0 if out["report"]["verdict"] != "CANNOT" else 1


if __name__ == "__main__":
    sys.exit(main())
