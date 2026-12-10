"""Make an Optimization run folder from the lab's 10 Dec 13:32:56 S2 recording (Program 21 on both arms, the IMU
beside them), so the Optimization page can be checked on real data without the robot.

    python3 docs/optimize/checks/2026-12-10_plot_redraw/make_lab_run.py <logs folder of a scratch Lite>

It writes <logs>/2026-12-10/optimize/133256/: each arm's feed (the S2 run's two parts joined, one clock), the IMU
capture, RIGHT's Program 21 file (LEFT's is not in the repo) and meta.json as an Optimization run writes it.
Start the scratch Lite with --logs pointing at the same folder (and --projects at a copy), never at Resources.
"""
import json
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
LOGS = REPO / "Resources" / "Logs"
FEED = LOGS / "2026-12-10" / "canfd"
PARTS = ("20261210_133256_{}_s2_01_PART_1.frames.jsonl", "20261210_133306_{}_s2_02_PART_2.frames.jsonl")
IMU = LOGS / "2026-12-10" / "imu" / "133256_s2_both"
RIGHT_FILE = LOGS / "2026-12-09" / "program_offset" / "191916_21_R_P1_pl200_cp_imu_v1.1" / "21_R_P1_pl200_cp_imu_v1.1.txt"


def main(logs: Path) -> None:
    run = logs / "2026-12-10" / "optimize" / "133256"
    (run / "imu").mkdir(parents=True, exist_ok=True)
    for side in ("LEFT", "RIGHT"):
        with open(run / f"{side}.frames.jsonl", "w", encoding="utf-8") as out:
            for part in PARTS:
                out.write((FEED / part.format(side)).read_text(encoding="utf-8"))
    shutil.copytree(IMU, run / "imu" / IMU.name, dirs_exist_ok=True)
    shutil.copy(RIGHT_FILE, run / f"RIGHT_{RIGHT_FILE.name}")
    hand = [1000, 1000, 1000, 1000, 0, 1000]
    meta = {"id": "2026-12-10_133256", "state": "done", "mode": "real", "started_local": "2026-12-10 13:32:56",
            "imu": f"imu/{IMU.name}", "imu_note": None,
            "sides": {"left": {"program_id": 21, "program_name": "21_L_P1_pl50_cp_imu_v1p1.txt", "file": None,
                               "stage": {"pole_mm": 50.0, "hand": hand}, "state": "done", "error": None},
                      "right": {"program_id": 21, "program_name": "21_R_P1_pl200_cp_imu_v1p1.txt",
                                "file": f"RIGHT_{RIGHT_FILE.name}", "stage": {"pole_mm": 200.0, "hand": hand},
                                "state": "done", "error": None}}}
    (run / "meta.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
    print(f"run folder: {run}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(Path(sys.argv[1]).resolve())
