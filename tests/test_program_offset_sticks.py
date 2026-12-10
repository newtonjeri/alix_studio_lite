"""The sticks panel of the Program Offset page (tools/program_offset_ui.html): where the UGV stopped, from the sticks at
the centre of each side of its case. It was the lab's UGV Turn Calculator (29 Nov), moved into the page on the user's
word ("the ugv turn calculator should be part of the offset program"), with its planning half (the user: "either the
angle and it gives him the displacement, or he can supply the displacements and it will give him the angles").
The page's own script is run in headless Chrome and checked against rigid turns and moves worked out here with numpy,
and against the offset tool's convention (motion/program_offset.UgvOffset)."""
import html
import json
import math
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from alix_studio_lite import vendor_paths
from alix_studio_lite.motion import program_offset as po

PAGE = vendor_paths.LITE_ROOT / "tools" / "program_offset_ui.html"
CHROME = shutil.which("google-chrome") or ("/usr/bin/google-chrome" if Path("/usr/bin/google-chrome").exists() else None)
pytestmark = pytest.mark.skipif(not CHROME, reason="needs Google Chrome to run the page's own script")

HARNESS = r"""
<script>
function setv(id, v) { document.getElementById(id).value = v; }
function measure(c) {
  for (const k of ["front", "left", "right", "back"]) {
    const m = c.moves[k];
    document.getElementById("st_on_" + k).checked = !!m;
    if (m) { setv("st_fx_" + k, m[0] >= 0 ? "1" : "-1"); setv("st_mx_" + k, Math.abs(m[0]));
             setv("st_fy_" + k, m[1] >= 0 ? "1" : "-1"); setv("st_my_" + k, Math.abs(m[1])); }
  }
  const r = sticksSolve();
  if (r.error) return { error: r.error };
  const out = { deg: r.deg, move: r.move, worst: r.worst, off: Object.fromEntries(r.used.map(u => [u.st.key, u.off])) };
  if (c.use) {                                  // press "Use these" and read what the offset fields now say
    renderSticks(); document.getElementById("stUse").click();
    out.fields = { x: +document.getElementById("x").value, y: +document.getElementById("y").value,
                   yaw: +document.getElementById("yaw").value };
  }
  return out;
}
const out = (__CASES__).map(c => { setv("stLen", c.L); setv("stWid", c.W); setv("stCx", c.cx); setv("stCy", c.cy);
  return c.kind === "plan" ? sticksPlan(c.dx, c.dy, c.deg).map(r => ({ key: r.key, d: r.d })) : measure(c); });
document.body.insertAdjacentHTML("beforeend", `<pre id="harness-out">${JSON.stringify(out)}</pre>`);
</script>
"""


def run_page(cases: list, tmp_path: Path) -> list:
    page = PAGE.read_text().replace("</body>", HARNESS.replace("__CASES__", json.dumps(cases)) + "</body>")
    f = tmp_path / "harness.html"
    f.write_text(page)
    p = subprocess.run([CHROME, "--headless=new", "--disable-gpu", "--no-sandbox", f"--user-data-dir={tmp_path / 'chrome'}",
                        "--dump-dom", f.as_uri()], capture_output=True, text=True, timeout=90)
    found = re.findall(r'<pre id="harness-out">(.*?)</pre>', p.stdout, re.S)     # the last: the script's own text has one
    assert found and found[-1].startswith("["), f"the page's script gave no result: {p.stderr[-400:]}"
    return json.loads(html.unescape(found[-1]))


def homes(L, W):
    return {"front": np.array([L / 2, 0.0]), "back": np.array([-L / 2, 0.0]), "left": np.array([0.0, W / 2]),
            "right": np.array([0.0, -W / 2])}


def rigid_moves(L, W, deg, move, centre):
    """Each stick's move from its mark when the box turns ``deg`` (anticlockwise +) about ``centre`` and ``centre``
    moves by ``move`` (mm, x forward, y left)."""
    t = math.radians(deg)
    R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    c, m = np.asarray(centre, float), np.asarray(move, float)
    return {k: c + m + R @ (p - c) - p for k, p in homes(L, W).items()}


PLANS = [  # L, W, turn deg, centre move (fwd, left) mm, robot centre (fwd, left) of the box centre mm
    (450, 450, 3.0, (0.0, 0.0), (0.0, 0.0)),
    (450, 450, -5.0, (-20.0, -15.0), (-6.0, 2.0)),
    (483, 455, 10.0, (30.0, 25.0), (0.0, 0.0)),
    (450, 450, 0.0, (12.0, -8.0), (0.0, 0.0)),
]


@pytest.fixture(scope="module")
def planned(tmp_path_factory):
    cases = [dict(kind="plan", L=L, W=W, deg=d, dx=m[0], dy=m[1], cx=c[0], cy=c[1]) for L, W, d, m, c in PLANS]
    return run_page(cases, tmp_path_factory.mktemp("plan"))


def test_planning_gives_each_stick_the_move_of_one_rigid_turn_and_move(planned):
    for (L, W, deg, move, centre), rows in zip(PLANS, planned):
        want = rigid_moves(L, W, deg, move, centre)
        for r in rows:
            assert r["d"] == pytest.approx(want[r["key"]].tolist(), abs=1e-6)


def test_a_pure_turn_moves_every_stick_along_its_circle_about_the_centre(planned):
    rows = {r["key"]: np.array(r["d"]) for r in planned[0]}                    # 3 deg anticlockwise, no move, 450 box
    for k, p in homes(450, 450).items():
        assert np.linalg.norm(p + rows[k]) == pytest.approx(225.0, abs=1e-9)    # the same radius after the turn
    assert rows["front"][1] == pytest.approx(11.78, abs=0.01)                  # mostly sideways: 11.8 mm left
    assert rows["left"][0] == pytest.approx(-11.78, abs=0.01)                  # the left stick goes back


@pytest.mark.parametrize("which", [("front", "left", "right", "back"), ("left", "right"), ("front", "back"),
                                   ("front", "left")])
def test_the_measured_moves_give_back_the_turn_and_the_centre_move(planned, tmp_path, which):
    cases = []
    for (L, W, deg, move, centre), rows in zip(PLANS, planned):
        moves = {r["key"]: r["d"] for r in rows if r["key"] in which}
        cases.append(dict(kind="measure", L=L, W=W, cx=centre[0], cy=centre[1], moves=moves))
    for (L, W, deg, move, centre), got in zip(PLANS, run_page(cases, tmp_path)):
        assert got["deg"] == pytest.approx(deg, abs=0.01)
        assert got["move"] == pytest.approx(list(move), abs=0.05)
        assert got["worst"] < 0.01


def test_a_misread_stick_stands_out_and_one_stick_is_not_enough(tmp_path):
    good = rigid_moves(450, 450, -5.0, (-20.0, -15.0), (0.0, 0.0))
    bad = {k: v.tolist() for k, v in good.items()}
    bad["front"][1] += 10.0                                                    # the front stick read 10 mm too far left
    got = run_page([dict(kind="measure", L=450, W=450, cx=0, cy=0, moves=bad),
                    dict(kind="measure", L=450, W=450, cx=0, cy=0, moves={"left": good["left"].tolist()})], tmp_path)
    off = got[0]["off"]
    assert max(off, key=off.get) == "front" and off["front"] > 5.0
    assert "at least two sticks" in got[1]["error"]


def test_the_sticks_and_the_offset_tool_share_one_convention(tmp_path):
    """With the robot centre on base_link, the sticks' turn and move are the offset tool's yaw, X and Y: the UGV's body
    points move by Trans(x, y) Rz(yaw), the inverse of UgvOffset.path_move()."""
    off = po.UgvOffset(-20.0, 15.0, -4.0)
    T = np.linalg.inv(off.path_move())                                         # the UGV's own move, base_link
    got = run_page([dict(kind="plan", L=450, W=450, deg=off.yaw_deg, dx=off.dx_mm, dy=off.dy_mm, cx=0, cy=0)], tmp_path)[0]
    for r in got:
        p = homes(450, 450)[r["key"]] / 1000.0
        want = (T @ np.array([p[0], p[1], 0.0, 1.0]))[:2] - p
        assert r["d"] == pytest.approx((want * 1000.0).tolist(), abs=1e-6)


def test_use_these_puts_the_measured_stop_into_the_offset_fields(tmp_path):
    """The point of the move into the page: the measured turn and move go straight into "Where did the UGV stop?",
    the X, Y and yaw the page sends to the tool."""
    moves = {k: v.tolist() for k, v in rigid_moves(450, 450, -3.0, (-10.0, 5.0), (0.0, 0.0)).items()}
    got = run_page([dict(kind="measure", L=450, W=450, cx=0, cy=0, moves=moves, use=True)], tmp_path)[0]
    assert got["fields"] == pytest.approx(dict(x=-10.0, y=5.0, yaw=-3.0), abs=0.06)
