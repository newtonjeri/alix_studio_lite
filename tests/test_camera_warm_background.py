"""The wrist camera's perception warmed up in the background after a real-arm start (the user, 11 Dec): the login page
opens at once, no robot motion starts until the warm-up ends (done or not), and the top bar's CAM circle says it loads."""
import threading
import time

import pytest

from alix_studio_lite.server.jobs import UserError


@pytest.fixture
def app(tmp_path):
    from alix_studio_lite import vendor_paths

    vendor_paths.activate()
    from alix_studio_lite.server.app import LiteApp
    from alix_studio_lite.server.project import open_project

    a = LiteApp(open_project(tmp_path, "commode_c"), tmp_path, log_dir=tmp_path / "logs", projects_dir=tmp_path / "projects")
    a.robot.connect("left")
    yield a


def _hold(monkeypatch, result="ok", fail=False):
    """warm_up stood in by one that waits for the test's go (and fails when ``fail``)."""
    from alix_studio_lite.server import mechanism

    go = threading.Event()

    def fake(robot):
        go.wait(10)
        if fail:
            raise RuntimeError("boom")
        return result

    monkeypatch.setattr(mechanism, "warm_up", fake)
    return go


def test_no_motion_while_the_camera_warms_up_then_allowed(app, monkeypatch):
    from alix_studio_lite.server import mechanism

    go = _hold(monkeypatch)
    told = []
    th = mechanism.warm_up_in_background(app.robot, lambda r, s: told.append(r))
    assert app.robot.camera_warming is not None
    with pytest.raises(UserError) as exc:
        app.robot.require_motion("left")
    assert "still loading" in str(exc.value) and "Nothing moved" in str(exc.value)
    assert exc.value.code == "busy" and "CAM" in exc.value.hint
    go.set()
    th.join(5)
    assert app.robot.camera_warming is None and told == ["ok"]
    app.robot.require_motion("left")                       # allowed once it is done


def test_the_hold_lifts_when_the_warm_up_fails(app, monkeypatch):
    from alix_studio_lite.server import mechanism

    go = _hold(monkeypatch, fail=True)
    told = []
    th = mechanism.warm_up_in_background(app.robot, lambda r, s: told.append(r))
    go.set()
    th.join(5)
    assert app.robot.camera_warming is None                # a failed warm-up never holds motion
    assert told and told[0].startswith("not warmed")
    app.robot.require_motion("left")


def test_a_job_start_is_refused_while_warming(app, monkeypatch):
    """Every motion job starts through _start → require_motion: none starts meanwhile."""
    from alix_studio_lite.server import mechanism

    go = _hold(monkeypatch)
    th = mechanism.warm_up_in_background(app.robot)
    try:
        with pytest.raises(UserError, match="still loading"):
            app.robot._start("move", "test move", lambda job: None, "left", app.robot.mode)
    finally:
        go.set()
        th.join(5)


def test_cam_circle_says_loading_while_warming(app, monkeypatch):
    from alix_studio_lite.server import api_v2, mechanism

    go = _hold(monkeypatch)
    th = mechanism.warm_up_in_background(app.robot)
    try:
        c = api_v2._camera_status(app)
        assert c["level"] == "weak" and c["warming"] and "loading" in c["text"]
    finally:
        go.set()
        th.join(5)
    assert app.robot.camera_warming is None


def test_a_slow_answer_while_warming_is_logged(app, monkeypatch):
    from alix_studio_lite.server import app as app_mod

    seen = []
    monkeypatch.setattr(app.log, "hardware", lambda side, verb, **kw: seen.append(kw.get("text")))

    class H(app_mod.Handler):
        def __init__(self):
            self.path = "/api/projects"

        def _dispatch(self, method):
            time.sleep(0.05)

    H.app = app
    monkeypatch.setattr(H, "SLOW_WHILE_WARMING_S", 0.01)
    app.robot.camera_warming = time.monotonic()
    H().do_GET()
    app.robot.camera_warming = None
    H().do_GET()                                           # not logged once it is done
    assert len(seen) == 1 and "GET /api/projects" in seen[0]
