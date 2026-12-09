"""Merge + Sequence S2 (feedback v5, slide 9; its plan: the owner, 22 Oct): each arm's rows run top to bottom, both
arms starting together, and an arm waits only at a Meet (both arms meet), at a Wait-for (until the other arm has
finished the row it names) and at a lid or seat task (flow.py). V53's Dual Rule and its SAFE TIMELINE planner are gone;
a V53 file loads with its RUN FIRST / WAIT OTHER pairs as Meets and a Wait-for, which run them as V53 did (the owner's
V6 files here). The steps are checked as runner v14 checks them, each row with its uid; a run is a single task, a
dual-arm task or the sequences; Simulation Mode times both arms through the plan as the robot runs (each step's range,
measured), says what would not be right on the robot and checks collisions, the two arms against each other at every
timing their ranges allow; Real Machine Mode only after the same run completed in Simulation."""
import json
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest

from alix_studio_lite import vendor_paths

V6 = vendor_paths.LITE_ROOT / "tests/data/legacy_v6"


def v6():
    return [json.loads((V6 / f"{s}_V6_70SERIES_FINAL.json").read_text())["steps"] for s in ("LEFT", "RIGHT")]


def prog(i):
    return {"type": "program", "id": i, "name": "", "speed": 100, "transit_speed": 30}


def numbered(left, right):
    from alix_studio_lite.server import workflow

    return workflow._numbered({"left": workflow.check_steps(left, "left"), "right": workflow.check_steps(right, "right")})


def kinds(plan, side):
    from alix_studio_lite.server import workflow

    return [[(x["type"], x.get("id")) for x in part] for st in plan for s, part in workflow._items(st) if s == side]


def test_a_tracks_execution_time_is_its_lines_less_one_on_the_5_ms_clock():
    from alix_studio_lite.motion import track

    assert track.duration_s(300) == 1.495 and track.duration_s(1) == 0.0 and track.duration_s(0) is None
    assert track.duration_s(None) is None and track.duration_s("600") == 2.995


def test_each_arm_runs_its_rows_and_waits_only_where_the_sequence_says():
    """Both arms start together and go through their own rows; a Meet is a point both arms reach before either goes
    on (the plan's stages end there); a Wait-for holds its arm until the other arm has finished the row it names (its
    uid, kept as rows move); nothing else waits: no tail, no refusal for a Program on one arm only or used twice."""
    from alix_studio_lite.server import flow, workflow

    wait5 = {"type": "wait", "seconds": 5.0}
    steps = numbered([prog(80), wait5, prog(80), {"type": "meet"}, prog(84)], [prog(80), {"type": "meet"}, prog(82)])
    run = workflow.plan_for(steps, "both")
    assert [(st["kind"], st["program_id"]) for st in run["plan"]] == [("parallel", "PART 1"), ("parallel", "PART 2")]
    assert kinds(run["plan"], "left") == [[("program", 80), ("wait", None), ("program", 80)], [("program", 84)]]
    assert run["plan"][0]["meet_rows"] == {"left": 4, "right": 2} and run["counts"]["parts"] == 2
    left, right = workflow.check_steps([prog(84), prog(85)], "left"), workflow.check_steps([prog(81), prog(82)], "right")
    right.insert(1, {"type": "wait_for", "target": {"uid": left[0]["uid"]}})          # the right's 82 after the left's 84
    steps = workflow._numbered({"left": workflow.check_steps(left, "left"), "right": workflow.check_steps(right, "right")})
    plan = workflow.plan_for(steps, "both")["plan"]
    wait = plan[0]["right"]["steps"][1]
    assert wait["type"] == "wait_for" and wait["_target"] == {"side": "left", "row": 1, "index": 0, "done": False}
    moved = [left[1], left[0]]                                                           # the target moves: the wait follows it
    plan = workflow.plan_for(workflow._numbered({"left": moved, "right": workflow.check_steps(right, "right")}), "both")["plan"]
    assert plan[0]["right"]["steps"][1]["_target"]["row"] == 2
    alone = workflow.plan_for(steps, "right")                                          # RUN RIGHT: nothing to wait for
    assert [x["type"] for x in alone["plan"][0]["right"]["steps"]] == ["program", "program"] and "passed over" in alone["said"][0]
    for left, right, said in (
            ([prog(1), {"type": "meet"}], [prog(2)], "Each Meet needs its partner on the other arm: the LEFT list has 1"),
            ([{"type": "wait_for", "target": {"uid": "gone"}}, prog(1)], [prog(2)], "no longer there"),
            ([{"type": "wait_for", "target": {"program": 9}}, prog(1)], [prog(2)], "Program 9, which is not in the RIGHT list"),
            ([{"type": "meet"}, {"type": "mechanism", "task": "lid_open"}], [{"type": "mechanism", "task": "lid_open"}, {"type": "meet"}],
             "must come in the same order on both arms")):
        with pytest.raises(workflow.UserError, match=said):
            workflow.plan_for(numbered(left, right), "both")
    # each arm waiting for the other: refused, saying where each waits
    left = workflow.check_steps([prog(1), prog(2)], "left")
    right = workflow.check_steps([prog(3), prog(4)], "right")
    left.insert(0, {"type": "wait_for", "target": {"uid": right[1]["uid"]}})
    right.insert(0, {"type": "wait_for", "target": {"uid": left[2]["uid"]}})
    with pytest.raises(workflow.UserError, match="The arms would wait for each other for ever: LEFT row 1 waits for RIGHT row 3; "
                                                 "RIGHT row 1 waits for LEFT row 3"):
        workflow.plan_for(workflow._numbered({"left": workflow.check_steps(left, "left"),
                                              "right": workflow.check_steps(right, "right")}), "both")
    left = workflow.check_steps([prog(1), {"type": "meet"}, prog(2)], "left")              # waiting past a Meet: never ends
    right = workflow.check_steps([prog(3), {"type": "meet"}], "right")
    right.insert(0, {"type": "wait_for", "target": {"uid": left[2]["uid"]}})
    with pytest.raises(workflow.UserError, match="wait for each other for ever"):
        workflow.plan_for(workflow._numbered({"left": left, "right": workflow.check_steps(right, "right")}), "both")
    assert flow.counts(run["plan"])["waits_for"] == 0


def test_a_v53_file_loads_with_its_handoffs_as_meets_and_a_wait_for():
    """The owner's V6 files (V53's): TOGETHER needs nothing; Programs 78 and 79 (RUN FIRST on the left, WAIT OTHER on
    the right) run one arm at a time as V53 ran them: both arms meet before and after each, and the right waits for the
    left's. Lite's own files keep the rows and uids; a file of the other arm is refused."""
    from alix_studio_lite.server import workflow

    left_doc, right_doc = (json.loads((V6 / f"{s}_V6_70SERIES_FINAL.json").read_text()) for s in ("LEFT", "RIGHT"))
    left, right = workflow.from_document("left", left_doc), workflow.from_document("right", right_doc)
    assert all("dual_rule" not in x and x["uid"] for x in left + right)
    assert [x["type"] for x in left].count("meet") == 4 == [x["type"] for x in right].count("meet")
    run = workflow.plan_for(workflow._numbered({"left": left, "right": right}), "both")
    assert [st["program_id"] for st in run["plan"]] == ["PART 1", "PART 2", "PART 3", "PART 4"]
    assert kinds(run["plan"], "left")[1:3] == [[("program", 78)], [("program", 79)]]
    assert kinds(run["plan"], "right")[1:3] == [[("wait_for", None), ("program", 78)], [("wait_for", None), ("program", 79)]]
    waits = [st["right"]["steps"][0]["_target"] for st in run["plan"][1:3]]
    assert [(w["side"], left[w["index"]]["id"]) for w in waits] == [("left", 78), ("left", 79)]
    saved = workflow.document("left", left)
    assert saved["format"] == workflow.LITE_FORMAT and workflow.from_document("left", saved) == left
    with pytest.raises(workflow.UserError, match="LEFT sequence: it never loads into the RIGHT arm"):
        workflow.from_document("right", saved)


def test_rows_are_checked_with_their_uids_and_a_kept_sequence_is_brought_up_to_date(tmp_path):
    from alix_studio_lite.server import workflow
    from alix_studio_lite.server.jobs import UserError

    left_doc = json.loads((V6 / "LEFT_V6_70SERIES_FINAL.json").read_text())
    steps = workflow.from_document("left", left_doc)
    assert steps[3] == {"type": "program", "id": 71, "name": "L_P01P02.txt", "speed": 100, "transit_speed": 30, "uid": steps[3]["uid"]}
    assert [x for x in steps if x["type"] == "wait"][0] == {"type": "wait", "seconds": 2.0, "note": "MANUAL LID COVER OPEN",
                                                            "uid": [x for x in steps if x["type"] == "wait"][0]["uid"]}
    with pytest.raises(UserError, match="wrong sequence format"):
        workflow.from_document("left", {"steps": []})
    old = {"format": workflow.FORMAT, "side": "left", "steps": [{"type": "program", "id": 5, "speed": 40}]}
    assert workflow.from_document("left", old)[0]["transit_speed"] == 30                 # V53's v51 compatibility
    same = workflow.check_steps([dict(prog(1), uid="abc"), dict(prog(2), uid="abc"), prog(3)], "left")
    assert same[0]["uid"] == "abc" and len({x["uid"] for x in same}) == 3                 # a copy gets its own
    for bad, said in (({"type": "pole", "mm": 400}, "row 1: pole target must be 0-315 mm"),
                      ({"type": "hand", "values": [1, 2, 3]}, "row 1: hand step requires exactly 6 values"),
                      ({"type": "wait_for"}, "row 1: a Wait-for names the other arm's row it waits for"),
                      ({"type": "wait_for", "target": {"program": 300}}, "row 1: a Wait-for names a Program 1-100"),
                      ({"type": "jump"}, "row 1: workflow step type must be")):
        with pytest.raises(UserError, match=said.replace("(", r"\(")):
            workflow.check_steps([bad], "left")
    assert workflow.check_steps([dict(prog(1), dual_rule="TOGETHER")], "left")[0].get("dual_rule") is None
    # a sequence kept before 22 Oct (V53's Dual Rule, no uids) is brought to today's form once, and kept so
    units = type("U", (), {"root": str(tmp_path), "lock": threading.RLock()})()
    (tmp_path / "sequence").mkdir()
    l6, r6 = v6()
    (tmp_path / "sequence" / "s2.json").write_text(json.dumps({"left": l6, "right": r6, "updated": "then"}))
    first = workflow.load(units)
    assert all("dual_rule" not in x and x.get("uid") for s in ("left", "right") for x in first[s])
    assert workflow.load(units) == first                                               # the same uids every time
    assert [x["type"] for x in first["right"]].count("wait_for") == 2


def test_a_single_task_or_a_dual_arm_task():
    """What is run (the owner, 16 Oct): a Program row alone on its arm with the Pole and Hand in force before it; one
    part of the plan between two meeting points, each arm staged the same way, a Wait-for whose row is outside it done."""
    from alix_studio_lite.server import workflow
    from alix_studio_lite.server.jobs import UserError

    left, right = (workflow.check_steps(s, side) for s, side in zip(v6(), ("left", "right")))
    steps = workflow._numbered({"left": left, "right": right})
    task = workflow.plan_for(steps, "both", {"scope": "task", "side": "left", "row": 6})     # Program 73: hand (row 2), pole 5
    assert task["mode"] == "left" and task["pick"] == {"scope": "task", "side": "left", "row": 6} and "right" not in task["steps"]
    assert [(st["type"], st["_row"]) for st in task["steps"]["left"]] == [("hand", 2), ("pole", 5), ("program", 6)]
    assert [st["kind"] for st in task["plan"]] == ["single"] and task["plan"][0]["program_id"] == 73
    with pytest.raises(UserError, match="LEFT row 1 is not a Program row"):
        workflow.plan_for(steps, "both", {"scope": "task", "side": "left", "row": 1})
    full = workflow.plan_for(steps, "both")["plan"]
    dual = workflow.plan_for(steps, "both", {"scope": "dual", "stage": 1})                  # PART 2: left 78, right waits, 78
    assert [st["kind"] for st in dual["plan"]] == ["parallel"] and dual["mode"] == "both"
    for side in ("left", "right"):                                   # the pole and hand in force, then the stage's own rows
        kinds_ = [st["type"] for st in dual["steps"][side]]
        assert "program" in kinds_ and {"pole", "hand"} <= set(kinds_[:kinds_.index("program")])
    assert dual["plan"][0]["right"]["steps"][-2]["_target"]["done"] is False                # the left's 78 is in it: waited for
    ids = {side: [x["id"] for x in full[1][side]["steps"] if x["type"] == "program"] for side in ("left", "right")}
    assert workflow.plan_for(steps, "both", {"scope": "dual", "stage": 1, "ids": ids})["mode"] == "both"
    with pytest.raises(UserError, match="Stage 2 holds LEFT Program") as e:
        workflow.plan_for(steps, "both", {"scope": "dual", "stage": 1, "ids": dict(ids, left=[99])})
    assert e.value.code == "pick"
    with pytest.raises(UserError, match="LEFT row 6 holds Program 73 now, not Program 72") as e:
        workflow.plan_for(steps, "both", {"scope": "task", "side": "left", "row": 6, "id": 72})


def test_a_move_after_a_program_clears_the_arms_4105_first():
    """The lab, 21 Oct 22:29 and 22:41, 22 Oct 21:12: the Home MoveJ after an arm's last Program returned 1 at once and the
    arm went Home anyway; each Program had raised 4105 (a joint over its speed limit), which runner v14 lets stand, and the
    SDK's blocking move returns 1 while any code is latched (a 2 s wait after the Program changed nothing). Before such a
    move, after a Program or a lid or seat task on that arm, and at the run's start, Lite reads the arm's errors and clears
    a 4105 alone: a clear step of its own, between two runner calls; across stages; and before a lid or seat task."""
    from alix_studio_lite.server import workflow

    assert workflow.WARN_ONLY == {"4105"}
    home = {"type": "global", "name": "HOME", "move": "movej", "speed": 20, "wait_s": 0.0}
    left = [home, prog(80), {"type": "wait", "seconds": 0.5}, home, home, prog(81), {"type": "hand", "values": [1000] * 6}, home,
            {"type": "meet"}, prog(83)]
    right = [home, prog(80), prog(54), {"type": "meet"}, home]
    run = workflow.plan_for(numbered(left, right), "both")
    assert [st["kind"] for st in run["plan"]] == ["parallel", "parallel"]
    lp = run["plan"][0]["left"]["steps"]
    # row 1: the run's start; row 4: after Program 80 (a Wait between changes nothing); row 5: no Program since row 4's
    # clear; row 8: after Program 81 (a Hand between changes nothing)
    assert [x["_row"] for x in lp if x["type"] == "clear"] == [1, 4, 8]
    assert [x["type"] for x in lp[:3]] == ["clear", "global", "program"]
    rp = run["plan"][1]["right"]["steps"]                          # after a Meet, from the Program before it
    assert [x["type"] for x in rp] == ["clear", "global"] and rp[0]["_row"] == 5
    assert [w for w, _ in workflow._segments(lp)] == ["clear", "steps", "clear", "steps", "clear", "steps"]   # a runner call each
    assert "4105" in workflow._step_words(rp[0])
    alone = workflow.plan_for(numbered(left, [home, prog(80), prog(54), home]), "right")["plan"][0]["right"]["steps"]
    assert [x["type"] for x in alone] == ["clear", "global", "program", "program", "clear", "global"]
    task = {"type": "mechanism", "task": "lid_open"}
    after = workflow.plan_for(numbered([prog(80), task], [prog(80), dict(home), task]), "both")
    assert [(st["kind"], st.get("clear")) for st in after["plan"]] == [("parallel", None), ("mechanism", ["left"])]   # the right's Home's
    first = workflow.plan_for(numbered([task, prog(80)], [task, prog(81)]), "both")
    assert [(st["kind"], st.get("clear")) for st in first["plan"]] == [("mechanism", ["left", "right"]), ("parallel", None)]
    ready = workflow.plan_for(numbered([home, task], [home, task]), "both")      # the Homes' clears were the last motion
    assert ready["plan"][-1]["kind"] == "mechanism" and "clear" not in ready["plan"][-1]


def test_after_the_lid_and_seat_tasks_each_arm_goes_to_its_next_tasks_start():
    """The owner, 24 Oct: "after any lid or seat task, open or close, move to the start state of the next task: pole,
    hand and arm", in place of 22 Oct's pole and hand put back as they were before the tasks. On the last task of each
    run of them (the stages keep their numbers), each arm's next row that moves it: a Program, its own pole and hand
    (else its rows') and its first point; a Global Point, its rows' pole and hand (its own row moves the arm). Its Pole
    and Hand rows before it are that move's (out of the plan), past a Meet neither arm moves before; a Wait first:
    nothing. A task picked alone goes nowhere after."""
    from alix_studio_lite.server import workflow

    lid, seat = {"type": "mechanism", "task": "lid_open"}, {"type": "mechanism", "task": "seat_open"}
    grip, clean = [0, 0, 0, 0, 150, 1000], [1000, 1000, 1000, 1000, 0, 1000]
    stp = {"type": "global", "name": "L_STP", "move": "movej", "speed": 100, "wait_s": 0}
    left = [prog(80), lid, {"type": "pole", "mm": 200}, {"type": "hand", "values": clean}, {"type": "meet"}, prog(81), seat,
            {"type": "pole", "mm": 120}, stp, prog(83)]
    right = [prog(80), lid, {"type": "meet"}, {"type": "hand", "values": grip}, prog(54), seat, {"type": "wait", "seconds": 1},
             prog(82)]
    own = {"left": {81: {"stage": {"pole_mm": 210.0, "hand": clean}, "first_deg": [1, 2, 3, 4, 5, 6, 7]}},
           "right": {54: {"stage": None, "first_deg": None}}}
    run = workflow.plan_for(numbered(left, right), "both", own=own)
    plan = run["plan"]
    assert [(st["kind"], st.get("task"), sorted(st.get("then") or {})) for st in plan] == [
        ("parallel", None, []), ("mechanism", "lid_open", ["left", "right"]), ("parallel", None, []), ("parallel", None, []),
        ("mechanism", "seat_open", ["left"]), ("parallel", None, [])]
    then = plan[1]["then"]
    assert {k: then["left"][k] for k in ("row", "kind", "id", "pole_mm", "hand", "rows", "own", "arm_deg")} == dict(
        row=6, kind="program", id=81, pole_mm=210.0, hand=clean, rows=[3, 4], own=True, arm_deg=[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    assert then["right"]["id"] == 54 and then["right"]["pole_mm"] is None and then["right"]["hand"] == grip
    assert then["right"]["rows"] == [4] and "arm_deg" not in then["right"]           # its bytes not known: its own move
    assert plan[2]["left"]["steps"] == [] and [x["type"] for x in plan[3]["right"]["steps"]] == ["program"]
    assert [x["type"] for x in plan[3]["left"]["steps"]] == ["program"]               # 81 already at its own: nothing to set
    assert {k: plan[4]["then"]["left"][k] for k in ("kind", "name", "pole_mm", "rows")} == dict(kind="global", name="L_STP",
                                                                                              pole_mm=120.0, rows=[8])
    assert [x["type"] for x in plan[5]["left"]["steps"]] == ["clear", "global", "program"] and plan[5]["right"]["steps"][0]["type"] == "wait"
    assert workflow.then_title(plan[1]) == "Open the lid, then LEFT to Program 81's start and RIGHT to Program 54's start"
    assert workflow.plan_shape(plan)[1]["then"] == plan[1]["then"]                    # another start: another simulation
    alone = workflow.plan_for(numbered(left, right), "both", {"scope": "dual", "stage": 1})
    assert alone["plan"][0]["kind"] == "mechanism" and "then" not in alone["plan"][0]
    two = workflow.plan_for(numbered([lid, seat, prog(81)], [lid, seat, prog(82)]), "both")["plan"]
    assert [sorted(st.get("then") or {}) for st in two] == [[], ["left", "right"], []]   # after the run of tasks only


def test_each_program_runs_with_its_own_pole_and_hand_set_before_it():
    """The owner, 24 Oct: "every task runs with its own pole and hand state, applied before the arm moves ... no delay
    between pole and hand ... enforced in simulation and on hardware; for uploaded tasks the app applies the stored pole
    and hand". Before each Program whose own Lite knows (own_of: recorded when Lite sent it), the Pole and Hand rows
    right before it give way to its own, set where they differ from where the plan leaves the arm: both as one step (the
    hand moving while the pole travels, the Program straight after), or the one that differs, or nothing; a hand with a
    channel held is Lite's own step. A Program Lite knows no pole and hand of runs with its rows, as before."""
    from alix_studio_lite.server import workflow

    grip, clean, opened = [0, 0, 0, 0, 150, 1000], [1000, 1000, 1000, 1000, 0, 1000], [1000] * 6
    stages = {80: (50.0, clean), 81: (200.0, clean), 82: (200.0, grip), 83: (20.0, grip), 85: (20.0, [500, 500, 500, 500, None, None])}
    own = {"left": {pid: {"stage": {"pole_mm": p, "hand": h}} for pid, (p, h) in stages.items()}, "right": {}}
    left = [prog(80), prog(81), {"type": "hand", "values": opened}, prog(82), {"type": "pole", "mm": 100}, prog(83), prog(84), prog(85)]
    right = [{"type": "pole", "mm": 200}, prog(90)]
    run = workflow.plan_for(numbered(left, right), "both", own=own)
    lp = run["plan"][0]["left"]["steps"]
    assert [(x["type"], x.get("_own")) for x in lp] == [
        ("pole_hand", 80), ("program", None), ("pole", 81), ("program", None), ("hand", 82), ("program", None),
        ("pole", 83), ("program", None), ("program", None), ("pole_hand", 85), ("program", None)]
    assert lp[0]["mm"] == 50.0 and lp[0]["values"] == clean and lp[4]["values"] == grip and lp[6]["mm"] == 20.0
    assert lp[9]["values"] == [500, 500, 500, 500, None, None]                       # the thumb held: Lite's own step
    assert lp[5]["_own_stage"]["differ"] == [3] and lp[7]["_own_stage"]["differ"] == [5]   # the rows it set in place of
    assert workflow._step_words(lp[0]) == "Program 80's own pole 50 mm with the hand 1000,1000,1000,1000,0,1000 moving meanwhile"
    assert [x["type"] for x in run["plan"][0]["right"]["steps"]] == ["pole", "program"]   # none known: its rows, as before
    assert workflow.plan_shape(run["plan"])[0]["left"][0] == ["own", "pole_hand", 1, 50.0, clean]
    task = workflow.plan_for(numbered(left, right), "both", {"scope": "task", "side": "left", "row": 4, "id": 82}, own=own)
    assert [(x["type"], x.get("_own")) for x in task["plan"][0]["left"]["steps"]] == [("pole_hand", 82), ("program", None)]
    # in Simulation as on the robot: no Program runs at another pole or hand than its own (stage_off finds nothing)
    files = {"/p.txt": np.zeros((41, 7))}
    progs = {pid: dict(stage={"pole_mm": p, "hand": h}, file="/p.txt", sent=True, lines=41) for pid, (p, h) in stages.items() if pid != 85}
    for plan, stops in ((run["plan"], 0), (workflow.plan_for(numbered(left, right), "both")["plan"], 4)):   # without: 80-83
        said = []
        sim = workflow._ArmSim("left", dict(pole_mm=300.0, hand=opened, q_deg=[0.0] * 7), [180, 180, 225, 225, 225, 225, 225], 100,
                               progs, None, files.get, said)
        sim.run([x for x in plan[0]["left"]["steps"] if x.get("id") != 85 and x.get("_own") != 85], 0.0, 0)
        assert sum(1 for f in said if f["level"] == "stop") == stops


def test_the_lab_times_its_moves_as_the_controller_runs_them():
    """24 Oct: the RIGHT arm's MoveJ to R_R03_STP at 100 % (31.9 deg on J6) took 0.58 s, and S2 stopped both arms as
    "less than the least it takes (1.42 s)": its MoveJ times held every move to a second at least and half a second to
    settle. The controller's own law, from the lab's 133 MoveJs (movej_s), and its Programs' own moves to their first
    point (transit_s, slower, and not by the global speed: Program 54's 32 deg took 3.0 s at a global 100 %, where
    S2 allowed 1.1 s at most and stopped it)."""
    from alix_studio_lite.server import workflow

    rating = [180, 180, 225, 225, 225, 225, 225]
    rest = [0.0, -81.99, -26.0, 97.99, 6.0, 62.0, 69.0]
    stp = [-0.1, -86.08, -24.17, 76.39, 15.56, 93.87, 55.33]
    assert workflow.movej_s(rest, stp, 100, rating) == pytest.approx(0.58, abs=0.03)
    for q1, pct, lab in (([0, 0, 0, 0, 0, 0, 285.9], 15, 9.10), ([0, 0, 0, 0, 0, 0, 7.6], 15, 0.73),
                         ([0, 0, 0, 37.5, 0, 0, 0], 20 * 15 / 100, 6.15), ([0, 0, 0, 0, 0, 0, 69.0], 20, 2.13)):
        assert workflow.movej_s([0.0] * 7, q1, pct, rating) == pytest.approx(lab, rel=0.06)
    first = [-0.1, -86.2, -24.1, 76.1, 15.7, 94.3, 55.2]
    assert workflow.transit_s(rest, first, 30, rating) == pytest.approx(2.98, rel=0.03)
    assert workflow.transit_s([0.0] * 7, [0, 0, 0, 0, 0, 139.0, 0], 30, rating) == pytest.approx(10.6, rel=0.03)
    pts = {"points": {"R_R03_STP": stp}}
    sim = workflow._ArmSim("right", dict(pole_mm=200.0, hand=[1000] * 6, q_deg=rest), rating, 100, {}, pts, lambda _p: None, [])
    step = {"type": "global", "name": "R_R03_STP", "move": "movej", "speed": 100, "wait_s": 0.0, "_row": 9}
    sim.run([step], 0.0, 0)
    stopped = []
    on_line, close = workflow._watch(None, "right", [step], stopped.append, lambda _t: None)
    try:
        on_line("WORKFLOW STEP START 1/1: GLOBAL")
        time.sleep(0.61)
        on_line("WORKFLOW STEP COMPLETE 1/1: GLOBAL")
    finally:
        close()
    assert not stopped                                                           # 0.61 s: as the controller runs it


def test_a_pole_with_the_hand_is_timed_as_the_lab_ran_it():
    """24 Oct, Lite's Pole with the Hand: 3.49 s from 150 to 199 mm (S2 allowed 2.27-2.97 s and stopped both arms), 4.29
    and 4.46 s from 200 to 50 mm, 1.0-1.3 s with the pole already there; each within its range then. Since 26 Oct the step
    ends when the pole reads idle within 5 mm after its ramp, 0.75 s before the control program's creep allowance did
    (staging.POLE_RAMP_S against LIFT_CREEP_S 1.5): the lab's times less that, until the next pull measures them."""
    from alix_studio_lite.server import workflow

    clean = [1000, 1000, 1000, 1000, 0, 1000]
    for pole0, mm, hand0, lab in ((150.0, 200.0, clean, (3.49 - 0.75,)), (200.0, 50.0, [997, 1000, 995, 1000, 528, 960], (4.29 - 0.75, 4.46 - 0.75)),
                                  (200.0, 200.0, [1000, 1000, 1000, 1000, 0, 1000], ()), (200.0, 200.0, clean, ())):
        sim = workflow._ArmSim("right", dict(pole_mm=pole0, hand=hand0, q_deg=[0.0] * 7), [180] * 7, 100, {}, None, lambda _p: None, [])
        target = [0, 0, 0, 0, 150, 1000] if not lab else clean
        sim.run([{"type": "pole_hand", "mm": mm, "values": target, "_row": 2, "_rows": [1, 2]}], 0.0, 0)
        lo, _, hi = sim.acts[0]["own_times"]
        for t in lab or (1.0, 1.3):
            assert lo * (1 - workflow.STOP_STEP_MARGIN) - 0.15 < t < hi * (1 + workflow.STOP_STEP_MARGIN) + 0.15


def test_a_pole_with_the_hand_after_it_is_one_step():
    """The owner, 22 Oct: "there is a delay when the sequence moves from the pole movement to the hand movement" (the
    lab: 3.1 to 4.6 s from the pole's start to the hand's, runner v14 ending its Pole step only when the pole's travel
    model had run out). A Pole row with a Hand row straight after it, on one arm, is one step: the hand moves while the
    pole travels; both rows keep their numbers and are finished by it. Since 2 Dec (the user: together everywhere but
    in the lid and seat plans) a Hand with a Pole straight after it too; a row between them (a Wait) keeps them one
    after the other, and in Hand, Pole, Hand the Pole goes with the Hand after it."""
    from alix_studio_lite.server import workflow

    grip, opened = [0, 0, 0, 0, 150, 1000], [1000] * 6
    left = [{"type": "pole", "mm": 50}, {"type": "hand", "values": grip}, prog(80), {"type": "hand", "values": opened},
            {"type": "pole", "mm": 200}, prog(81), {"type": "pole", "mm": 20}, {"type": "wait", "seconds": 1}, {"type": "hand", "values": grip},
            prog(82), {"type": "hand", "values": opened}, {"type": "pole", "mm": 100}, {"type": "hand", "values": grip}]
    right = [{"type": "pole", "mm": 200}, {"type": "hand", "values": opened}, prog(80)]
    run = workflow.plan_for(numbered(left, right), "both")
    lp = run["plan"][0]["left"]["steps"]
    assert [x["type"] for x in lp] == ["pole_hand", "program", "pole_hand", "program", "pole", "wait", "hand",
                                       "program", "hand", "pole_hand"]
    assert lp[0]["_rows"] == [1, 2] and lp[0]["_row"] == 2 and lp[0]["mm"] == 50.0 and lp[0]["values"] == grip
    assert lp[2]["_rows"] == [4, 5] and lp[2]["_row"] == 5 and lp[2]["mm"] == 200.0 and lp[2]["values"] == opened
    assert lp[9]["_rows"] == [12, 13] and lp[9]["mm"] == 100.0 and lp[9]["values"] == grip
    assert [w for w, _ in workflow._segments(lp)][:2] == ["pair", "steps"]
    assert "moving meanwhile" in workflow._step_words(lp[0])
    shape = workflow.plan_shape(run["plan"])[0]["left"]
    assert shape[0] == ["pole_hand", 1, 2]
    alone = workflow.plan_for(numbered(left, right), "both", {"scope": "task", "side": "left", "row": 3, "id": 80})
    assert [x["type"] for x in alone["plan"][0]["left"]["steps"]] == ["pole_hand", "program"]   # a task's staging too


def test_the_same_steps_planned_otherwise_are_simulated_again():
    """A simulation is of a plan, not only of steps: one made before Lite planned the same steps otherwise (V53's planner
    gone on 22 Oct) no longer lets Real Machine Mode run them, and the refusal says so."""
    from alix_studio_lite.server import workflow

    run = workflow.plan_for(numbered([prog(71), {"type": "wait", "seconds": 2.0}, prog(72)], [prog(81), prog(82)]), "both")
    none = {"left": {}, "right": {}}, {"left": None, "right": None}
    now = workflow.identity_of(run, *none, 15)
    old = dict(now, plan=[{"kind": "parallel", "left": [1, 2], "right": [1]}, {"kind": "tail", "left": [3], "right": [2]}])
    assert old["steps"] == now["steps"] and workflow.digest(old) != workflow.digest(now)
    said = workflow._changed({"identity": old}, now)
    assert said == "changed since it was simulated: how its steps are planned into stages (Lite plans them otherwise since)"
    assert "planned into stages" in workflow._changed({"identity": {k: v for k, v in now.items() if k != "plan"}}, now)


def test_each_step_is_timed_as_the_robot_runs_it():
    """The lab's logs of 21 Oct (ROBOT_TIMES): a Program takes the controller's read of its file, its lines at 96-102 % of
    5 ms each, then its end; a move to its first point only when the arm is not there; a Hand runner v14's 0.75-1.3 s; a
    Pole ALIX's law and a little; a Global Point where the arm already is next to nothing. Each step keeps its range,
    and a timing ``lam`` puts every step at that point of it."""
    from alix_studio_lite.server import workflow

    md = np.zeros((2001, 7))
    md[:, 0] = np.linspace(0, 20000, 2001)                           # 0 to 20 deg on J1 over 10 s
    files = {"/f.txt": md}
    progs = {80: dict(file="/f.txt", sent=True, lines=2001)}
    pts = {"points": {"HOME": [0.0] * 7}}
    start = dict(pole_mm=200.0, hand=[1000] * 6, q_deg=[0.0] * 7)

    def sim(lam=None):
        return workflow._ArmSim("left", start, [180, 180, 225, 225, 225, 225, 225], 15, progs, pts, files.get, [], lam=lam)

    steps = [dict(prog(80), _row=1), {"type": "hand", "values": [0, 0, 0, 0, 150, 1000], "_row": 2},
             {"type": "pole", "mm": 50.0, "_row": 3}, {"type": "global", "name": "HOME", "move": "movej", "speed": 20, "wait_s": 0.0,
                                                       "_row": 4},
             {"type": "global", "name": "HOME", "move": "movej", "speed": 20, "wait_s": 0.0, "_row": 5}]
    a = sim()
    a.run(steps, 0.0, 0)
    p, h, pl, g, there = a.acts
    assert p["traj_t0"] == p["move_t0"] == pytest.approx(0.05 + 2001 * 0.23e-3, abs=1e-3)    # no move to its first point
    assert p["times"][0] == pytest.approx(0.05 + 2001 * 0.17e-3 + 0.96 * 10 + 0.05)
    assert p["times"][2] == pytest.approx(0.05 + 2001 * 0.37e-3 + 1.02 * 10 + 0.55)
    assert p["line_s"] == pytest.approx(0.005, abs=1e-6) and steps[0]["_t"]["play_s"] == 10.0
    assert h["times"] == pytest.approx((0.75, 0.82 + 0.25, 1.05 + 0.25))
    assert pl["times"][0] > 3.0 and pl["times"][2] - pl["times"][0] == pytest.approx(0.15)
    assert g["times"][1] > 2.0 and there["times"] == pytest.approx((0.05, 0.08, 0.15))
    fast, slow = sim(0.0), sim(1.0)
    for x in (fast, slow):
        x.run(steps, 0.0, 0)
    assert fast.acts[-1]["t1"] < a.acts[-1]["t1"] < slow.acts[-1]["t1"]
    assert fast.acts[0]["line_s"] == pytest.approx(0.0048, abs=1e-6) and slow.acts[0]["line_s"] == pytest.approx(0.0051, abs=1e-6)
    away = workflow._ArmSim("left", dict(start, q_deg=[-30.0, 0, 0, 0, 0, 0, 0]), [180, 180, 225, 225, 225, 225, 225], 15, progs,
                            pts, files.get, said := [])
    away.run([dict(prog(80), _row=1)], 0.0, 0)
    tr = away.acts[0]["transit"]
    law = 30 / (0.3 * workflow.TRANSIT_RATING_SHARE * 180) + workflow.TRANSIT_ACCEL_S        # the controller's own, at 30 %
    assert tr == pytest.approx([round(law * f, 3) for f in workflow.TRANSIT_BAND], abs=2e-3)
    assert away.acts[0]["traj_t0"] > away.acts[0]["move_t0"] and "first moves the arm 30 deg" in said[0]["text"]


def test_a_wait_for_holds_its_arm_until_the_other_has_finished_its_row():
    """In the simulation a Wait-for is a hold until the other arm's row ends (an action, so that every timing of the run
    has the same actions); the arm that ends a stage first holds for the other at the Meet."""
    from alix_studio_lite.server import workflow

    md = np.zeros((1001, 7))
    progs = {80: dict(file="/f.txt", sent=True, lines=1001), 81: dict(file="/f.txt", sent=True, lines=1001)}
    left = workflow.check_steps([prog(80), {"type": "meet"}, prog(81)], "left")
    right = workflow.check_steps([{"type": "wait", "seconds": 1.0}, prog(81), {"type": "meet"}], "right")
    right.insert(1, {"type": "wait_for", "target": {"uid": left[0]["uid"]}})
    run = workflow.plan_for(workflow._numbered({"left": left, "right": workflow.check_steps(right, "right")}), "both")
    start = dict(pole_mm=200.0, hand=[1000] * 6, q_deg=[0.0] * 7)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, {"/f.txt": md}.get, []) for s in ("left", "right")}
    stages, total = workflow.schedule(run, sims, 15)
    L, R = sims["left"].acts, sims["right"].acts
    hold = next(a for a in R if a.get("waits_for"))
    assert hold["t0"] == pytest.approx(R[0]["t1"], abs=1e-3) and hold["t1"] == pytest.approx(L[0]["t1"], abs=1e-3)   # until 80 ends
    assert R[2]["t0"] > L[0]["t1"]                                                                     # its 81 after that
    meet = [a for a in L if a.get("gate") and a["stage"] == 0][0]
    assert meet["text"] == "Meet the RIGHT arm" and meet["t1"] == pytest.approx(stages[0]["t1"], abs=1e-3)
    assert stages[1]["t0"] == stages[0]["t1"] and total == pytest.approx(max(L[-1]["t1"], R[-1]["t1"]), abs=1e-3)


def _drift_case(wait_for: bool):
    """The lab's near-collision of 21 Oct 23:18 in small (the E-stop pressed just before the arms touched): the left arm
    late in its program 84, the right arm's program 82 after six Hand steps and a short Wait (tests/data/s2_drift)."""
    from alix_workspace.collision import RobotCollisionModel

    from alix_studio_lite.motion import track
    from alix_studio_lite.server import robot_model, staging, workflow

    vendor_paths.activate()
    data = vendor_paths.LITE_ROOT / "tests/data/s2_drift"
    L, R = (np.asarray(track.read_md(data / f), float) for f in ("L84_tail.txt", "R82_head.txt"))
    md, grip, open_ = {"/L.txt": L, "/R.txt": R}, [0, 0, 0, 0, 150, 1000], [1000] * 6
    left = workflow.check_steps([prog(1)], "left")
    right = [{"type": "hand", "values": v} for v in (open_, grip) * 3] + [{"type": "wait", "seconds": 0.774}, prog(2)]
    if wait_for:
        right.insert(len(right) - 1, {"type": "wait_for", "target": {"uid": left[0]["uid"]}})
    run = workflow.plan_for(workflow._numbered({"left": left, "right": workflow.check_steps(right, "right")}), "both")
    progs = {"left": {1: dict(file="/L.txt", sent=True, lines=len(L))}, "right": {2: dict(file="/R.txt", sent=True, lines=len(R))}}
    starts = {"left": dict(pole_mm=200.0, hand=grip, q_deg=(L[0] / 1000).tolist()),
              "right": dict(pole_mm=200.0, hand=grip, q_deg=(R[0] / 1000).tolist())}

    def make_sims(lam):
        return {s: workflow._ArmSim(s, starts[s], [180, 180, 225, 225, 225, 225, 225], 15, progs[s], None, md.get, [], lam=lam.get(s))
                for s in ("left", "right")}

    sims = make_sims({"left": None, "right": None})
    workflow.schedule(run, sims, 15)
    model = robot_model.fk_model()
    base = robot_model._home(model, RobotCollisionModel.from_file(str(vendor_paths.URDF), tag="visual").index)
    for s in ("left", "right"):
        base = staging.start_values(s, base, starts[s])
    job = type("Job", (), {"progress": lambda self, *a: None, "sleep": lambda self, x: time.sleep(x), "check": lambda self: None})()
    return workflow._drift(dict(run, start=starts, md_of=md.get), make_sims, 15, {s: sims[s].acts for s in sims}, base, job)


def test_the_two_arms_are_checked_at_every_timing_their_ranges_allow():
    """The owner, 22 Oct: with each step's range known, the arms are checked against each other at every timing those
    ranges allow, CLEARANCE_MM apart. The lab's programs 84 and 82: as timed as a rule the right arm's opening swing
    passes the left hand clear, but with the right arm's Hand steps at their quickest and the left's program at its
    slowest it reaches the left hand: said, with how far ahead the right arm was then. A Wait-for the left's 84 before
    the right's 82 keeps them apart at every timing."""
    out = _drift_case(wait_for=False)
    assert out["timings"] >= 10 and out["clearance_mm"] == 50 and out["band_s"] > 5
    assert out["events"] and not any(e["lam"] is None for e in out["events"])           # as a rule: clear
    e = out["events"][0]
    assert e["right_ahead_s"] > 1.0 and e["min_mm"] < 50 and "IRH_right_thumb_2" in e["links"]
    said = out["findings"][0]["text"]
    assert "The two arms come closer than 50 mm: LEFT row 1 (Program 1" in said and "when the RIGHT arm runs" in said
    assert "keep the arms apart with a Meet or a Wait-for" in said and out["findings"][0]["level"] == "warn"
    kept = _drift_case(wait_for=True)
    assert kept["events"] == [] and kept["findings"] == [] and kept["timings"] >= 10


def test_the_clearance_check_measures_the_gap_between_the_arms():
    """At the lab's stop of 21 Oct 23:18:53 the two arms stood 12 mm apart (the left wrist's camera holder, the right
    thumb): closer than 50 mm, said with the exact gap; at the model's standing pose they are far apart."""
    from alix_workspace.collision import RobotCollisionModel

    from alix_studio_lite.server import collision_check, robot_model, staging

    vendor_paths.activate()
    model = robot_model.fk_model()
    home = robot_model._home(model, RobotCollisionModel.from_file(str(vendor_paths.URDF), tag="visual").index)
    stop = {"left": [-25.458, -1.705, -15.515, 35.885, -129.774, -64.576, 157.298],
            "right": [36.811, -11.173, -28.265, 112.847, -19.411, -75.141, 75.4]}
    hands = {"left": [555, 524, 512, 543, 525, 986], "right": [998, 1000, 1000, 1000, 995, 987]}
    standing = {s: [float(np.degrees(home[f"{staging.SIDE_PREFIX[s]}_joint{i}"])) for i in range(1, 8)] for s in ("left", "right")}

    def case(q):
        return dict(times=[0.0, 0.04], arms={s: dict(pole=np.array([200.0, 200.0]), hand=np.array([hands[s]] * 2, float),
                                                      q=np.array([q[s]] * 2, float), known=[True, True]) for s in ("left", "right")})

    near, far = collision_check.clearance_states([case(stop), case(standing)], home, 50.0)
    assert len(near["events"]) == 1 and far["events"] == []
    e = near["events"][0]
    assert e["exact_mm"] == pytest.approx(12.2, abs=1.0) and e["min_mm"] <= e["exact_mm"] + 0.1        # a hull is never farther
    assert e["first_t"] == 0.0 and e["last_t"] == 0.04


# ── Simulation Mode and the gate to Real Machine Mode, on the stand-in (no controller)

PID = "alix_s2"
P = f"/api/projects/{PID}"


@pytest.fixture(scope="module")
def lite(tmp_path_factory):
    vendor_paths.activate()
    from alix_studio_lite.server.app import LiteApp, make_server
    from alix_studio_lite.server.project import open_project

    data = tmp_path_factory.mktemp("lite-s2")
    app = LiteApp(open_project(data, "commode_c"), data)
    srv = make_server(app, 0)
    threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
    ctx = {"base": f"http://127.0.0.1:{srv.server_address[1]}", "app": app, "data": data}
    ctx["tok"] = call(ctx, "POST", "/api/auth/login", {"pin": "1234"})["token"]
    call(ctx, "PUT", P, {"id": PID, "name": "S2", "archived": False, "state": {"currentTask": 0}})
    yield ctx
    srv.shutdown()


def call(ctx, method, path, body=None):
    headers = {"Content-Type": "application/json", "X-Lite-Token": ctx.get("tok") or ""}
    r = urllib.request.Request(ctx["base"] + path, method=method, headers=headers,
                               data=None if body is None else json.dumps(body).encode())
    with urllib.request.urlopen(r, timeout=240) as resp:
        return json.loads(resp.read())


def wait(ctx, job, timeout=240):
    t0 = time.time()
    while True:
        j = call(ctx, "GET", f"/api/jobs/{job['id']}")
        if j["state"] != "running":
            return j
        assert time.time() - t0 < timeout, j
        time.sleep(0.2)


def sent(ctx, side, pid, name, pole, hand, start):
    """A file the stand-in holds as program ``pid``, as Lite sends it, with the project's file of its bytes."""
    from alix_studio_lite.motion import track

    key = {"left": "L-R01", "right": "R-R02"}[side] if pid < 75 else {"left": "L-R02", "right": "R-R03"}[side]
    t = np.linspace(0.0, 1.0, 300)[:, None]
    md = np.round((np.array([start]) + 6.0 * np.sin(2 * np.pi * t)) * 1000).astype(np.int64)
    out = call(ctx, "POST", f"{P}/units/{key}/recordings", {"source": "upload", "name": name, "content": track.track_bytes(md).decode(),
                                                            "pole_mm": pole, "hand": hand})
    assert "error" not in out, out
    rec = next(r for r in out["unit"]["recordings"] if r["file"] == out["saved"])
    arm = ctx["app"].robot.arm(side)
    arm.programs[pid] = dict(name=name[:-4], lines=300, bytes=1, sha256=rec["sha256"], stage=rec["stage"], first_row=md[0].tolist(),
                             uploaded="2026-10-16 12:00")
    arm.save()


def test_simulation_times_both_arms_and_gates_real(lite):
    sent(lite, "left", 71, "L_s2_a.txt", 150, "GRIP", [10, -40, 0, 80, 0, 40, 0])
    sent(lite, "right", 71, "R_s2_a.txt", 50, "GRIP", [-10, -40, 0, 80, 0, 40, 0])
    left = [{"type": "pole", "mm": 200}, {"type": "hand", "values": [0, 0, 0, 0, 150, 1000]}, {"type": "pole", "mm": 150},
            {"type": "program", "id": 71, "transit_speed": 30, "dual_rule": "TOGETHER"},
            {"type": "program", "id": 72, "transit_speed": 30, "dual_rule": "TOGETHER"}]
    right = [{"type": "pole", "mm": 200}, {"type": "program", "id": 71, "transit_speed": 30, "dual_rule": "TOGETHER"},
             {"type": "wait", "seconds": 1.5}]
    call(lite, "PUT", f"{P}/workflow/left", {"steps": left})
    kept = call(lite, "PUT", f"{P}/workflow/right", {"steps": right})["right"]
    assert {k: v for k, v in kept[2].items() if k != "uid"} == {"type": "wait", "seconds": 1.5} and kept[2]["uid"]
    assert all("dual_rule" not in x for x in kept)                   # V53's Dual Rule: gone (22 Oct)
    plan = call(lite, "POST", f"{P}/workflow/plan", {"mode": "both"})
    assert [s["kind"] for s in plan["stages"]] == ["parallel"] and plan["counts"]["parts"] == 1      # no tail of V53's

    j = wait(lite, call(lite, "POST", f"{P}/workflow/simulate", {"mode": "both"}))
    assert j["state"] == "done", j
    sim = j["result"]
    st = sim["stages"]
    assert st[0]["t0"] == 0 and st[0]["t1"] == pytest.approx(sim["total_s"], abs=1e-3)
    assert st[0]["t1_range"][0] <= st[0]["t1"] <= st[0]["t1_range"][1]                  # as fast and as slow as they run
    assert sim["drift"]["clearance_mm"] == 50 and sim["drift"]["timings"] >= 1          # both arms, at every timing
    la, ra = sim["acts"]["left"], sim["acts"]["right"]
    # rows 1-3 give way to Program 71's own pole and hand (the owner, 24 Oct), one step: the hand moving while the pole
    # travels (22 Oct), the Program straight after
    assert [a["kind"] for a in la] == ["pole_hand", "program", "program"] and [a["row"] for a in la] == [4, 4, 5]
    assert la[0]["pole_s"] > 0 and la[0]["hand_s"] > 0 and la[0]["t1"] - la[0]["t0"] >= max(la[0]["pole_s"], la[0]["hand_s"])
    assert la[0]["pole1"] == 150.0 and la[0]["hand1"] == [0, 0, 0, 0, 150, 1000] and la[1]["t0"] == la[0]["t1"]
    assert la[1]["drawn"] and la[1]["lines"] == 300 and 299 * la[1]["line_s"] == pytest.approx(299 * 0.005, abs=1e-3)
    assert la[1]["t1"] > la[1]["traj_t0"] + 1.495 and la[1]["traj_t0"] > la[1]["t0"]      # the file read first, the end after
    assert sim["programs"]["left"]["71"]["seconds"] == pytest.approx(1.495)                  # its execution time travels with it
    src = call(lite, "GET", f"{P}/workflow/left/sources")
    assert next(p for p in src["programs"] if p["id"] == 71)["seconds"] == pytest.approx(1.495)
    assert not la[2]["drawn"]                                    # program 72: Lite never sent it
    # its Pole row's 200 mm, not the 50 mm it was sent with: since 24 Nov a Program's Pole row is its pole (the user:
    # "editing the pole value in either the sequence or the file ... should make the change take effect"; "both places
    # hold one value"); until then (the owner, 24 Oct) its own 50 mm stood against the row. Its hand is still its own.
    assert ra[0]["kind"] == "pole_hand" and ra[0]["pole1"] == 200.0 and ra[0]["hand1"] == [0, 0, 0, 0, 150, 1000]
    assert ra[1]["t0"] == ra[0]["t1"] and ra[2]["kind"] == "wait" and ra[2]["stage"] == 0   # its own, straight after its 71
    texts = " | ".join(f["text"] for f in sim["findings"])
    assert "LEFT row 5: program 72 is not drawn (Lite has not sent this program; no file of its name in the project" in texts
    assert "From here the arm's pose is not known" in texts             # the check leaves that arm out after it
    assert ("RIGHT row 2, program 71: it was trained at pole 50 mm (Lite's record of sending it), and its Pole row (row 1) sets "
            "200 mm. It runs at the set height, 200 mm.") in texts       # said every time, as a warning the run asks about
    assert "RIGHT row 2, program 71: it runs with its own pole and hand" not in texts   # no row gives way on the RIGHT now
    assert not [f for f in sim["findings"] if f["level"] == "stop"]                     # no Program off its own any more
    col = sim["collisions"]
    assert col["samples"] > 100 and col["checked"]["two_arms"] and set(col["checked"]["arms"]) == {"left", "right"}
    fr = call(lite, "POST", f"{P}/workflow/frames", {"side": "left", "stage": 0})
    assert fr["times"][0] == 0 and fr["times"][-1] == pytest.approx(la[2]["t1"], abs=1e-3) and len(fr["links"]) > 20
    assert call(lite, "POST", f"{P}/workflow/frames", {"side": "right", "stage": -1})["times"] == [0.0]

    view = call(lite, "GET", f"{P}/workflow")["sim"]
    assert view["hash"] == sim["hash"] and not view["completed"] and "q0" not in view["acts"]["left"][0]
    refused = call(lite, "POST", f"{P}/workflow/run", {"mode": "both"})
    assert refused["code"] == "mode"                             # Visual sim: never on the robot
    assert "no longer the last" in call(lite, "POST", f"{P}/workflow/played", {"hash": "x"})["error"]
    assert call(lite, "POST", f"{P}/workflow/played", {"hash": sim["hash"]})["completed"]

    from alix_studio_lite.server import workflow
    from alix_studio_lite.server.lite_units import LiteUnits

    units = LiteUnits(lite["app"].store.folder(PID), "commode_c")
    steps = workflow._numbered(workflow.load(units))
    progs = {s: workflow.programs_known(lite["app"], units, s) for s in workflow.ARMS}
    run = workflow.plan_for(steps, "both", None, own=workflow.own_for(lite["app"], units, progs, steps))
    same = workflow.identity_of(run, progs, {"left": None, "right": None}, int(lite["app"].robot.speed_pct))
    assert workflow.digest(same) == sim["hash"]
    other = dict(same, overall=same["overall"] + 1)
    assert "the speed (simulated at" in workflow._changed(workflow.load_sim(units), other)
    call(lite, "PUT", f"{P}/workflow/right", {"steps": right[:2]})
    steps2 = workflow._numbered(workflow.load(units))
    run2 = workflow.plan_for(steps2, "both", None, own=workflow.own_for(lite["app"], units, progs, steps2))
    assert "its steps" in workflow._changed(workflow.load_sim(units), workflow.identity_of(run2, progs, {"left": None, "right": None},
                                                                                           same["overall"]))


def test_a_simulation_is_checked_again_in_one_commode_state(lite):
    """S2's 3D (view3d.js): a commode state chosen under the view checks the same run again with the commode in
    that state throughout (the owner, 16 Oct: an override in the view only); the run and its own check stay."""
    sim = call(lite, "GET", f"{P}/workflow")["sim"]
    r = wait(lite, call(lite, "POST", f"{P}/workflow/collisions", {"hash": sim["hash"], "phase": "seat_open"}))
    assert r["state"] == "done", r
    out = r["result"]
    assert out["phase"] == "seat_open" and out["hash"] == sim["hash"] and isinstance(out["spans"], list)
    assert out["samples"] > 100 and set(out["checked"]["arms"]) == {"left", "right"}
    for t0, t1, links in out["spans"]:
        assert 0 <= t0 <= t1 <= sim["total_s"] + 0.05 and links
    assert "no longer the last" in call(lite, "POST", f"{P}/workflow/collisions", {"hash": "x", "phase": "seat_open"})["error"]
    assert "lid closed, lid open or seat open" in call(lite, "POST", f"{P}/workflow/collisions", {"hash": sim["hash"], "phase": "up"})["error"]
    assert call(lite, "GET", f"{P}/workflow")["sim"]["hash"] == sim["hash"]


def test_a_pulled_simulation_plays_from_the_projects_own_folder(lite):
    """A simulation keeps its program files relative to the project's folder, so one made on another computer (the lab's,
    pulled with the project) plays here; an older one with that computer's absolute paths is read under the project's
    folder here; a file that is nowhere refuses with the program named, instead of failing on the server."""
    from alix_studio_lite.server import workflow
    from alix_studio_lite.server.lite_units import LiteUnits

    units = LiteUnits(lite["app"].store.folder(PID), "commode_c")
    f = workflow._sim_file(units)
    kept = f.read_text(encoding="utf-8")
    sim = json.loads(kept)
    drawn = [a for a in sim["acts"]["left"] if a["kind"] == "program" and a.get("drawn")]
    assert drawn and all(not Path(a["file"]).is_absolute() for a in drawn)                 # relative to the project's folder
    assert all((Path(units.root) / a["file"]).is_file() for a in drawn)
    assert workflow.resolve_file(drawn[0]["file"], units.root) == Path(units.root) / drawn[0]["file"]
    try:
        for a in drawn:                                                                    # the lab's copy of this project
            a["file"] = f"/home/alai-labs/alix_studio_lite/Resources/Projects/{Path(units.root).name}/{a['file']}"
        f.write_text(json.dumps(sim), encoding="utf-8")
        fr = call(lite, "POST", f"{P}/workflow/frames", {"side": "left", "stage": 0})
        assert len(fr["times"]) > 10 and len(fr["links"]) > 20
        for a in drawn:                                                                    # a file that is nowhere
            a["file"] = f"/nowhere/{Path(a['file']).name}"
        f.write_text(json.dumps(sim), encoding="utf-8")
        r = call(lite, "POST", f"{P}/workflow/frames", {"side": "left", "stage": 0})
        assert r["code"] == "files" and "LEFT row 4, Program 71 (L_s2_a.txt) is not on this computer" in r["error"]
        assert "Simulation Mode" in r["hint"]
        j = wait(lite, call(lite, "POST", f"{P}/workflow/collisions", {"hash": sim["hash"], "phase": "lid_open"}))   # not cached yet
        assert j["state"] == "failed" and "is not on this computer" in j["error"], j
    finally:
        f.write_text(kept, encoding="utf-8")


def test_a_program_lite_did_not_send_is_drawn_from_its_file_found_by_name(lite):
    """The owner (16 Oct): the sequence must play in the simulation. A Program the control program sent (not
    Lite) is drawn from the file of the name the sequence gives it (V53's JSON), here the Trajectory Viewer's
    V6 package, and said so; a name found nowhere is said too."""
    left = [{"type": "pole", "mm": 150}, {"type": "hand", "values": [0, 0, 0, 0, 150, 1000]},
            {"type": "program", "id": 81, "name": "L_P01P02.txt", "transit_speed": 30, "dual_rule": "TOGETHER"},
            {"type": "program", "id": 82, "name": "L_NO_SUCH_FILE.txt", "transit_speed": 30, "dual_rule": "TOGETHER"}]
    call(lite, "PUT", f"{P}/workflow/left", {"steps": left})
    j = wait(lite, call(lite, "POST", f"{P}/workflow/simulate", {"mode": "left"}))
    assert j["state"] == "done", j
    acts = [a for a in j["result"]["acts"]["left"] if a["kind"] == "program"]
    assert acts[0]["drawn"] and acts[0]["by_name"] and acts[0]["file_name"] == "L_P01P02.txt" and acts[0]["lines"] > 100
    assert not acts[1]["drawn"]
    texts = " | ".join(f["text"] for f in j["result"]["findings"])
    assert "program 81: drawn from L_P01P02.txt (the Trajectory Viewer's" in texts and "found by its name; not compared" in texts
    assert "program 82 is not drawn (Lite has not sent this program; no file of its name (L_NO_SUCH_FILE.txt)" in texts
    fr = call(lite, "POST", f"{P}/workflow/frames", {"side": "left", "stage": 0, "hash": j["result"]["hash"]})
    assert len(fr["times"]) > 10                                   # the 3D has its motion


def test_a_file_found_by_name_is_compared_with_the_controllers_program():
    """A Program on a linked controller that Lite did not send: the file found by name is checked against the
    size the controller holds (the bytes the control program's upload makes of it); a controller's name cut
    to 31 characters is matched by its start."""
    vendor_paths.activate()
    from alix_studio_lite.server import library, workflow

    f = library.builtin_by_name("L_P01P02.txt")
    named = {"l_p01p02.txt": [dict(path=f["path"], name=f["name"], stage=f["stage"], phase=None, placement=None, region=None,
                                   source="the V6 package")]}
    size = workflow.proj_bytes(f["path"])
    assert size and size > Path(f["path"]).stat().st_size                 # CRLF, the header and the Folder line

    sim = workflow._ArmSim("left", {"pole_mm": 150, "hand": [0, 0, 0, 0, 150, 1000], "q_deg": [0] * 7}, [180] * 7, 50,
                           {}, None, workflow._md_reader(), [], named)
    same = sim._found(81, {"id": 81}, {"name": "81_L_P01P02.txt", "size": size})
    assert same["name"] == "L_P01P02.txt" and same["how"] == "its bytes make the size the controller holds"
    other = sim._found(81, {"id": 81}, {"name": "81_L_P01P02.txt", "size": size // 2})
    assert other["differs"] and "they may differ" in other["how"]
    cut = sim._found(81, {"id": 81}, {"name": "81_L_P01P0", "size": None})
    assert cut is None                                                     # short and not cut: no match by its start
    named["l_p01p02_with_a_very_long_name_for_it.txt"] = named["l_p01p02.txt"]
    held = "81_L_P01P02_with_a_very_long_name_for_it.txt"[:31]               # RealMan's API: 31 characters at most
    long = sim._found(81, {"id": 81}, {"name": held, "size": None})
    assert long is not None and long["differs"] is None


def test_a_program_sent_from_advanced_is_drawn_from_the_file_lite_kept(lite):
    """The lab, 21 Oct: Programs 20, 99 and 100 were sent from Advanced, whose files Lite keeps in its data folder, not in
    the project, so the simulation could not draw them and left the right arm out of the check for 48 s. The very file
    Lite sent is drawn while it holds the same bytes."""
    from alix_studio_lite.motion import track
    from alix_studio_lite.server import workflow
    from alix_studio_lite.server.lite_units import LiteUnits

    md = np.round(np.tile(np.array([[36.8, -60.6, -37.0, 116.0, -32.9, -52.7, 90.3]]), (120, 1)) * 1000).astype(np.int64)  # a hold
    path = lite["data"] / "advanced" / "right" / "20261021_225804_delay_12s.txt"
    path.parent.mkdir(parents=True, exist_ok=True)
    track.write_md(path, md)
    arm = lite["app"].robot.arm("right")
    arm.programs[100] = dict(name="delay_12s", lines=120, bytes=path.stat().st_size, sha256=track.sha256_file(path), stage=None,
                             first_row=md[0].tolist(), uploaded="2026-10-21 22:58", path=str(path))
    units = LiteUnits(lite["app"].store.folder(PID), "commode_c")
    try:
        known = workflow.programs_known(lite["app"], units, "right")[100]
        assert known["file"] == str(path) and known["lines"] == 120 and known["sent"]
        path.write_bytes(path.read_bytes() + b"{}\n")                       # other bytes since: not the program it sent
        assert workflow.programs_known(lite["app"], units, "right")[100]["file"] is None
    finally:
        arm.programs.pop(100, None)


def test_a_saved_sequence_is_the_file_and_loads_back(lite):
    """The lab, 22 Oct: S2's Save wrote an empty JSON file and Load said it could not be read. The sequence is a JSON
    file, and the page took it for an answer to read (its own refusals are JSON too) instead of the file's bytes: the
    server marks every file it sends (X-Lite-Raw), which the page keeps as bytes. A file saved empty before that is
    said to be empty."""
    steps = [{"type": "wait", "seconds": 1.5}, {"type": "pole", "mm": 120}]
    call(lite, "PUT", f"{P}/workflow/left", {"steps": steps})
    r = urllib.request.Request(lite["base"] + f"{P}/workflow/left/download", headers={"X-Lite-Token": lite["tok"]})
    with urllib.request.urlopen(r, timeout=60) as resp:
        assert resp.headers.get("X-Lite-Raw") == "1" and resp.headers.get("Content-Type") == "application/json"
        assert "left_workflow_sequence.json" in resp.headers.get("Content-Disposition", "")
        text = resp.read().decode()
    doc = json.loads(text)
    assert doc["side"] == "left" and len(doc["steps"]) == 2
    call(lite, "PUT", f"{P}/workflow/left", {"steps": []})
    out = call(lite, "POST", f"{P}/workflow/left/load", {"document": text})
    assert [(s["type"], s.get("seconds"), s.get("mm")) for s in out["left"]] == [("wait", 1.5, None), ("pole", None, 120.0)]
    empty = call(lite, "POST", f"{P}/workflow/left/load", {"document": "  "})
    assert "the file is empty" in empty["error"] and "save the sequence again" in empty["hint"]
    refused = call(lite, "POST", f"{P}/workflow/right/load", {"document": text})
    assert "error" in refused                                          # another arm's file
    call(lite, "PUT", f"{P}/workflow/right", {"steps": []})
    r = urllib.request.Request(lite["base"] + f"{P}/workflow/right/download", headers={"X-Lite-Token": lite["tok"]})
    with urllib.request.urlopen(r, timeout=60) as resp:                 # a refusal is not marked as a file
        assert resp.headers.get("X-Lite-Raw") is None and "empty" in json.loads(resp.read())["error"]


def test_save_always_states_each_programs_pole_and_hand_or_saves_nothing(lite):
    """The user, 16 Nov: SAVE always writes the form ALIX Studio Demo requires, every Program row with its own pole and
    hand. A Program Lite knows nothing of, with the sequence's own Pole and Hand steps right before it, is saved with
    them; with none, the page gets a refusal naming the row (not a file), and nothing is saved."""
    prog = {"type": "program", "id": 77, "name": "77_77_L_unknown", "speed": 100, "transit_speed": 30}
    hand = [1000, 1000, 1000, 1000, 0, 1000]

    def download():
        r = urllib.request.Request(lite["base"] + f"{P}/workflow/left/download", headers={"X-Lite-Token": lite["tok"]})
        with urllib.request.urlopen(r, timeout=60) as resp:
            return resp.headers.get("X-Lite-Raw"), json.loads(resp.read())

    try:
        call(lite, "PUT", f"{P}/workflow/left", {"steps": [{"type": "wait", "seconds": 1}, prog]})
        raw, got = download()
        assert raw is None and got["error"] == ("The LEFT sequence was not saved: no pole and hand known for row 2 (Program 77). "
                                                "A saved sequence states every Program's own pole and hand."), got
        assert "Set pole and hand" in got["hint"]
        call(lite, "PUT", f"{P}/workflow/left", {"steps": [{"type": "pole", "mm": 120}, {"type": "hand", "values": hand}, prog]})
        raw, doc = download()
        assert raw == "1" and [(s.get("pole_mm"), s.get("hand")) for s in doc["steps"] if s["type"] == "program"] == [(120.0, hand)]
    finally:
        call(lite, "PUT", f"{P}/workflow/left", {"steps": []})


def test_the_feed_is_recorded_only_when_ticked_and_run_lite_feed_off_turns_it_off():
    """The owner, 23 Oct: "for now we can put it on by default at 20ms, but we should have a way to disable it, either a
    flag similar to the --robot flag": run_lite --feed 20 (the default) | off. Since 26 Oct (the delay analysis: 0.6 s a
    runner call) a run records only when the page's box is ticked (record_feed true)."""
    import os
    import subprocess
    import sys
    from types import SimpleNamespace

    from alix_studio_lite.server.workflow import feed_wanted

    on, off = SimpleNamespace(feed_ms=20), SimpleNamespace(feed_ms=None)
    assert not feed_wanted(on, {}) and feed_wanted(on, {"record_feed": True}) and not feed_wanted(on, {"record_feed": False})
    assert not feed_wanted(off, {}) and not feed_wanted(off, {"record_feed": True})
    out = subprocess.run([sys.executable, "-m", "alix_studio_lite.server", "--help"], capture_output=True, text=True,
                         env=dict(os.environ, PYTHONPATH=str(vendor_paths.LITE_ROOT / "src")), timeout=120)
    assert out.returncode == 0 and "--feed {20,off}" in out.stdout, out.stdout + out.stderr


def test_after_a_lid_or_seat_task_each_arm_starts_the_next_stage_as_its_own_move_ends():
    """27 Oct: after a lid or seat task both arms' Programs started together, after the slower arm's pole and hand and
    MoveJ (the right's 150 to 50 mm after the seat gated the left's start by 1 to 2 s). Each arm now starts its part of
    the next stage as its own move to its next start ends: here in the simulation (the next stage's first act of each
    arm), as on the robot (run_real: together's ``before``)."""
    import numpy as np

    from alix_studio_lite.server import mechanism, workflow

    lid = {"type": "mechanism", "task": "lid_open"}
    grip, clean = [0, 0, 0, 0, 150, 1000], [1000, 1000, 1000, 1000, 0, 1000]
    ends = mechanism.Plan(mechanism.sequence_plan("lid_open")).targets("end")
    # the left's next Program: 10 mm of pole; the right's: 100 mm (150 to 50, as 56_R after the seat); both at their first points
    own = {"left": {80: {"stage": {"pole_mm": 150.0, "hand": grip}, "first_deg": None},
                    81: {"stage": {"pole_mm": 160.0, "hand": clean}, "first_deg": ends["left"]["arm_deg"]}},
           "right": {80: {"stage": {"pole_mm": 150.0, "hand": grip}, "first_deg": None},
                     54: {"stage": {"pole_mm": 50.0, "hand": grip}, "first_deg": ends["right"]["arm_deg"]}}}
    run = workflow.plan_for(numbered([prog(80), lid, prog(81)], [prog(80), lid, prog(54)]), "both", own=own)
    assert [sorted(st.get("then") or {}) for st in run["plan"]] == [[], ["left", "right"], []]
    md = np.zeros((1001, 7))
    progs = {i: dict(file="/f.txt", sent=True, lines=1001) for i in (80, 81, 54)}
    start = dict(pole_mm=150.0, hand=grip, q_deg=[0.0] * 7)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, {"/f.txt": md}.get, []) for s in ("left", "right")}
    stages, total = workflow.schedule(run, sims, 15)
    L, R = sims["left"].acts, sims["right"].acts
    then = {s: [a for a in acts if a["stage"] == 1 and a["t0"] >= stages[1]["t1_plan"] - 1e-6 and a["t1"] > a["t0"]]
            for s, acts in (("left", L), ("right", R))}
    for s in ("left", "right"):                       # its pole and hand, its errors read, its MoveJ to its first point
        assert [a["kind"] for a in then[s]] == ["pole_hand", "wait", "global"], then[s]
    assert then["right"][0]["t1"] - then["right"][0]["t0"] > then["left"][0]["t1"] - then["left"][0]["t0"] + 0.5     # 100 mm against 10
    first = {s: min(a["t0"] for a in acts if a["stage"] == 2) for s, acts in (("left", L), ("right", R))}
    call = workflow.ROBOT_TIMES["call_start_s"][1]
    assert first["left"] == pytest.approx(then["left"][-1]["t1"] + call, abs=1e-6)       # each as its own move ends ...
    assert first["right"] == pytest.approx(then["right"][-1]["t1"] + call, abs=1e-6)
    assert first["right"] - first["left"] > 0.5                                           # ... not together after the slower
    assert stages[1]["t1"] == pytest.approx(then["right"][-1]["t1"], abs=1e-6)            # the task's stage ends with the slower arm
    assert stages[2]["t0"] == pytest.approx(then["left"][-1]["t1"], abs=1e-6)             # the next starts with the faster
    assert total == pytest.approx(max(L[-1]["t1"], R[-1]["t1"]), abs=1e-3)


def test_the_simulation_plays_a_plans_two_arm_stretches_at_once():
    """27 Oct night: where the plan allows the two arms at once (mechanism.two_arm_leg) the simulation plays them so, as
    Real runs them when their clearance is clear: Open the lid's left lift once the right has looked and grasped (the
    owner's order since 29 Oct), its retreat to rest with the right's grasp and look; a note says which stretches."""
    import numpy as np

    from alix_studio_lite.server import mechanism, workflow

    lid, ins = {"type": "mechanism", "task": "lid_open"}, {"type": "inspect"}     # an INSPECT first: no start check (5 Nov)
    run = workflow.plan_for(numbered([ins, prog(80), lid, prog(81)], [ins, prog(80), lid, prog(54)]), "both")
    md = np.zeros((1001, 7))
    progs = {i: dict(file="/f.txt", sent=True, lines=1001) for i in (80, 81, 54)}
    start = dict(pole_mm=150.0, hand=[0, 0, 0, 0, 150, 1000], q_deg=[0.0] * 7)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, {"/f.txt": md}.get, []) for s in ("left", "right")}
    workflow.schedule(run, sims, 15)
    L, R = sims["left"].acts, sims["right"].acts
    plan = mechanism.Plan(mechanism.sequence_plan("lid_open"))
    look = next(a for a in R if a["kind"] == "global" and a["stage"] == 2 and "(50 %" in a["text"])   # the look: a MoveJ (5 Nov)
    lift = next(a for a in L if a["kind"] == "stream" and a["stage"] == 2 and "execute_path" in a["text"])
    grasp0 = next(a for a in R if a["kind"] == "hand" and a["stage"] == 2)
    assert grasp0["t0"] >= look["t1"] - 1e-6                                    # the right's grasp after its look (29 Oct)
    assert lift["t0"] == pytest.approx(grasp0["t1"], abs=1e-6)                   # the lift once its fingers are closed
    retreat = next(a for a in L if a["kind"] == "stream" and a["stage"] == 2 and "move_to_rest" in a["text"])
    grasp = next(a for a in R if a["kind"] == "hand" and a["stage"] == 2 and a["t0"] >= retreat["t0"] - 1e-6)
    assert grasp["t0"] == pytest.approx(retreat["t0"], abs=1e-6)                # the second: the right's grasp with the left's retreat
    looks = [a for a in R if a["kind"] == "stream" and a["stage"] == 2 and "move_to_inspect" in a["text"]]
    assert looks[-1]["t0"] == pytest.approx(grasp["t1"], abs=1e-6)                 # the right's look right after its grasp
    check_open = next(a for a in R if a["kind"] == "check" and a["expect"] == "lid_open")
    assert check_open["t0"] == pytest.approx(max(retreat["t1"], looks[-1]["t1"]), abs=1e-6)   # the stretch ends with the later arm
    notes = [f for f in sims["right"].findings if f["level"] == "note" and "two arms move at once in 2 stretch" in f["text"]]
    assert len(notes) == 1 and "LEFT move_to_rest || RIGHT hand_grasp + move_to_inspect" in notes[0]["text"]
    # the plan's time as the simulation gives it is shorter by the moves run alongside
    serial = sum(e.seconds for e in plan.entries if e.kind == "arm")
    played = [a for a in L + R if a["kind"] == "stream" and a["stage"] == 2 and a["t1"] > a["t0"]]
    assert max(a["t1"] for a in played) - min(a["t0"] for a in played) < serial + 20   # (the hands and checks between: a loose bound)


def test_a_task_whose_end_state_the_sequence_already_made_is_not_run():
    """28 Oct: the sequence's own order stands in for the check at a task's start both ways. A state it made is not asked
    for (27 Oct); a task whose end state the last lid or seat task before it already made is not run: TASK 4 CLOSE SEAT
    ONLY after TASK 3, which runs Open the lid alone, finds the seat down. Nothing moves for it, its stage says so, and
    its ``then`` still takes each arm to its next start; the simulation gives it no time. TASK 15's Close the seat then
    Close the lid after Open the seat both run. A plan's final rest is not drawn when the arm's next start follows."""
    import numpy as np

    from alix_studio_lite.server import mechanism, workflow

    lid = {"type": "mechanism", "task": "lid_open"}
    seat = {"type": "mechanism", "task": "seat_open"}
    sc = {"type": "mechanism", "task": "seat_close"}
    lc = {"type": "mechanism", "task": "lid_close"}
    run = workflow.plan_for(numbered([prog(80), lid, sc, prog(81), seat, sc, lc], [prog(80), lid, sc, prog(54), seat, sc, lc]), "both")
    plan = run["plan"]
    assert [(st["kind"], st.get("task"), st.get("held")) for st in plan] == [
        ("parallel", None, None), ("mechanism", "lid_open", None), ("mechanism", "seat_close", "lid_open"), ("parallel", None, None),
        ("mechanism", "seat_open", None), ("mechanism", "seat_close", None), ("mechanism", "lid_close", None)]
    assert plan[2]["title"] == "Close the seat" and workflow.then_title(plan[2]).startswith(
        "Close the seat (not run: the lid is open and the seat down already), then LEFT to Program 81's start")
    assert "clear" not in plan[2] and plan[1].get("clear") and workflow.plan_shape(plan)[2]["held"] == "lid_open"
    assert workflow.plan_shape(plan)[2] != workflow.plan_shape(workflow.plan_for(numbered([prog(80), seat, sc, prog(81)], [prog(80), seat, sc, prog(54)]), "both")["plan"])[2]
    grip, clean = [0, 0, 0, 0, 150, 1000], [1000, 1000, 1000, 1000, 0, 1000]
    ends = mechanism.Plan(mechanism.sequence_plan("lid_open")).targets("end")
    own = {"left": {80: {"stage": {"pole_mm": 150.0, "hand": grip}, "first_deg": None}, 81: {"stage": {"pole_mm": 160.0, "hand": clean}, "first_deg": ends["left"]["arm_deg"]}},
           "right": {80: {"stage": {"pole_mm": 150.0, "hand": grip}, "first_deg": None}, 54: {"stage": {"pole_mm": 50.0, "hand": grip}, "first_deg": ends["right"]["arm_deg"]}}}
    run = workflow.plan_for(numbered([prog(80), lid, sc, prog(81)], [prog(80), lid, sc, prog(54)]), "both", own=own)
    assert [sorted(st.get("then") or {}) for st in run["plan"]] == [[], [], ["left", "right"], []]
    md = np.zeros((1001, 7))
    progs = {i: dict(file="/f.txt", sent=True, lines=1001) for i in (80, 81, 54)}
    start = dict(pole_mm=150.0, hand=grip, q_deg=[0.0] * 7)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, {"/f.txt": md}.get, []) for s in ("left", "right")}
    stages, _total = workflow.schedule(run, sims, 15)
    L, R = sims["left"].acts, sims["right"].acts
    held = [a for a in L + R if a["stage"] == 2 and "not run" in a["text"]]
    assert len(held) == 1 and "not run, the sequence's own order says the lid is open and the seat down already" in held[0]["text"]
    assert stages[2]["t1_plan"] == pytest.approx(stages[2]["t0"], abs=1e-6) and stages[2]["title"].startswith("Close the seat (not run")
    assert held[0]["phase"] == "lid_open" and held[0]["t1"] == held[0]["t0"] and stages[2]["t1"] > stages[2]["t0"]   # its then: each arm to its next start
    kinds = {a["kind"] for a in L + R if a["stage"] == 2 and a["t1"] > a["t0"]}        # ... (its pole and hand, its errors read, its
    assert {"pole_hand", "global"} <= kinds <= {"pole_hand", "global", "wait"}, kinds      # MoveJ) and nothing of the plan's
    assert any("move_to_rest" in a["text"] for a in R if a["stage"] == 1 and a["kind"] == "stream")   # another task next: Open the lid's rest drawn
    run = workflow.plan_for(numbered([prog(80), lid, prog(81)], [prog(80), lid, prog(54)]), "both", own=own)   # a Program next: its then
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, {"/f.txt": md}.get, []) for s in ("left", "right")}
    workflow.schedule(run, sims, 15)
    L, R = sims["left"].acts, sims["right"].acts
    streams = [a for a in R if a["stage"] == 1 and a["kind"] == "stream"]
    assert streams and "move_to_inspect" in streams[-1]["text"] and not any("move_to_rest" in a["text"] for a in streams)   # the right's last rest not drawn
    assert any("move_to_rest" in a["text"] for a in L if a["stage"] == 1 and a["kind"] == "stream")                # the left's is
    run = workflow.plan_for(numbered([prog(80), lid, {"type": "wait", "seconds": 1.0}], [prog(80), lid, {"type": "wait", "seconds": 1.0}]), "both", own=own)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, {"/f.txt": md}.get, []) for s in ("left", "right")}
    workflow.schedule(run, sims, 15)
    assert any("move_to_rest" in a["text"] for a in sims["right"].acts if a["stage"] == 1 and a["kind"] == "stream")   # no next start: rest drawn


def test_programs_that_start_together_begin_to_play_at_the_same_moment():
    """The user, 5 Nov: "tasks that are required to start together, forced to start together, no latency". A Program
    marked ``together`` pairs with the other arm's marked Program between the same meeting points: the arm there first
    holds for the other, then both start, the one whose controller reads its file sooner later by the difference, so
    both begin to play at the same moment as a rule. Unpaired marks are refused before anything moves."""
    from alix_studio_lite.server import flow, workflow

    md = {"/a.txt": np.zeros((1001, 7)), "/b.txt": np.zeros((3001, 7))}
    progs = {"left": {80: dict(file="/a.txt", sent=True, lines=1001)}, "right": {81: dict(file="/b.txt", sent=True, lines=3001)}}
    left = workflow.check_steps([{"type": "wait", "seconds": 1.5}, dict(prog(80), together=True)], "left")
    right = workflow.check_steps([dict(prog(81), together=True)], "right")
    assert left[1]["together"] is True and right[0]["together"] is True                   # kept with the row
    run = workflow.plan_for(workflow._numbered({"left": left, "right": right}), "both")
    assert run["counts"]["together"] == 1
    start = dict(pole_mm=200.0, hand=[1000] * 6, q_deg=[0.0] * 7)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs[s], None, md.get, []) for s in ("left", "right")}
    workflow.schedule(run, sims, 15)
    L, R = sims["left"].acts, sims["right"].acts
    pl, pr = (next(a for a in acts if a["kind"] == "program") for acts in (L, R))
    hold = next(a for a in R if a.get("together"))
    assert hold["t1"] - hold["t0"] > 1.5 and "together with the LEFT arm's Program 80 (its row 2)" in hold["text"]
    assert pl["traj_t0"] == pytest.approx(pr["traj_t0"], abs=1e-3)                       # both play from the same moment
    assert pl["t0"] - pr["t0"] == pytest.approx(2000 * workflow.TOGETHER_LOAD, abs=1e-3)   # the shorter file started later
    assert workflow.together_delays({"left": 0.3, "right": 0.75}) == {"left": 0.45, "right": 0.0}

    with pytest.raises(flow.PlanError, match="LEFT row 2 starts together with the RIGHT arm, but the RIGHT arm has no Program"):
        flow.build(*workflow._numbered({"left": left, "right": workflow.check_steps([prog(81)], "right")}).values())
    apart = workflow.check_steps([prog(81), {"type": "meet"}, dict(prog(82), together=True)], "right")
    with pytest.raises(flow.PlanError, match="between the same Meets and lid or seat tasks"):
        flow.build(*workflow._numbered({"left": workflow.check_steps([dict(prog(80), together=True), {"type": "meet"}], "left"),
                                        "right": apart}).values())
    alone = workflow.plan_for(workflow._numbered({"left": left, "right": right}), "left")
    assert "its 1 Program(s) marked to start together start on their own" in " ".join(alone["said"])
    shape = workflow.plan_shape(run["plan"])
    assert ["together", 2, 1] in shape[0]["left"] and ["together", 1, 2] in shape[0]["right"]    # a changed mark: simulated again


def test_a_hold_before_a_start_together_is_not_its_programs_time():
    """runner v14 says a Program's step START before its last line (where an arm holds for the other at a start
    together): the watch takes the hold out of the Program's time, so a long hold never reads as a Program run past
    STOP_PROGRAM_OVER."""
    from alix_studio_lite.server import workflow

    step = {"type": "program", "id": 1, "_row": 5, "_t": dict(kind="program", drawn=True, play_s=0.2, lines=41,
                                                              transit=(0, 0, 0), times=(0.2, 0.4, 0.8))}
    stopped, said = [], []
    on_line, close = workflow._watch(None, "left", [step], stopped.append, said.append)
    try:
        on_line("WORKFLOW STEP START 1/1: PROGRAM")
        time.sleep(0.9)                                       # held for the other arm (its limit: ~1.2 s from START)
        on_line.held(0.9)
        time.sleep(0.6)                                       # 1.5 s from START: past the limit, unless the hold is taken out
        on_line("WORKFLOW STEP COMPLETE 1/1: PROGRAM")
    finally:
        close()
    assert not stopped and not said


def test_the_start_look_decides_how_the_run_begins():
    """The user, 5 Nov: a look at the commode before the sequence; a seat that is up means the lid is up, a closed lid
    means the seat is down, so a lid found open is closed by Close the lid alone (it brings the seat down with it)."""
    from alix_studio_lite.server import mechanism as m

    assert m.start_look("lid_open", True)[0] == "run"
    what, why = m.start_look("lid_open", False)
    assert what == "close_lid" and "Close the lid first (it brings the seat down with it)" in why
    assert not m.start_look_needs_seat("lid_open", False) and not m.start_look_needs_seat("lid_close", False)
    assert m.start_look("lid_close", False)[0] == "run"                          # open, the seat up or down: it closes both
    assert m.start_look("lid_close", True, moves_before=False)[0] == "hold"      # found closed, nothing before it: left so
    assert m.start_look("lid_close", True, moves_before=True)[0] == "stop"       # its rows before it were taught lid open
    assert m.start_look_needs_seat("seat_open", False) and not m.start_look_needs_seat("seat_open", True)
    assert m.start_look("seat_open", False, seat_closed=True)[0] == "run"
    assert m.start_look("seat_open", True)[0] == "stop"                          # it needs the lid open
    assert m.start_look("seat_close", False, seat_closed=False)[0] == "run"
    assert m.start_look("seat_close", False, seat_closed=True, moves_before=False)[0] == "hold"
    assert m.start_look("lid_open", None) == ("stop", "the camera could not judge whether the lid is closed")
    assert m.start_look("seat_open", False, seat_closed=None)[0] == "stop"


def test_an_inspect_row_and_the_first_task_of_a_run_checking_its_start():
    """The user, 5 Nov. The lab's 18:24 run of Close the lid alone had its "is the lid open?" not asked (the sequence's
    order, 27 Oct, with nothing before it to say it): the run's first lid or seat task now asks its start checks unless
    an INSPECT before it saw the commode (its plan's order: the right arm's look, the camera, then the left arm); the
    tasks after it keep the order. An INSPECT row (both arms) is a stage of its own: the right arm's MoveJ to the next
    task's inspection pose (or the one it names), its decision worked out for that task."""
    from alix_studio_lite.server import flow, mechanism, workflow

    lc, lo, ins = {"type": "mechanism", "task": "lid_close"}, {"type": "mechanism", "task": "lid_open"}, {"type": "inspect"}
    alone = workflow.plan_for(numbered([lc], [lc]), "both")
    assert workflow.asks_start(alone, 0)
    two = workflow.plan_for(numbered([lo, lc], [lo, lc]), "both")
    assert workflow.asks_start(two, 0) and not workflow.asks_start(two, 1)
    cleaned = workflow.plan_for(numbered([ins, prog(1), lo, ins, lc], [ins, prog(2), lo, ins, lc]), "both")
    kinds = [st["kind"] for st in cleaned["plan"]]
    assert kinds == ["inspect", "parallel", "mechanism", "inspect", "mechanism"] and cleaned["counts"]["inspects"] == 2
    first, second = cleaned["plan"][0], cleaned["plan"][3]
    assert first["task"] == "lid_open" and first["pose"] == "inspection_pose_4" and first["moves_before"] and first["expect"] == "lid_closed"
    assert second["task"] == "lid_close" and second["pose"] == "inspection_pose_1" and not second["moves_before"]
    assert len(first["deg"]) == 7 and not workflow.asks_start(cleaned, 2) and not workflow.asks_start(cleaned, 4)
    assert workflow.returns(first) and not workflow.returns(second)          # back to its start pose unless its task follows
    named = workflow.plan_for(numbered([{"type": "inspect", "pose": "inspection_pose_1"}, lo], [ins, lo]), "both")
    assert named["plan"][0]["pose"] == "inspection_pose_1"                                # the row's own pose
    with pytest.raises(workflow.UserError, match="INSPECT looks from one of ALIX's inspection poses"):
        workflow.check_steps([{"type": "inspect", "pose": "pose_9"}], "left")
    with pytest.raises(flow.PlanError, match="INSPECTs"):                                  # on both arms, in the same order
        flow.build(*numbered([ins, lo], [lo]).values())
    with pytest.raises(workflow.UserError, match="an INSPECT, which uses both arms"):
        workflow.plan_for(numbered([ins, prog(1)], [prog(2)]), "left")
    dual = workflow.plan_for(numbered([ins, prog(1), lo], [ins, prog(2), lo]), "both", {"scope": "dual", "stage": 2})
    assert workflow.asks_start(dual, 0)                                                  # a lid or seat task run on its own
    # the simulation: the INSPECT's MoveJ at 50 %, the left still; a task with Programs before it and no INSPECT is said
    md = {"/f.txt": np.zeros((1001, 7))}
    progs = {i: dict(file="/f.txt", sent=True, lines=1001) for i in (1, 2)}
    start = dict(pole_mm=150.0, hand=[0, 0, 0, 0, 150, 1000], q_deg=[0.0] * 7)
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, md.get, []) for s in ("left", "right")}
    workflow.schedule(cleaned, sims, 15)
    R = sims["right"].acts
    move = next(a for a in R if a["stage"] == 0 and a["kind"] == "global")
    assert "MoveJ to Inspection pose 4 (50 %)" in move["text"] and move["q1"] == pytest.approx(first["deg"], abs=1e-3)
    assert move["t1"] - move["t0"] == pytest.approx(workflow.movej_s([0.0] * 7, first["deg"], mechanism.INSPECT_PCT,
                                                                      [180] * 2 + [225] * 5), rel=0.2)
    assert any(a["kind"] == "check" and a["stage"] == 0 for a in R)
    assert "Still while the RIGHT arm inspects the commode" in sims["left"].acts[0]["text"]
    blind = workflow.plan_for(numbered([prog(1), lo], [prog(2), lo]), "both")
    sims = {s: workflow._ArmSim(s, start, [180] * 2 + [225] * 5, 15, progs, None, md.get, []) for s in ("left", "right")}
    workflow.schedule(blind, sims, 15)
    assert any("with the commode not seen: put an INSPECT before them" in f["text"] for f in sims["right"].findings)


# The lab, 24 Nov 2026 (19:09:00 and 21:06:22): "RIGHT row 14 (MOVEJ R_HME_POS) ran past the most it takes (0.1 s) by
# 15%", both arms stopped at the sequence's last rows. The controllers' Programs 61-65 were sent from another computer,
# so this one had no file of them: not drawn, the arm's pose not known after them, and the MoveJ back to the point the
# arm had stood on at row 2 was timed as "already there". The arm stood 11.6 deg from it and moved for about 1 s.
_HOME_24_NOV = [-2.52, -94.79, 1.42, 94.20, 0.04, 84.54, 6.18]              # R_HME_POS, as the feed gave it
_END_65_24_NOV = [3.35, -106.37, -1.85, 94.98, -1.59, 86.67, 10.29]         # where Program 65 left the right arm
_RATING = [180, 180, 225, 225, 225, 225, 225]


def _home_after_a_program_not_drawn():
    """The right arm at R_HME_POS, a Program Lite has no file of, then the MoveJ back to R_HME_POS: that last step,
    timed by the simulation as the run's steps are (_times_now)."""
    from alix_studio_lite.server import workflow

    pts = {"points": {"R_HME_POS": list(_HOME_24_NOV)}}
    sim = workflow._ArmSim("right", dict(pole_mm=150.0, hand=[1000] * 6, q_deg=list(_HOME_24_NOV)), _RATING, 60, {}, pts,
                           lambda _p: None, [])
    steps = [{"type": "program", "id": 65, "transit_speed": 30, "_row": 12},
             {"type": "pole", "mm": 150.0, "_row": 13},
             {"type": "global", "name": "R_HME_POS", "move": "movej", "speed": 20, "wait_s": 0.0, "_row": 14}]
    sim.run(steps, 0.0, 0)
    return steps, pts


def test_a_move_from_a_pose_not_known_is_not_held_to_an_already_there_time():
    """After a Program that is not drawn the timing does not know where the arm is: a MoveJ from there has no time the
    run can hold it to, however near the point the arm was last known. It is said, not stopped."""
    from alix_studio_lite.server import workflow

    steps, _ = _home_after_a_program_not_drawn()
    move = steps[-1]
    assert move["_t"]["known"] is False                       # where the arm is before it: not known
    assert steps[1]["_t"]["known"] is False and steps[0]["_t"]["known"] is True
    stopped, said = [], []
    on_line, close = workflow._watch(None, "right", steps, stopped.append, said.append)
    try:
        on_line("WORKFLOW STEP START 3/3: GLOBAL")
        time.sleep(0.6)                                       # the lab's move took about 1 s; the old limit was 0.32 s
        on_line("WORKFLOW STEP COMPLETE 3/3: GLOBAL")
    finally:
        close()
    assert not stopped
    assert len(said) == 1 and "RIGHT row 14 (MOVEJ R_HME_POS)" in said[0] and "not timed" in said[0]
    assert "where the arm stood before it was not known" in said[0]


def test_a_move_from_a_pose_not_known_is_timed_from_the_arm_as_it_stands():
    """On the robot Lite reads the arm's joints before such a move (its clear step, the arm at rest) and times the MoveJ
    from them, by the same law as every MoveJ: the lab's move, 0.97 to 1.27 s."""
    from alix_studio_lite.server import workflow

    steps, pts = _home_after_a_program_not_drawn()
    got = workflow.time_from_the_arm(steps[2:], list(_END_65_24_NOV), pts, 60, _RATING)
    t = steps[2]["_t"]
    assert got["row"] == 14 and got["name"] == "R_HME_POS" and got["gap_deg"] == pytest.approx(11.58, abs=0.01)
    assert t["known"] is True
    assert tuple(t["move_times"]) == pytest.approx((0.97, 1.14, 1.27), abs=0.01) and tuple(got["times"]) == tuple(t["move_times"])
    assert tuple(t["times"]) == tuple(t["move_times"])        # no wait at the point


def test_a_move_timed_from_the_arm_is_held_to_that_time():
    """Read at the point itself, the arm is already there: the move is held to that again (a stop past it)."""
    from alix_studio_lite.server import workflow

    steps, pts = _home_after_a_program_not_drawn()
    got = workflow.time_from_the_arm(steps[2:], list(_HOME_24_NOV), pts, 60, _RATING)
    assert got["gap_deg"] < 0.2 and tuple(steps[2]["_t"]["move_times"]) == workflow.ROBOT_TIMES["global_there_s"]
    stopped, said = [], []
    on_line, close = workflow._watch(None, "right", steps, stopped.append, said.append)
    try:
        on_line("WORKFLOW STEP START 3/3: GLOBAL")
        time.sleep(0.6)
        on_line("WORKFLOW STEP COMPLETE 3/3: GLOBAL")
    finally:
        close()
    assert stopped and "RIGHT row 14 (MOVEJ R_HME_POS) ran past the most it takes" in stopped[0]


def test_only_a_move_from_a_pose_not_known_is_timed_from_the_arm():
    """Nothing else is touched: a move whose start the timing knows keeps its time; joints that could not be read
    leave the move not timed; a wait at the point stays in the step's time; a Program first in the call is left alone."""
    from alix_studio_lite.server import workflow

    steps, pts = _home_after_a_program_not_drawn()
    assert workflow.time_from_the_arm(steps[2:], None, pts, 60, _RATING) is None and steps[2]["_t"]["known"] is False
    assert workflow.time_from_the_arm(steps[2:], [0.0] * 3, pts, 60, _RATING) is None            # not an arm's seven joints
    assert workflow.time_from_the_arm(steps[2:], list(_END_65_24_NOV), None, 60, _RATING) is None   # its points not read
    assert workflow.time_from_the_arm(steps[:1], list(_END_65_24_NOV), pts, 60, _RATING) is None    # a Program first
    known = {"type": "global", "name": "R_HME_POS", "move": "movej", "speed": 20, "wait_s": 0.0, "_row": 2,
             "_t": dict(kind="global", known=True, drawn=True, times=(0.4, 0.5, 0.6), move_times=(0.4, 0.5, 0.6))}
    assert workflow.time_from_the_arm([known], list(_END_65_24_NOV), pts, 60, _RATING) is None
    assert known["_t"]["move_times"] == (0.4, 0.5, 0.6)
    held = dict(steps[2], wait_s=2.0, _t=dict(steps[2]["_t"]))
    got = workflow.time_from_the_arm([{"type": "pole", "mm": 150.0, "_row": 13}, held], list(_END_65_24_NOV), pts, 60, _RATING)
    assert got["row"] == 14 and tuple(held["_t"]["times"]) == pytest.approx((2.97, 3.14, 3.27), abs=0.01)
    assert tuple(held["_t"]["move_times"]) == pytest.approx((0.97, 1.14, 1.27), abs=0.01)
