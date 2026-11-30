"""The whole run in simulation (sim/course_sim.py): the real mission and the real terrain-agility
state machine against a simulated room. Skipped where numpy or terrain-agility is missing."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
pytest.importorskip("numpy")
try:
    from sim.course_sim import CourseSim, SimOptions
except ImportError as exc:                              # terrain-agility not beside this folder
    pytest.skip(f"course simulator not importable: {exc}", allow_module_level=True)

from nav.config import DemoConfig  # noqa: E402

ORDER = ["start", "heard", "line_set", "refix", "arrived", "saved"]
CARTON = {"name": "carton", "depth": 0.348, "width": 0.455}


def test_one_run_goes_through_every_stage_in_order():
    res = CourseSim(DemoConfig(), SimOptions(seed=1)).run()
    names = [n for _, n in res["events"]]
    at = [names.index(n) for n in ORDER]
    assert at == sorted(at), names
    assert res["reached"] and res["throws"] >= 3
    # since 2026-11-27 the first stretch is open floor: nothing to walk around
    assert res["walk_arounds"] == 0


def test_something_in_the_way_on_the_first_stretch_is_walked_around():
    """Not in the demo (open floor), but terrain agility walks round anything left there: a carton
    laid on the line, which navigation knows nothing about."""
    results = [CourseSim(DemoConfig(), SimOptions(seed=k, obstacles=[dict(CARTON, near=0.9)])).run() for k in range(8)]
    assert all(r["reached"] for r in results), results
    # a listening stop can turn the line past the carton, so not every run needs to go round it
    assert sum(r["walk_arounds"] >= 1 for r in results) >= 6, results
    assert min(r["clear_tall"] for r in results) > 0.12                 # never touched the carton


def test_it_ends_in_front_of_the_cover_in_nearly_every_room():
    results = [CourseSim(DemoConfig(), SimOptions(seed=k)).run() for k in range(30)]
    reached = sum(r["reached"] for r in results)
    assert reached >= 29, [(k, r["state"], r["reason"], r["x"], r["y"]) for k, r in enumerate(results) if not r["reached"]]
    assert max(abs(r["y"]) for r in results if r["reached"]) < 0.6       # inside a 1.2 m cover
    assert all(r["walk_arounds"] == 0 for r in results)                 # open floor to the gauntlet


def test_it_finds_the_survivor_wherever_they_are():
    """The room's survivor moved nearer and farther: navigation is not told (it never reads the
    course's cover_near), and still ends in front of the cover by sound and sight."""
    for cover_near in (3.6, 7.0):
        cfg = DemoConfig()
        cfg.course.cover_near, cfg.course.length = cover_near, cover_near - 0.4
        if cover_near < 5.0:        # the (simulated) team ends the throws before Pupper reaches the cover
            cfg.course.throw_from, cfg.course.throw_to = 2.2, 2.9
        results = [CourseSim(cfg, SimOptions(seed=k)).run() for k in range(6)]
        assert sum(r["reached"] for r in results) >= 5, (cover_near, [(r["state"], r["reason"], r["x"]) for r in results])


def test_without_the_phrase_it_still_stops_at_the_cover():
    sim = CourseSim(DemoConfig(), SimOptions(seed=3, says_phrase=False))
    res = sim.run(max_time=420.0)
    c = sim.cfg.course
    assert res["state"] == "ARRIVE" and c.cover_near - 1.1 < res["x"] < c.cover_near and res["clear_cover"] > 0.1
    names = [n for _, n in res["events"]]
    assert names.count("arrived") >= 2 and "hold" in names and "saved" not in names
    sim.command("phrase")                               # the operator's button
    for _ in range(40):
        sim.step()
    assert sim.mission.state == "RESCUE"


def test_without_the_second_call_it_keeps_its_first_line():
    res = CourseSim(DemoConfig(), SimOptions(seed=4, second_call=False, keeps_calling=False)).run()
    names = [n for _, n in res["events"]]
    assert "refix_timeout" in names and res["state"] == "RESCUE"


def test_dodging_is_armed_only_in_the_gauntlet_and_terrain_never_steers_there():
    sim = CourseSim(DemoConfig(), SimOptions(seed=5))
    sim.step(); sim.command("motion_on"); sim.command("start!")
    seen = set()
    while sim.t < 400 and sim.mission.state != "RESCUE":
        sim.step()
        seen.add((sim.mission.state, sim.board.wanted["arm_dodge"], sim.board.wanted["terrain_mode"]))
        if sim.mission.state == "ZONE2" and not sim.mission.blocked_avoiding:
            assert sim.board.mux_source != "/terrain_cmd_vel"
    armed_in = {s for s, armed, _ in seen if armed}
    assert armed_in <= {"ZONE2", "ARRIVE"} and "ZONE2" in armed_in
    assert {m for s, _, m in seen if s == "ZONE1"} == {"report"}           # straight at the voice: open floor
    assert {m for s, _, m in seen if s == "SEEK"} == {"off"}


def test_a_tap_on_the_joystick_pauses_and_the_run_carries_on():
    sim = CourseSim(DemoConfig(), SimOptions(seed=6, throws=False))
    sim.step(); sim.command("motion_on"); sim.command("start!")
    while sim.mission.state != "ZONE2" and sim.t < 300:
        sim.step()
    sim.command("nudge:0,0.3")
    states = set()
    for _ in range(80):
        sim.step(); states.add(sim.mission.state)
    assert "PAUSED" in states and sim.mission.state == "ZONE2"
    res = sim.run(max_time=400.0, start="resume")
    assert res["state"] == "RESCUE"


def test_snapshot_is_what_mission_control_draws():
    import json
    sim = CourseSim(DemoConfig(), SimOptions(seed=7))
    sim.step(); sim.command("motion_on"); sim.command("start!")
    for _ in range(600):
        sim.step()
    snap = json.loads(json.dumps(sim.snapshot()))
    for key in ("mode", "nav", "course", "sound", "keyword", "terrain", "dodge", "mux", "events", "truth", "limits", "alive", "said"):
        assert key in snap, key
    assert snap["nav"]["cue"]["text"] and snap["limits"]["require"]
