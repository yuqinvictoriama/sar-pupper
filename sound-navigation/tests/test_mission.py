"""The mission logic, off the robot: angles, the position estimate, line following, and every
state of nav/mission.py driven with hand-made inputs. No ROS, no numpy."""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from nav import events as EV  # noqa: E402
from nav import mission as M  # noqa: E402
from nav.config import DemoConfig, apply, load_config  # noqa: E402
from nav.heading import FixCollector, circular_median, diff, wrap  # noqa: E402
from nav.reckon import Reckoner  # noqa: E402
from nav.steer import line_command  # noqa: E402

D = math.radians
ALIVE = {"imu": True, "walking": True, "sound": True, "keyword": True, "terrain": True, "dodge": True, "voice": True}


# ------------------------------------------------------------------ angles
def test_angles_wrap():
    assert abs(diff(D(179), D(-179)) - D(-2)) < 1e-9
    assert abs(wrap(D(540)) - D(180)) < 1e-9


def test_median_ignores_an_echo():
    assert abs(circular_median([D(10), D(12), D(95)]) - D(12)) < 1e-9
    assert abs(circular_median([D(178), D(-179), D(-177)]) - D(-179)) < 1e-9


def test_a_fix_needs_bearings_that_agree():
    c = FixCollector(3, D(8), 14.0)
    c.add(0.0, D(20)); c.add(1.0, D(80))
    assert c.fix(1.0) is None
    c.add(2.0, D(23)); c.add(3.0, D(18))
    f = c.fix(3.0)
    assert f.count == 3 and f.rejected == 1 and abs(f.heading - D(20.33)) < D(0.1)
    assert c.fix(20.0) is None                      # old bearings are forgotten


def test_two_bearings_that_disagree_never_average():
    c = FixCollector(1, D(8), 14.0)
    c.add(0.0, D(0)); c.add(0.5, D(40))
    assert abs(c.best(1.0, prior=D(3)).heading - D(0)) < 1e-9       # the one nearer where the voice should be
    assert abs(c.best(1.0, prior=D(35)).heading - D(40)) < 1e-9


# ------------------------------------------------------------------ where Pupper is
def walk(r, seconds, cmd, yaw=0.0, t0=0.0):
    n = int(round(seconds * 20))
    for k in range(n + 1):
        r.update(t0 + 0.05 * k, cmd, yaw)
    return t0 + seconds


def test_reckoning_a_straight_walk():
    r = Reckoner(lag_s=0.0)
    r.update(0.0, None, 0.0)
    r.set_line(0.0, 0.0)
    walk(r, 4.0, (0.25, 0.0, 0.0))
    assert abs(r.s - 1.0) < 0.02 and abs(r.d) < 1e-6


def test_reckoning_uses_the_speed_factor_and_the_yaw():
    r = Reckoner(forward_factor=0.8, lag_s=0.0)
    r.update(0.0, None, D(90))
    r.set_line(D(90), 0.0)
    walk(r, 4.0, (0.25, 0.0, 0.0), yaw=D(90))
    assert abs(r.s - 0.8) < 0.02


def test_a_sideways_dodge_shows_as_offset_and_a_backward_one_as_lost_distance():
    r = Reckoner(lag_s=0.0)
    r.update(0.0, None, 0.0)
    r.set_line(0.0, 2.0)
    t = walk(r, 0.8, (0.0, 0.5, 0.0))
    assert abs(r.d - 0.4) < 0.03 and abs(r.s - 2.0) < 1e-6
    walk(r, 0.5, (-0.8, 0.0, 0.0), t0=t)
    assert abs(r.s - 1.6) < 0.05


def test_a_redrawn_line_keeps_the_distance():
    r = Reckoner(lag_s=0.0)
    r.update(0.0, None, 0.0)
    r.set_line(0.0, 0.0)
    walk(r, 1.0, (0.25, 0.0, 0.0))
    r.set_s(0.24)
    assert abs(r.s - 0.24) < 1e-9
    r.y += 0.3                                      # pushed off the line
    assert abs(r.d - 0.3) < 1e-9
    r.set_line(D(-5))
    assert abs(r.s - 0.24) < 1e-9 and abs(r.d) < 1e-9
    x, y, yaw = r.course_pose()
    assert abs(y - 0.3) < 1e-9 and abs(r.course_line()["heading"] - D(-5)) < 1e-9


# ------------------------------------------------------------------ line following
def test_steering_goes_back_to_the_line():
    w = DemoConfig().walk
    assert line_command(0.0, 0.0, 0.25, w) == (0.25, 0.0, 0.0)
    vx, vy, wz = line_command(0.3, 0.0, 0.25, w)    # left of the line: turn right
    assert wz < 0 and vy == 0.0 and 0.1 <= vx <= 0.25
    vx, _, wz = line_command(0.0, D(60), 0.25, w)   # facing well left: turn on the spot, to the right
    assert vx == 0.0 and wz == -w.max_yaw_rate
    _, _, wz = line_command(5.0, 0.0, 0.25, w)      # far off: never more than 25 degrees off the line
    assert abs(wz) <= w.max_yaw_rate


# ------------------------------------------------------------------ config and words
def test_config_refuses_names_it_does_not_know():
    with pytest.raises(KeyError):
        apply(DemoConfig(), {"course": {"lenght": 6.0}})
    with pytest.raises(KeyError):
        apply(DemoConfig(), {"corse": {}})
    assert apply(DemoConfig(), {"walk": {"cruise": "0.3"}}).walk.cruise == 0.3


def test_demo_yaml_matches_the_built_in_defaults():
    pytest.importorskip("yaml")
    cfg, base = load_config().to_dict(), DemoConfig().to_dict()
    cfg.pop("source"); base.pop("source")
    assert cfg == base, "config/demo.yaml and nav/config.py differ: change both, or say why in the README"


def test_the_lines_are_the_personalitys_and_never_say_the_phrase():
    assert set(EV.LINES) == set(EV.FALLBACK_LINES)
    if "callouts.py" in EV.LINES_SOURCE:
        assert EV.LINES == EV.FALLBACK_LINES, "personality/callouts.py changed a line: copy it into nav/events.py"
    for name, line in list(EV.LINES.items()) + [("dodge", EV.DODGE_LINE)]:
        assert not any(w in line.lower() for w in EV.FORBIDDEN_IN_LINES), name
    assert EV.speak_time("refix") == 4.0 and EV.speak_time("fix") == 0.0


# ------------------------------------------------------------------ the mission, state by state
class Rig:
    """Feeds the mission by hand. The 'robot' stands wherever the test says it stands."""

    def __init__(self, motion=True, cfg=None, alive=None):
        self.m = M.Mission(cfg or DemoConfig(), motion=motion)
        self.t = 100.0
        self.yaw = 0.0
        self.alive = dict(alive or ALIVE)
        self.terrain = {"alive": True, "state": "CRUISE", "mode": "off", "scan_fresh": True}
        self.dodge = {"alive": True, "state": "SEARCH", "armed": False}
        self.obstacles = []
        self.mux = "none"
        self.sent = None                            # the last command the mux passed to the legs
        self.events = []
        self.out = None

    def tick(self, seconds=0.05, **kw):
        n = max(1, int(round(seconds * 20)))
        for _ in range(n):
            self.t += 0.05
            inp = M.Inputs(t=self.t, yaw=self.yaw, cmd_vel=self.sent, mux_source=self.mux, terrain=dict(self.terrain),
                           obstacles=list(self.obstacles), dodge=dict(self.dodge), alive=dict(self.alive),
                           bearings=kw.pop("bearings", []), keyword=kw.pop("keyword", ""),
                           commands=kw.pop("commands", []),
                           dodge_events=kw.pop("dodge_events", []), estop=kw.pop("estop", False),
                           imu_ok=kw.pop("imu_ok", True), tilt_deg=kw.pop("tilt_deg", 0.0))
            self.out = self.m.tick(inp)
            self.events += [name for name, _ in self.out.events]
            # the legs do what navigation asks unless something above it has the mux
            self.sent = self.out.cmd if self.mux in ("none", "/nav_cmd_vel") else self.sent
            if self.out.cmd is not None and self.mux == "none":
                self.yaw = wrap(self.yaw + self.out.cmd[2] * 0.05)
        return self.out

    def cry(self, bearing_deg, n=3):
        for _ in range(n):
            self.tick(bearings=[(D(bearing_deg), 1.0)])
            self.tick(0.5)

    def to_seek(self):
        self.tick(commands=["start"])
        assert self.m.state == M.PREFLIGHT
        self.tick(8.0)
        assert self.m.state == M.SEEK
        self.tick(1.0)

    def to_zone1(self, bearing=0.0):
        self.to_seek()
        self.cry(bearing)
        for _ in range(200):                        # turn, then the line "I hear you" finishes
            self.tick()
            if self.m.state == M.CONFIRM and self.m.status()["listening"]:
                break
        assert self.m.state == M.CONFIRM, self.m.state
        self.cry(0.0, n=1)
        assert self.m.state == M.ZONE1, self.m.state

    def to_zone2(self):
        self.tick(commands=["goto:ZONE2"])
        assert self.m.state == M.ZONE2
        self.tick(0.2)


def test_start_is_refused_until_everything_is_alive_and_can_be_forced():
    r = Rig(alive=dict(ALIVE, keyword=False))
    r.tick(commands=["start"])
    assert r.m.state == M.IDLE and r.events == ["preflight_failed"] and r.m.missing == ["keyword"]
    r.tick(commands=["start!"])
    assert r.m.state == M.PREFLIGHT and "start" in r.events
    no_imu = Rig(alive=dict(ALIVE, imu=False))
    no_imu.tick(commands=["start!"])
    assert no_imu.m.state == M.IDLE


def test_listening_states_hold_the_legs_so_gemini_cannot_walk_pupper_off():
    r = Rig()
    r.to_seek()
    assert r.out.cmd == M.ZERO and r.out.terrain_mode == "off" and r.out.arm_dodge is False
    quiet = Rig(cfg=apply(DemoConfig(), {"safety": {"hold_still": False}}))
    quiet.to_seek()
    assert quiet.out.cmd is None                    # as before 29 Nov: nothing at all on the mux input


def test_the_sound_modules_right_is_pupper_s_right():
    """A cry the partner's module puts 60 degrees to the RIGHT (demo.yaml: positive right) turns Pupper
    right, and the line it walks points right of where it started, never behind it."""
    from robot.sound_adapter import SoundAdapter
    import json
    adapter = SoundAdapter(DemoConfig().topics)
    left_rad = adapter.from_text(json.dumps({"bearing": 60.0}))[0]
    assert abs(math.degrees(left_rad) + 60.0) < 1e-6               # navigation: positive LEFT
    r = Rig()
    start = r.yaw
    r.to_seek()
    for _ in range(2):
        r.tick(bearings=[(left_rad, 1.0)]); r.tick(0.5)
    assert r.m.state == M.ORIENT
    r.tick(0.2)
    assert r.out.cmd[2] < 0                                         # turning right (ROS: positive is left)
    for _ in range(300):                                            # turns, then "I hear you" finishes
        r.tick()
        if r.m.state == M.CONFIRM and r.m.status()["listening"]:
            break
    assert r.m.state == M.CONFIRM and abs(diff(r.yaw, start - D(60))) < D(6)
    r.cry(0.0, n=1)                                                 # nose-on now
    assert r.m.state == M.ZONE1 and abs(diff(r.m.reck.line.heading, start - D(60))) < D(6)
    r.tick(1.0)
    assert r.out.cmd[0] > 0                                         # and walks forward, toward it


def test_listening_states_hold_the_legs_still():
    """Zeros, not silence: silence handed the legs to Gemini's /llm_cmd_vel while the survivor called (29 Nov)."""
    r = Rig()
    r.to_seek()
    assert r.out.cmd == M.ZERO and r.out.terrain_mode == "off" and r.out.arm_dodge is False
    r.tick(5.0)
    assert r.out.cmd == M.ZERO
    dry = Rig(motion=False)
    dry.to_seek()
    assert dry.out.cmd is None                      # a dry run still publishes nothing at all


def test_it_turns_to_the_voice_even_if_gemini_tried_to_walk_it_somewhere():
    """29 Nov on the robot: "I hear you, I'm coming", and it never turned. With nothing from navigation
    on the mux, Gemini's motion tools had the legs; moving, no bearing counted, and no fix ever came."""
    r = Rig()
    r.to_seek()
    r.mux, r.sent = "/llm_cmd_vel", (-0.2, 0.0, 0.3)        # Gemini walks it backwards
    r.tick(0.1)
    assert r.out.cmd == M.ZERO                      # navigation is publishing, and it outranks /llm_cmd_vel...
    r.mux = "/nav_cmd_vel"; r.tick(0.1)             # ...so the mux gives it the legs and they stop
    assert r.sent == M.ZERO
    r.tick(1.0)
    r.cry(-60.0)
    assert r.m.state == M.ORIENT and "fix" in r.events


def test_bearings_do_not_count_while_pupper_is_talking_or_moving():
    r = Rig()
    r.tick(commands=["start"])
    for _ in range(4):                              # the opening line is still being said
        r.tick(bearings=[(D(30), 1.0)])
    r.tick(8.0)
    assert r.m.state == M.SEEK and r.m.collector.count(r.t) == 0
    r.sent = (0.3, 0.0, 0.0); r.mux = "/teleop_cmd_vel"     # being driven: not still
    r.tick(0.2)
    assert r.m.state == M.PAUSED


def test_seek_orient_confirm_then_walk():
    r = Rig()
    r.to_seek()
    r.cry(120.0, n=2)                               # two bearings that agree make a fix (29 Nov: was three)
    assert r.m.state == M.ORIENT and "heard" in r.events and "fix" in r.events
    r.tick(0.5)
    assert r.out.cmd[2] > 0                         # the voice is to the left: turn left
    r.tick(9.0)
    assert r.m.state == M.CONFIRM and abs(diff(r.yaw, D(120))) < D(6)
    assert r.out.cmd == M.ZERO                      # held still while it listens
    second = r.yaw + D(4.0)
    r.cry(4.0, n=1)                                 # nose-on it reads 4 degrees left of where Pupper stopped
    assert r.m.state == M.ZONE1 and "line_set" in r.events
    # two looks at the same voice, blended half and half
    assert abs(diff(r.m.reck.line.heading, (D(120) + second) / 2)) < D(0.2)
    assert r.out.terrain_mode == "report" and r.out.arm_dodge is False     # open floor: straight at the voice


def test_orient_takes_the_short_way_round():
    r = Rig()
    r.yaw = D(170)
    r.to_seek()
    for _ in range(2):                              # the voice is at 200 = -160 degrees
        r.tick(bearings=[(D(30), 1.0)])
    assert r.m.state == M.ORIENT
    r.tick(0.3)
    assert r.out.cmd[2] > 0


def test_confirm_goes_with_the_first_fix_if_nothing_more_is_heard():
    r = Rig()
    r.to_seek()
    r.cry(0.0)
    r.tick(20.0)
    assert r.m.state == M.ZONE1


def ticks_until_confirm_listens(r):
    for _ in range(300):
        r.tick()
        if r.m.state == M.CONFIRM and r.m.status()["listening"]:
            return
    raise AssertionError(r.m.state)


def test_confirm_never_sends_it_back_to_seek():
    """29 Nov: one stray second look sent Pupper back to the start, round and round. Now a single
    bearing far from a fix of two or more is doubted: Pupper waits, then walks on the first fix."""
    r = Rig()
    r.to_seek()
    r.cry(0.0, n=2)
    ticks_until_confirm_listens(r)
    heading = r.m.target
    states = set()
    r.cry(70.0, n=1)
    assert r.m.state == M.CONFIRM and "fix_doubted" in r.events
    for _ in range(140):
        r.tick(); states.add(r.m.state)
    assert M.SEEK not in states and r.m.state == M.ZONE1 and "line_set" in r.events
    assert abs(diff(r.m.reck.line.heading, heading)) < D(1)        # the first fix, two bearings strong


def test_two_new_bearings_that_agree_turn_it_to_the_newer_look():
    r = Rig()
    r.to_seek()
    r.cry(0.0, n=2)
    ticks_until_confirm_listens(r)
    start = r.yaw
    r.cry(60.0, n=2)
    assert r.m.state == M.ORIENT and "fix_rejected" in r.events and "fix_doubted" in r.events
    assert abs(diff(r.m.target, start + D(60))) < D(1)


def test_one_good_bearing_is_enough_to_set_off_after_a_while():
    r = Rig()
    r.to_seek()
    r.tick(bearings=[(D(-40), 1.0)])
    r.tick(5.0)
    assert r.m.state == M.SEEK                      # waiting for a second call to agree
    r.tick(8.0)
    assert r.m.state == M.ORIENT and "heard" in r.events
    assert abs(diff(r.m.target, D(-40))) < D(1)
    # a first fix on one bearing is no stronger than the next look: Pupper turns to that
    ticks_until_confirm_listens(r)
    r.cry(50.0, n=1)
    assert r.m.state == M.ORIENT and "fix_doubted" not in r.events


def test_listening_stops_on_the_way_turn_the_line_toward_the_voice():
    r = Rig(cfg=apply(DemoConfig(), {"relisten": {"every_m": 0.5}}))
    r.to_zone1()
    line0 = r.m.reck.line.heading
    r.m.reck.set_s(0.55); r.tick(0.1)
    assert "relisten" in r.events and r.out.cmd == M.ZERO          # stands, says nothing, listens
    r.tick(1.0)
    r.cry(20.0, n=1)                                                # the voice is 20 degrees left of the line
    assert "line_redrawn" in r.events                               # one good bearing ends the stop
    r.tick(0.5)
    assert r.out.cmd[0] > 0                                         # walks on, forward
    change = math.degrees(diff(r.m.reck.line.heading, line0))
    assert 12.0 < change < 16.0                                     # 0.7 of the way (keep 0.3)
    r.m.reck.set_s(1.1); r.tick(0.1); r.tick(6.5)
    assert r.events.count("relisten") == 2 and "relisten_quiet" in r.events   # heard nothing: line kept
    r.tick(0.2, commands=["throws_on"])
    r.m.reck.set_s(1.65); r.tick(1.0)
    assert r.events.count("relisten") == 2                          # never while the team throws


def test_far_off_at_a_stop_takes_two_that_agree_and_a_big_turn_is_capped():
    r = Rig(cfg=apply(DemoConfig(), {"relisten": {"every_m": 0.3}}))
    r.to_zone1()                                                    # a line three bearings strong
    line0 = r.m.reck.line.heading
    r.m.reck.set_s(1.05); r.tick(1.5)
    r.cry(80.0, n=1); r.tick(6.0)
    assert "relisten_rejected" in r.events and abs(diff(r.m.reck.line.heading, line0)) < 1e-6
    r.m.reck.set_s(1.4); r.tick(1.5)
    r.cry(80.0, n=1)                                                # agrees with the one from the last stop
    assert "line_redrawn" in r.events
    assert abs(math.degrees(diff(r.m.reck.line.heading, line0)) - 45.0) < 0.5    # 0.7 x 80 = 56, capped at 45


def test_a_line_set_on_one_bearing_gives_way_to_the_next_one_heard():
    r = Rig(cfg=apply(DemoConfig(), {"relisten": {"every_m": 0.3}}))
    r.to_seek()
    r.tick(bearings=[(D(0), 1.0)]); r.tick(13.0)                   # one bearing, nothing more: sets off on it
    for _ in range(400):
        r.tick()
        if r.m.state == M.ZONE1:
            break
    assert r.m.state == M.ZONE1 and r.m.line_support == 1
    line0 = r.m.reck.line.heading
    r.m.reck.set_s(0.35); r.tick(1.5)
    r.cry(30.0, n=1)                                                # a strong line would call this an echo
    assert "line_redrawn" in r.events
    assert abs(math.degrees(diff(r.m.reck.line.heading, line0)) - 21.0) < 0.5


def test_dry_run_reports_but_never_moves_or_switches_a_reflex_on():
    r = Rig(motion=False)
    r.to_seek()
    r.cry(90.0)
    r.tick(2.0)
    assert r.m.state == M.ORIENT and r.out.cmd is None and r.m.status()["would_cmd"][2] > 0
    assert r.out.arm_dodge is False and r.out.terrain_mode == "report"


def test_zone1_walks_straight_at_the_voice_and_stops_only_for_a_tall_thing_in_the_lane():
    r = Rig()
    r.to_zone1()
    r.tick(0.5)
    assert r.out.terrain_mode == "report" and r.out.cmd[0] > 0.2
    r.terrain.update(state="REPORT")
    r.obstacles = [cover(0.17, width=0.1)]          # part of Pupper in the camera's view: ignored
    r.tick(0.5)
    assert r.out.cmd[0] > 0.2 and "blocked" not in r.events
    r.obstacles = [cover(0.5, width=0.3)]           # a real thing in the lane: stand, look again
    r.tick(0.5)
    assert r.out.cmd == M.ZERO and "blocked" in r.events
    r.tick(3.0)
    assert r.out.terrain_mode == "avoid" and "going_around" in r.events       # then terrain goes round it
    assert all(v >= 0 for v in r.out.cmd[:1])


def test_zone1_with_terrain_avoid_keeps_asking_while_terrain_walks_around_and_says_so():
    r = Rig(cfg=apply(DemoConfig(), {"walk": {"zone1_terrain": "avoid"}}))
    r.to_zone1()
    r.tick(0.5)
    assert r.out.cmd[0] > 0.2 and r.out.terrain_mode == "avoid"
    r.terrain.update(state="AVOID", kind="go_around"); r.mux = "/terrain_cmd_vel"; r.sent = (0.22, 0.0, 0.0)
    r.tick(0.5)
    assert r.out.cmd == (r.m.cfg.walk.cruise, 0.0, 0.0) and "going_around" in r.events
    r.terrain.update(state="CRUISE"); r.mux = "none"
    r.tick(0.5)
    assert "walked_around" in r.events and r.out.terrain_mode == "avoid"


def by_distance():
    """The behaviour before 2026-11-29: dodging armed by distance, the phrase only at the cover."""
    return apply(DemoConfig(), {"gauntlet": {"team_signal": False}, "arrive": {"keyword_anywhere": False}})


def test_second_listen_waits_for_the_walk_around_then_redraws_the_line():
    r = Rig(cfg=by_distance())
    r.to_zone1()
    r.m.reck.set_s(2.1)
    r.terrain.update(state="AVOID"); r.tick(1.0)
    assert r.m.state == M.ZONE1 and "going_around" in r.events    # far enough, but terrain agility has the legs
    r.terrain.update(state="CRUISE"); r.tick(1.0)
    assert r.m.state == M.REFIX and "refix" in r.events and r.out.terrain_mode == "report"
    r.sent = None
    r.tick(5.0)
    assert r.out.cmd == M.ZERO
    stood, s_there = r.yaw, r.m.reck.s
    r.cry(-6.0, n=2)
    assert r.m.state == M.ZONE2 and "line_redrawn" in r.events
    line = r.m.reck.line                            # drawn from where it stood, toward the voice, distance kept
    assert abs(diff(line.heading, stood + D(-6))) < D(1) and abs(line.s0 - s_there) < 0.02
    assert r.out.arm_dodge is True


def test_second_listen_rejects_an_echo_and_times_out():
    r = Rig()
    r.tick(commands=["goto:REFIX"]); r.tick(5.0)
    r.cry(60.0, n=1); r.tick(3.0)
    assert r.m.state == M.ZONE2 and "refix_rejected" in r.events
    r2 = Rig()
    r2.tick(commands=["goto:REFIX"]); r2.tick(12.0)
    assert r2.m.state == M.ZONE2 and "refix_timeout" in r2.events


def cover(rng, bearing=0.0, width=1.2):
    half = math.degrees(math.atan2(width / 2, max(rng, 0.2)))
    return {"nearest": rng, "bearing_deg": bearing, "left_deg": bearing + half, "right_deg": bearing - half,
            "width": width, "tall": True, "is_box": False}


def test_with_keyword_anywhere_off_the_phrase_counts_only_at_the_cover():
    r = Rig(cfg=by_distance())
    r.to_zone2()
    for s in (2.5, 4.5, 6.5):                       # walking, however far: not yet (no distance is "near")
        r.m.reck.set_s(s)
        r.tick(keyword="YOU_FOUND_ME_PUPPER")
        assert r.m.state == M.ZONE2 and "keyword_ignored" in r.events
    r.obstacles = [cover(0.4)]
    r.tick(0.2)
    assert r.m.state == M.ARRIVE
    r.tick(keyword="YOU_FOUND_ME_PUPPER")
    assert r.m.state == M.RESCUE and "saved" in r.events
    assert r.out.arm_dodge is False and r.out.terrain_mode == "off"
    r.tick(1.0, commands=["resume"])                # it was not the phrase: back to waiting at the cover
    assert r.m.state == M.ARRIVE


def test_it_stops_at_the_cover_and_waits_for_the_phrase():
    r = Rig(cfg=by_distance())
    r.to_zone2()
    r.obstacles = [cover(0.5, width=0.3)]           # tall but narrow, in the lane: an obstacle, not the cover
    r.tick(0.5)
    assert r.m.state == M.ZONE2 and "blocked" in r.events and "cover_seen" not in r.events
    r.obstacles = []
    r.tick(3.5)                                     # (it stood for the obstacle; clear it and walk on)
    r.obstacles = [cover(1.5)]                      # still only about 2 m along: the cover is wherever it is seen
    r.tick(0.3)
    assert "cover_seen" in r.events and r.m.state == M.ZONE2
    r.obstacles = [cover(0.4)]
    r.tick(0.2)
    assert r.m.state == M.ARRIVE and "arrived" in r.events and r.out.arm_dodge is True
    r.tick(1.0)
    assert r.out.cmd == M.ZERO                      # held still at the cover
    r.tick(11.0)
    assert r.events.count("arrived") == 2           # says it again while waiting
    r.tick(25.0)
    assert "hold" in r.events and r.m.state == M.ARRIVE     # tells the team, keeps waiting
    r.tick(commands=["phrase"])                     # the operator stands in for the detector
    assert r.m.state == M.RESCUE


def test_projectiles_on_it_stands_and_dodges_and_after_it_listens_and_walks_on():
    """29 Nov, the team's choice: stand still for the throws, then pick up the voice again."""
    r = Rig()
    r.to_zone2()
    r.m.reck.set_s(2.5); r.tick(0.5)                            # (a listening stop is due at 3.0)
    assert r.out.cmd[0] > 0                                     # walking to the voice
    r.tick(0.2, commands=["throws_on"])
    assert r.out.arm_dodge is True and r.out.cmd == M.ZERO      # stops where it is, dodging armed
    assert "Pupper stands still" in r.m.status()["cue"]["text"]
    r.mux, r.sent = "/dodge_cmd_vel", (0.0, 0.4, 0.0)           # a ball: the dodge has the legs
    r.tick(0.5, dodge_events=[{"event": "dodge"}])
    r.mux = "none"
    r.tick(40.0)                                                # as long as the team throws: no HOLD for standing
    assert r.m.state == M.ZONE2 and r.out.cmd == M.ZERO and r.m.dodges == 1
    line0 = r.m.reck.line.heading
    r.tick(0.2, commands=["throws_off"])
    assert r.out.arm_dodge is False and "relisten" in r.events and r.out.cmd == M.ZERO   # listens first
    r.tick(1.0)
    r.cry(10.0, n=1)                                            # the voice, a little to the left now
    assert "line_redrawn" in r.events
    assert math.degrees(diff(r.m.reck.line.heading, line0)) > 5
    r.tick(0.5)
    assert r.out.cmd[0] > 0                                     # and walks on toward it


def test_the_team_arms_and_disarms_dodging_wherever_pupper_is():
    """With stand_for_throws off: it keeps walking to the voice while dodging (before 29 Nov evening)."""
    r = Rig(cfg=apply(DemoConfig(), {"gauntlet": {"stand_for_throws": False}}))
    r.to_zone1()
    assert r.out.arm_dodge is False and r.out.terrain_mode == "report"
    r.tick(0.2, commands=["throws_on"])
    assert r.out.arm_dodge is True and r.out.terrain_mode == "report" and "throws_on" in r.events
    assert r.m.status()["throws"] is True and r.m.status()["cue"]["who"] == "Throwers"
    assert r.out.cmd is not None and r.out.cmd[0] > 0           # still walking toward the voice
    r.m.reck.set_s(2.1); r.tick(1.0)
    assert r.m.state == M.REFIX and r.out.arm_dodge is True     # listening again, still armed
    r.tick(5.0); r.cry(-4.0, n=2)
    assert r.m.state == M.ZONE2 and r.out.arm_dodge is True
    r.tick(0.2, commands=["throws_off"])
    assert r.out.arm_dodge is False and "throws_off" in r.events
    assert r.out.cmd is not None and r.out.cmd[0] > 0           # and carries on to the survivor


def test_without_the_signal_dodging_stays_off_all_the_way():
    r = Rig()
    r.to_zone2()
    r.m.reck.set_s(4.0); r.tick(1.0)
    assert r.out.arm_dodge is False
    r.tick(commands=["throws_off"])                             # off when already off: nothing happens
    assert "throws_off" not in r.events


def test_the_phrase_is_ignored_until_pupper_has_walked_a_metre():
    """29 Nov on the robot: it said it had found the survivor before it had moved. A shouted "Help me!"
    can sound like "...found me, Pupper!" to the detector."""
    for stage in ("SEEK", "ORIENT", "CONFIRM", "ZONE1"):
        r = Rig()
        r.tick(commands=["goto:" + stage]); r.tick(0.5)
        r.tick(keyword="YOU_FOUND_ME_PUPPER")
        assert r.m.state != M.RESCUE and "saved" not in r.events and "keyword_ignored" in r.events, stage
    r = Rig()
    r.to_zone1()
    r.m.reck.set_s(0.8); r.tick(keyword="YOU_FOUND_ME_PUPPER")
    assert r.m.state == M.ZONE1
    r.m.reck.set_s(1.1); r.tick(keyword="YOU_FOUND_ME_PUPPER")
    assert r.m.state == M.RESCUE
    r = Rig()
    r.to_seek()
    r.tick(commands=["phrase"])                     # the operator's button counts anywhere
    assert r.m.state == M.RESCUE


def test_the_phrase_ends_the_search_from_any_stage_once_walking():
    for stage in ("ZONE1", "REFIX", "ZONE2"):
        r = Rig()
        r.tick(commands=["goto:" + stage]); r.tick(0.5)
        r.m.reck.set_s(max(r.m.reck.s, 1.5))
        r.tick(0.2, commands=["throws_on"])
        r.tick(keyword="YOU_FOUND_ME_PUPPER")
        assert r.m.state == M.RESCUE and "saved" in r.events, stage
        assert r.out.arm_dodge is False and r.out.terrain_mode == "off" and r.m.throws is False
        assert r.m.status()["zone"] == "comfort"
        r.tick(1.0)
        assert r.out.cmd is None                                # stands still: nothing on the legs from navigation
    r = Rig()
    r.to_zone2()
    r.tick(commands=["pause"])
    r.tick(keyword="YOU_FOUND_ME_PUPPER")                       # paused, and still it ends the search
    assert r.m.state == M.RESCUE
    r.tick(commands=["resume"])                                 # "not the phrase": back to where it was paused from
    assert r.m.state == M.ZONE2


def test_the_end_of_the_floor_and_a_quiet_camera():
    r = Rig()
    r.to_zone2()
    r.m.reck.set_s(7.25); r.tick(0.1)
    assert r.m.state == M.ARRIVE and "floor" in r.m.arrive_why      # a room limit, not the survivor's place
    r2 = Rig(cfg=apply(DemoConfig(), {"relisten": {"enabled": False}}))
    r2.to_zone2()
    r2.terrain["scan_fresh"] = False                # blind: it cannot see the cover, and no distance stands in
    r2.m.reck.set_s(6.05); r2.tick(0.5)
    assert r2.m.state == M.ZONE2 and r2.events.count("camera_quiet") == 1 and r2.out.cmd[0] > 0
    r2.tick(keyword="YOU_FOUND_ME_PUPPER")          # the survivor's phrase stops it
    assert r2.m.state == M.RESCUE


def test_navigation_is_never_told_where_the_survivor_is():
    """The same run, with the survivor's place in the config moved from 3 m to 9 m: navigation does
    exactly the same, command for command. It only finds the survivor by sound and sight."""
    def run(cover_near):
        r = Rig(cfg=apply(DemoConfig(), {"course": {"cover_near": cover_near, "length": cover_near - 0.4}}))
        r.to_zone1(bearing=40.0)
        trace = []
        for k in range(400):
            if k == 60:
                r.m.reck.set_s(2.1)
            if 120 <= k < 125:
                r.tick(bearings=[(D(-4.0), 1.0)])
            r.obstacles = [cover(1.2)] if k > 300 else []
            r.tick(0.1)
            trace.append((r.m.state, r.out.cmd and tuple(round(v, 6) for v in r.out.cmd), round(r.m.reck.line.heading, 6)))
        return trace, r.events
    near, far = run(3.0), run(9.0)
    assert near == far
    assert "line_redrawn" in near[1] and "cover_seen" in near[1]


def test_dodges_are_counted_but_not_announced_twice():
    r = Rig()
    r.to_zone2()
    r.tick(dodge_events=[{"event": "dodge", "dry_run": False}])
    r.tick(dodge_events=[{"event": "dodge", "dry_run": True}, {"event": "throw_seen"}])
    assert r.m.dodges == 1 and "dodged" in r.events and "dodge" not in r.events


def test_joystick_pauses_and_lets_go_estop_needs_resume():
    r = Rig()
    r.to_zone2()
    r.mux = "/teleop_cmd_vel"; r.sent = (0.0, 0.3, 0.0)
    r.tick(1.0)
    assert r.m.state == M.PAUSED and r.out.arm_dodge is False
    moved = 0.3 * r.m.cfg.reckon.sideways_factor    # a second at 0.3 m/s commanded, at the legs' measured speed
    assert abs(r.m.reck.d - moved) < 0.05           # the nudge is counted
    r.mux = "none"; r.sent = None
    r.tick(1.5)
    assert r.m.state == M.ZONE2
    r.tick(estop=True)
    assert r.m.state == M.PAUSED
    r.tick(3.0)
    assert r.m.state == M.PAUSED
    r.tick(commands=["resume"])
    assert r.m.state == M.ZONE2


def test_stuck_it_never_walks_backwards_it_holds():
    """29 Nov: terrain agility said "blocked on both sides" as the approach began, and the two
    back-offs walked Pupper away from the voice. The demo never reverses now."""
    r = Rig(cfg=apply(DemoConfig(), {"walk": {"zone1_terrain": "avoid"}}))
    r.to_zone1()
    for _ in range(2):
        r.terrain.update(state="HOLD", reason="blocked on both sides"); r.tick(0.2)
        assert r.out.cmd is None or r.out.cmd[0] >= 0
        r.terrain.update(state="CRUISE"); r.tick(0.2)
        assert r.out.cmd is None or r.out.cmd[0] >= 0
    assert "backing_off" not in r.events and r.m.state == M.HOLD


def test_with_back_offs_switched_on_terrain_stuck_twice_backs_off_then_holds():
    r = Rig(cfg=apply(DemoConfig(), {"walk": {"zone1_terrain": "avoid", "back_off_tries": 2}}))
    r.to_zone1()
    for _ in range(2):
        r.terrain.update(state="HOLD", reason="blocked on both sides"); r.tick(0.2)
        r.terrain.update(state="CRUISE"); r.tick(0.2)
    assert "backing_off" in r.events
    r.tick(2.5)
    assert r.out.cmd[0] < 0
    r.tick(3.0)
    for _ in range(6):
        r.terrain.update(state="HOLD", reason="blocked on both sides"); r.tick(0.2)
        r.terrain.update(state="CRUISE"); r.tick(4.0)
    assert r.m.state == M.HOLD


def test_end_run_and_starting_from_a_stage():
    r = Rig()
    r.to_zone2()
    r.tick(commands=["end"])
    assert r.m.state == M.DONE and "cancelled" in r.events
    r.tick(3.0)
    assert r.m.state == M.IDLE
    r.tick(commands=["goto:ARRIVE"])
    assert r.m.state == M.ARRIVE and abs(r.m.reck.s - r.m.cfg.course.length) < 1e-6 and "arrived" in r.events
    r.tick(commands=["goto:ZONE1"])                 # not while a run is going
    assert r.m.state == M.ARRIVE


def test_status_is_json_and_carries_a_cue():
    import json
    r = Rig()
    r.to_seek()
    st = json.loads(json.dumps(r.m.status()))
    assert st["state"] == "SEEK" and st["cue"]["who"] == "Survivor" and "Help" in st["cue"]["text"]


def test_a_stage_cannot_be_jumped_to_from_pause_hold_or_rescue():
    r = Rig()
    r.to_zone2()
    r.tick(commands=["pause"])
    r.tick(commands=["goto:ZONE1"])
    assert r.m.state == M.PAUSED and abs(r.m.reck.s - r.m.cfg.course.refix_at) < 0.5
    r.tick(commands=["resume"])
    r.tick(0.2, imu_ok=False)
    assert r.m.state == M.HOLD
    r.tick(commands=["goto:ZONE1"])
    assert r.m.state == M.HOLD
    r.tick(commands=["end"])
    r.tick(3.0)
    r.tick(commands=["goto:ARRIVE"])                            # from idle it is allowed
    r.tick(commands=["phrase"])
    assert r.m.state == M.RESCUE
    r.tick(commands=["goto:ZONE1"])
    assert r.m.state == M.RESCUE


def test_dodging_can_be_armed_by_hand_outside_a_run_but_never_in_comfort():
    """Like projectile-dodging's `robot/watch.sh arm`, but through navigation (which keeps the dodge node's
    arm in step every second, so an arm sent around it would be undone)."""
    r = Rig()
    r.tick(0.2)
    assert r.m.state == M.IDLE and r.out.arm_dodge is False
    r.tick(0.2, commands=["throws_on"])
    assert r.out.arm_dodge is True and r.out.cmd is None and r.out.terrain_mode == "off"   # dodging only
    r.tick(0.2, commands=["throws_off"])
    assert r.out.arm_dodge is False
    dry = Rig(motion=False)
    dry.tick(0.2, commands=["throws_on"])
    assert dry.out.arm_dodge is False                               # Allow motion off: never armed
    c = Rig()
    c.tick(commands=["goto:RESCUE"]); c.tick(0.5)
    c.tick(0.2, commands=["throws_on"])
    assert c.m.throws is False and c.out.arm_dodge is False          # the game has the legs in comfort
