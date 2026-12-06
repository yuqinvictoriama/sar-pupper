"""Tangent steering and the walk-around state machine (closed loop in sim/avoid_sim.py)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # terrain-agility/
sys.path.insert(0, str(Path(__file__).resolve().parent))

from avoid_sim import AvoidSimConfig, Rect, run_avoid  # noqa: E402
from terrain.steering import LocalMap, SteerConfig, move_points, steer  # noqa: E402
from terrain.state_machine import AVOID, CRUISE, HOLD  # noqa: E402


def test_steer_straight_when_clear_and_tangent_when_blocked():
    c = SteerConfig()
    r = steer(np.zeros((0, 2)), 0.0, c)
    assert not r.blocked and r.wz == 0.0 and abs(r.vx - c.speed) < 1e-9
    # a wall segment 0.8 m ahead, 0.4 m wide, slightly to the right: go left
    pts = np.array([[0.8, y] for y in np.arange(-0.25, 0.151, 0.02)])
    r = steer(pts, 0.0, c)
    assert r.blocked and r.side == 1 and r.heading > 0
    # the chosen heading clears the corner by the clearance, and not by much more
    corner = np.array([0.8, 0.15])
    u = np.array([math.cos(r.heading), math.sin(r.heading)])
    miss = abs(corner[0] * u[1] - corner[1] * u[0])
    assert c.clearance <= miss < c.clearance + 0.06
    # once committed to the left it stays left even if the right looks as good
    pts_sym = np.array([[0.8, y] for y in np.arange(-0.2, 0.201, 0.02)])
    assert steer(pts_sym, 0.0, c, side=-1).side == -1 and steer(pts_sym, 0.0, c, side=1).side == 1


def test_steer_reports_stuck_when_walled_in():
    ang = np.radians(np.arange(-120, 121, 3))
    pts = 0.4 * np.stack([np.cos(ang), np.sin(ang)], axis=1)
    assert steer(pts, 0.0, SteerConfig()).stuck


def test_local_map_moves_points_with_the_robot():
    m = LocalMap()
    m.add_scan(0.0, np.array([[1.0, 0.0]]), -1.7, 1.7, 2.5)
    m.move(0.5, 0.0, 0.0)
    assert np.allclose(m.points, [[0.5, 0.0]])
    m.move(0.0, 0.0, math.pi / 2)                  # turn left: the point is now on the right
    assert np.allclose(m.points, [[0.0, -0.5]], atol=1e-9)
    # out of view (behind the camera's sector) it is remembered, then forgotten
    m.add_scan(1.0, np.zeros((0, 2)), -1.0, 1.0, 2.5)
    assert len(m.points) == 1
    m.add_scan(100.0, np.zeros((0, 2)), -1.0, 1.0, 2.5)
    assert len(m.points) == 0


@pytest.mark.parametrize("offset,width,depth", [(0.0, 0.40, 0.30), (0.12, 0.40, 0.30), (-0.15, 0.60, 0.30), (0.05, 0.30, 0.60)])
def test_walk_around_is_short_and_keeps_clear(offset, width, depth):
    res = run_avoid(AvoidSimConfig(obstacles=[Rect(1.5, offset, depth, width)], seed=1))
    assert res.reached, res.line()
    assert res.min_clearance > 0.17, res.line()            # body centre to obstacle (robot half-width 0.13)
    assert res.path_length < 1.25 * res.shortest, res.line()
    assert res.longest_stop < 1.0, res.line()
    assert AVOID in res.states and res.states[-1] == CRUISE


def test_walk_around_picks_the_short_side():
    left = run_avoid(AvoidSimConfig(obstacles=[Rect(1.5, -0.15, 0.3, 0.5)], seed=2))     # obstacle mostly to the right
    right = run_avoid(AvoidSimConfig(obstacles=[Rect(1.5, 0.15, 0.3, 0.5)], seed=2))
    assert left.end_offset > 0.1 and right.end_offset < -0.1


def test_clear_floor_never_takes_over():
    res = run_avoid(AvoidSimConfig(obstacles=[Rect(1.5, 1.2, 0.3, 0.4)], seed=3))        # well off to the side
    assert res.reached and res.states == [CRUISE]


def test_close_in_front_of_a_wide_obstacle_it_turns_before_it_walks():
    """Where Pupper stands after measuring something and refusing it: 0.36 m from a face
    0.7 m wide. Walking on while turning would close in on it; it turns on the spot first."""
    ys = np.linspace(-0.35, 0.35, 36)
    face = np.stack([np.full_like(ys, 0.36), ys], axis=1)
    res = steer(face, 0.0)
    assert res.blocked and not res.stuck and res.vx == 0.0 and abs(res.wz) > 0.5
    # once turned so the nose is clear of it, it walks
    turned = move_points(face, 0.0, 0.0, math.copysign(math.radians(75.0), res.wz))
    res2 = steer(turned, -math.copysign(math.radians(75.0), res.wz), side=res.side)
    assert res2.vx > 0.0 and not res2.stuck


@pytest.mark.parametrize("width", [0.40, 0.70])
@pytest.mark.parametrize("offset", [-0.10, 0.10])
def test_low_obstacle_is_walked_around_like_any_other(width, offset):
    """Something that may be low is walked around without stopping to measure it."""
    res = run_avoid(AvoidSimConfig(obstacles=[Rect(1.6, offset, 0.05, width, tall=False, is_box=True)],
                                   seed=0, goal_distance=3.1, max_time=60, stop_on_hold=False))
    assert res.reached and HOLD not in res.states, (res.line(), res.states, res.events)
    assert res.min_clearance > 0.17, res.line()
    assert res.states[:2] == [CRUISE, AVOID], res.states


def test_boxed_in_holds_instead_of_wandering():
    pocket = [Rect(0.15, 0.62, 2.4, 0.1), Rect(0.15, -0.62, 2.4, 0.1), Rect(1.3, 0.0, 0.1, 1.34)]
    res = run_avoid(AvoidSimConfig(obstacles=pocket, seed=4, max_time=40))
    assert not res.reached and HOLD in res.states
    assert res.time < 15 and res.min_clearance > 0.15
