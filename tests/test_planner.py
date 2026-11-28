"""Checks for Planner. Run with:  python -m pytest -q"""
import numpy as np

import parameters as P
from model import Model
from planner import Planner

DEG = np.pi / 180


def execute_top_down(model, a, b, c):
    model.rotate_motor(a); model.lock(1)
    model.rotate_motor(b); model.lock(2)
    model.rotate_motor(c)
    return model.ee()


def random_reachable_targets(n, seed=0):
    """ees of random allowed configurations -> guaranteed reachable."""
    rng = np.random.default_rng(seed)
    lim = P.joint_limit - P.plan_margin
    m = Model()
    return [m.ee([rng.uniform(-np.pi / 2, np.pi / 2), *rng.uniform(-lim, lim, 2)])
            for _ in range(n)]


def test_plan_reaches_target_on_ideal_robot():
    planner = Planner()
    for target in random_reachable_targets(20):
        abc = planner.plan(target)
        assert abc is not None
        ee = execute_top_down(Model(), *abc)
        assert np.linalg.norm(ee - target) < 1e-5            # within 0.01 mm


def test_bends_stay_inside_margin():
    planner = Planner()
    lim = P.joint_limit - P.plan_margin
    for target in random_reachable_targets(20, seed=1):
        q = planner.ik(target)
        assert abs(q[1]) <= lim + 1e-12 and abs(q[2]) <= lim + 1e-12


def test_ee_points_straight_down_when_possible():
    # joint 2 at a reachable spot, link 3 hanging straight down below it
    m = Model()
    joint2 = m.joint_positions([20 * DEG, -30 * DEG, 0])[2]
    target = joint2 + [0, -P.L[2]]
    q = Planner().ik(target)
    assert abs(np.sum(q)) < 1e-9                              # link 3 vertical
    a, b, c = Planner.motor_angles(q)
    assert np.isclose(c, b)                                   # final rotation does nothing


def test_most_vertical_solution_is_chosen():
    """For targets that need some tilt, no smaller tilt (either direction) can reach them."""
    planner = Planner()
    m = Model()
    needed_tilt = 0
    for q_true in ([30 * DEG, 25 * DEG, 25 * DEG], [-40 * DEG, 10 * DEG, -30 * DEG],
                   [70 * DEG, 0, 5 * DEG]):
        target = m.ee(q_true)
        q = planner.ik(target)
        tilt = abs(np.sum(q))
        needed_tilt = max(needed_tilt, tilt)
        for t in np.arange(0, tilt - P.plan_tilt_step, P.plan_tilt_step / 2):
            assert planner.ik_for_tilt(target, t) is None
            assert planner.ik_for_tilt(target, -t) is None
    assert needed_tilt > 10 * DEG          # make sure the test cases really needed tilt


def test_unreachable_target_returns_none():
    planner = Planner()
    assert planner.plan([0.0, -0.5]) is None                 # farther than the arm's length
    assert planner.plan([0.0, -0.05]) is None                # too close to the pivot