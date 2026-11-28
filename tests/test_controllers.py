"""Checks for the controllers. Run with:  python -m pytest -q"""
import numpy as np

from controllers import OpenLoopController, OracleController, ClosedLoopController
from camera import Camera
import parameters as P
from model import Model

DEG = np.pi / 180
TARGET = np.array([0.10, -0.30])      # reachable with the ee pointing straight down


def test_ideal_robot_hits_target():
    result = OpenLoopController().run(TARGET, Model())
    assert result.reachable
    assert result.error < 1e-5                       # within 0.01 mm
    assert result.lock_count == 2


def test_flexible_locks_cause_error_that_grows_with_payload():
    errors = []
    for payload in (0.05, 0.10, 0.20, 0.30):
        robot = Model(payload=payload, lock_stiffness=5.0)
        errors.append(OpenLoopController().run(TARGET, robot).error)
    assert errors[0] > 1e-4                          # visible error even when light
    assert all(e1 < e2 for e1, e2 in zip(errors, errors[1:]))


def test_lock_noise_causes_error_and_is_repeatable_with_seed():
    def run(seed):
        robot = Model(lock_noise_std=0.2 * DEG, seed=seed)
        return OpenLoopController().run(TARGET, robot).error
    assert run(1) > 1e-5
    assert run(1) == run(1)


def test_unreachable_target_is_reported():
    result = OpenLoopController().run([0.0, -0.5], Model())
    assert not result.reachable and np.isnan(result.error)
    assert result.lock_count == 0


# oracle open loop
TILTED = np.array([0.27, -0.16])      # target D: both joints loaded, large flex


def test_oracle_cancels_flex_on_noise_free_robot():
    payload, k = 0.25, 5.0
    open_loop = OpenLoopController().run(TILTED, Model(payload=payload, lock_stiffness=k))
    oracle = OracleController(payload, k).run(TILTED, Model(payload=payload, lock_stiffness=k))
    assert open_loop.error > 1e-3                    # open loop misses by over 1 mm
    assert oracle.error < 1e-5                       # oracle lands within 0.01 mm
    assert oracle.lock_count == 2                    # still just one sequence


def test_oracle_matches_open_loop_when_robot_is_ideal():
    oracle = OracleController(payload=0.10, lock_stiffness=np.inf).run(TILTED, Model())
    assert oracle.error < 1e-5


def test_oracle_beats_open_loop_on_noisy_flexible_robot():
    payload, k, noise = 0.25, 10.0, 0.7 * DEG
    ol, orc = [], []
    for seed in range(30):
        ol.append(OpenLoopController().run(
            TILTED, Model(payload=payload, lock_stiffness=k, lock_noise_std=noise, seed=seed)).error)
        orc.append(OracleController(payload, k).run(
            TILTED, Model(payload=payload, lock_stiffness=k, lock_noise_std=noise, seed=seed)).error)
    assert np.mean(orc) < np.mean(ol)
    assert np.mean(orc) > 1e-4                       # but noise still leaves some error


def test_oracle_reports_unreachable_target():
    result = OracleController(0.10, 10.0).run([0.0, -0.5], Model())
    assert not result.reachable and np.isnan(result.error)


# closed loop
def noisy_flexible_robot(seed, payload=0.25):
    return Model(payload=payload, lock_stiffness=10.0, lock_noise_std=0.7 * DEG, seed=seed)


def test_closed_loop_on_ideal_robot_needs_no_corrections():
    result = ClosedLoopController(camera=Camera(seed=0)).run(TARGET, Model())
    assert result.converged and result.error < 1e-3
    assert result.lock_count == 2 and result.levels == []


def test_closed_loop_fixes_flex_without_noise():
    robot = Model(payload=0.25, lock_stiffness=5.0)
    open_loop_error = OpenLoopController().run(TILTED, Model(payload=0.25, lock_stiffness=5.0)).error
    result = ClosedLoopController(camera=Camera(seed=0)).run(TILTED, robot)
    assert open_loop_error > 3e-3                    # open loop misses by over 3 mm
    assert result.converged and result.error < 1e-3


def test_closed_loop_beats_open_loop_and_oracle_on_noisy_robot():
    ol, orc, cl = [], [], []
    for seed in range(20):
        ol.append(OpenLoopController().run(TILTED, noisy_flexible_robot(seed)).error)
        orc.append(OracleController(0.25, 10.0).run(TILTED, noisy_flexible_robot(seed)).error)
        cl.append(ClosedLoopController(camera=Camera(seed=100 + seed))
                  .run(TILTED, noisy_flexible_robot(seed)).error)
    assert np.mean(cl) < np.mean(orc) < np.mean(ol)


def test_closed_loop_respects_lock_budget():
    for seed in range(20):
        controller = ClosedLoopController(camera=Camera(seed=seed), lock_budget=2)
        result = controller.run(TILTED, noisy_flexible_robot(seed))
        assert result.lock_count <= 2 + 2


def test_closed_loop_with_zero_budget_only_rotates():
    for seed in range(10):
        controller = ClosedLoopController(camera=Camera(seed=seed), lock_budget=0)
        result = controller.run(TILTED, noisy_flexible_robot(seed))
        assert result.lock_count == 2
        assert set(result.levels) <= {"L0"}


def test_joint2_for_distance_hits_the_distance():
    q_meas = np.array([0.3, -0.2, 0.4])
    q2 = ClosedLoopController.joint2_for_distance(q_meas, 0.31)
    ee = Model().ee([0.0, q_meas[1], q2])
    assert abs(np.linalg.norm(ee) - 0.31) < 1e-5
    assert ClosedLoopController.joint2_for_distance(q_meas, 0.5) is None   # too far


def test_closed_loop_reports_unreachable_target():
    result = ClosedLoopController().run([0.0, -0.5], Model())
    assert not result.reachable and np.isnan(result.error)