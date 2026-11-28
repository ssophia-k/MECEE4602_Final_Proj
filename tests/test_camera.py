"""Checks for Camera. Run with:  python -m pytest -q"""
import numpy as np

from camera import Camera
from model import Model

DEG = np.pi / 180


def bent_robot():
    m = Model()
    m.rotate_motor(30 * DEG); m.lock(1)
    m.rotate_motor(-5 * DEG); m.lock(2)
    m.rotate_motor(20 * DEG)
    return m


def test_noiseless_camera_sees_true_positions():
    robot = bent_robot()
    assert np.allclose(Camera(noise_std=0.0).measure(robot), robot.joint_positions())


def test_angles_from_positions_recovers_true_angles():
    robot = bent_robot()
    q_est = Camera.angles_from_positions(Camera(noise_std=0.0).measure(robot))
    assert np.allclose(q_est, robot.state.q)


def test_pivot_is_exact_and_markers_are_noisy():
    robot = bent_robot()
    measured = Camera(noise_std=0.0003, seed=0).measure(robot)
    assert np.allclose(measured[0], [0, 0])                       # pivot known exactly
    assert not np.allclose(measured[1:], robot.joint_positions()[1:])


def test_noise_has_the_right_size():
    robot = bent_robot()
    cam = Camera(noise_std=0.0003, seed=0)
    errors = np.array([cam.measure(robot)[1:] - robot.joint_positions()[1:] for _ in range(4000)])
    assert np.isclose(errors.std(), 0.0003, rtol=0.05)            # SD within 5% of 0.3 mm
    assert abs(errors.mean()) < 0.00002                           # no bias


def test_same_seed_same_measurements():
    robot = bent_robot()
    assert np.array_equal(Camera(seed=3).measure(robot), Camera(seed=3).measure(robot))


def test_measuring_does_not_change_the_robot():
    robot = bent_robot()
    before = robot.state.q.copy()
    Camera(seed=0).measure(robot)
    assert np.array_equal(robot.state.q, before)