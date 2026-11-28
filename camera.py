"""
Camera retrurns noisy measurement of the robot's marker positions.

Markers sit on joint 1, joint 2 and the end effector (ee). The motor pivot is a
fixed, known point on the ceiling, so it isn't measured (it is always [0, 0]).

Each call to measure() adds one random noise draw (SD = camera_noise_std) per marker.
(The paper averaged 5 camera frames per measurement; we treat camera_noise_std as the
noise left after that averaging, so no averaging is simulated here.)

The camera only READS the robot; it never changes the robot's state.
"""
import numpy as np

import parameters as P


class Camera:

    def __init__(self, noise_std=None, seed=None):
        self.noise_std = P.camera_noise_std if noise_std is None else noise_std
        self.rng = np.random.default_rng(seed)

    def measure(self, robot):
        """(4 x 2) array of measured points (x, y): motor pivot, joint 1, joint 2, ee.
        The pivot is exact; the three markers get independent noise on x and y."""
        positions = robot.joint_positions().copy()
        positions[1:] += self.rng.normal(0.0, self.noise_std, size=(3, 2))
        return positions

    @staticmethod
    def angles_from_positions(positions):
        """Estimate joint angles q = [q0, q1, q2] from (4 x 2) marker positions.
        Inverse of Model.joint_positions()."""
        links = np.diff(positions, axis=0)                  # vector along each link
        link_angles = np.arctan2(links[:, 0], -links[:, 1]) # absolute angle of each link, from straight down
        q = np.diff(np.concatenate([[0.0], link_angles]))   # relative angles: q0, then each bend
        return (q + np.pi) % (2 * np.pi) - np.pi            # wrap to [-pi, pi)