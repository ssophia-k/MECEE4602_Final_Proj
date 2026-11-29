"""
Controllers run positioning task on robot and report how it went

The `robot` passed in is a Model instance acting as the "true" robot
(its payload, lock stiffness and lock noise MAY differ from what the planner assumes)
"""
from dataclasses import dataclass, field

import numpy as np

import parameters as P
from camera import Camera
from model import Model
from planner import Planner


@dataclass
class Result:
    target: np.ndarray # requested ee position (x, y) [m]
    reachable: bool # False if the planner found no allowed configuration
    final_ee: np.ndarray # true ee position at the end [m] (set None if unreachable)
    error: float # distance from final ee to target [m] (set nan if unreachable)
    lock_count: int # number of lock operations used
    # closed loop only (open loop / oracle leave the defaults)
    levels: list = field(default_factory=list) # type of corrections used, in order, e.g. ["L0", "L1", "L0"]
    converged: bool = None # True if the MEASURED error got below tolerance
    measured_error: float = None # final error as the camera saw it [m] (closed loop only)


class OpenLoopController:
    """Plan once with the planner's model, execute the top-down sequence, no measure."""

    def __init__(self, planner=None):
        self.planner = planner if planner is not None else Planner()

    def run(self, target, robot):
        target = np.asarray(target, dtype=float)

        motor_angles = self.planner.plan(target)
        if motor_angles is None:
            return Result(target, reachable=False, final_ee=None,
                          error=np.nan, lock_count=robot.state.lock_count)

        self.execute_top_down(robot, *motor_angles)

        final_ee = robot.ee()
        return Result(target, reachable=True, final_ee=final_ee,
                      error=np.linalg.norm(final_ee - target),
                      lock_count=robot.state.lock_count)

    @staticmethod
    def execute_top_down(robot, a, b, c):
        """ top-down execution sequence starting from everything unlocked."""
        robot.unlock_all()
        robot.rotate_motor(a)
        robot.lock(1)
        robot.rotate_motor(b)
        robot.lock(2)
        robot.rotate_motor(c)


class OracleController(OpenLoopController):
    """Open loop that KNOWS the true payload and lock stiffness (but not the random
    locking noise, which can't be known in advance). Best-case benchmark.

    It pre-compensates for flex
    1. simulate the plan on a noise-free copy of the true robot
    2. see where the joints actually end up
    3. shift the commanded joint angles by the difference
    4. repeat until the copy lands on target
    5. execute once on the real robot, without measuring
    """

    def __init__(self, payload, lock_stiffness, planner=None, max_iter=20, tol=1e-6):
        super().__init__(planner)
        self.payload = payload # the oracle's extra knowledge
        self.lock_stiffness = lock_stiffness
        self.max_iter = max_iter
        self.tol = tol # [rad] stop when every joint is this close (~0.00006 deg)

    def run(self, target, robot):
        target = np.asarray(target, dtype=float)

        q_goal = self.planner.ik(target) # joint angles we want to end at
        if q_goal is None:
            return Result(target, reachable=False, final_ee=None,
                          error=np.nan, lock_count=robot.state.lock_count)

        motor_angles = self.compensated_motor_angles(q_goal)
        self.execute_top_down(robot, *motor_angles)

        final_ee = robot.ee()
        return Result(target, reachable=True, final_ee=final_ee,
                      error=np.linalg.norm(final_ee - target),
                      lock_count=robot.state.lock_count)

    def compensated_motor_angles(self, q_goal):
        """Motor angles (a, b, c) that make a noise-free copy of the true robot end at q_goal, despite flex."""
        q_command = np.array(q_goal, dtype=float)
        for _ in range(self.max_iter):
            motor_angles = self.planner.motor_angles(q_command)

            # simulate on a noise-free copy of the true robot
            copy = Model(payload=self.payload, lock_stiffness=self.lock_stiffness,
                         lock_noise_std=0.0)
            self.execute_top_down(copy, *motor_angles)

            miss = q_goal - copy.state.q  # how far each joint ended from the goal
            if np.max(np.abs(miss)) < self.tol:
                break
            q_command = q_command + miss # aim past the goal by the amount it sagged
        return motor_angles


class ClosedLoopController(OpenLoopController):
    """Open loop first, then measure with the camera and correct.

    Each check picks the cheapest correction that can reach the target:
        L0  rotate the motor only                       (0 lock cycles)
        L1  re-lock joint 2, keeping joint 1            (1 lock cycle)
        L2  unlock everything and redo the sequence     (2 lock cycles)
    L1 and L2 pre-compensate each joint by the flex measured on the previous attempt:
        flex = measured angle - commanded angle,   next command = needed angle - flex
    Stops when the measured ee error is below tolerance or the lock budget is used up.
    """

    def __init__(self, camera=None, planner=None, tolerance=None, lock_budget=None,
                 l0_rotations=None, n_measurements=None, max_checks=30):
        super().__init__(planner)
        self.camera = camera if camera is not None else Camera()
        # read parameters when the controller is created (not when the module is imported)
        self.tolerance = P.cl_tolerance if tolerance is None else tolerance
        self.lock_budget = P.cl_lock_budget if lock_budget is None else lock_budget
        self.l0_rotations = P.cl_l0_rotations if l0_rotations is None else l0_rotations
        self.n_measurements = P.cl_measurements if n_measurements is None else n_measurements
        self.max_checks = max_checks            # safety stop for the main loop

    # main closed loop loop
    def run(self, target, robot):
        target = np.asarray(target, dtype=float)
        q_goal = self.planner.ik(target)
        if q_goal is None:
            return Result(target, reachable=False, final_ee=None, error=np.nan,
                          lock_count=robot.state.lock_count)

        # first attempt = plain open loop
        q_command = q_goal.copy()                    # joint angles we commanded when locking
        self.execute_top_down(robot, *self.planner.motor_angles(q_command))
        budget_end = robot.state.lock_count + self.lock_budget
        levels = []
        rotated_since_lock = False                   # L0 already tried on this locked shape?
        converged = False

        measured_error = None
        for _ in range(self.max_checks):
            q_meas, ee_meas = self.measure(robot)
            measured_error = np.linalg.norm(ee_meas - target)
            if measured_error < self.tolerance:
                converged = True
                break

            flex = q_meas - q_command                # how far each joint sagged from its command
            flex[0] = 0.0                            # the motor holds its angle exactly
            locks_left = budget_end - robot.state.lock_count

            # L0: ee already at the right distance from the motor -> just rotate
            same_distance = abs(np.linalg.norm(ee_meas) - np.linalg.norm(target)) < self.tolerance
            if same_distance and not rotated_since_lock:
                self.correct_l0(robot, target)
                levels.append("L0")
                rotated_since_lock = True
                continue

            # L1: keep joint 1, re-lock joint 2 at a corrected angle
            q2_needed = self.joint2_for_distance(q_meas, np.linalg.norm(target)) \
                if locks_left >= 1 else None
            if q2_needed is not None:
                q_command[2] = q2_needed - flex[2]
                self.correct_l1(robot, q_meas[1], q_command[2])
                levels.append("L1")
                rotated_since_lock = False
                self.correct_l0(robot, target)       # point the new shape at the target
                continue

            # L2: unlock everything, replan, pre-compensate both joints
            if locks_left >= 2:
                q_command = self.planner.ik(target) - flex
                q_command[1:] = np.clip(q_command[1:], -P.joint_limit, P.joint_limit)
                self.execute_top_down(robot, *self.planner.motor_angles(q_command))
                levels.append("L2")
                rotated_since_lock = False
                continue

            break                                    # nothing affordable left: stop

        if not converged:                            # corrections may have moved it since the last look
            _, ee_meas = self.measure(robot)
            measured_error = np.linalg.norm(ee_meas - target)

        final_ee = robot.ee()
        return Result(target, reachable=True, final_ee=final_ee,
                      error=np.linalg.norm(final_ee - target),
                      lock_count=robot.state.lock_count, levels=levels, converged=converged,
                      measured_error=measured_error)

    # measuring
    def measure(self, robot):
        """Estimated joint angles and ee position from the camera (averaged if set).
        q0 comes from the motor itself, which knows its own angle exactly."""
        positions = np.mean([self.camera.measure(robot) for _ in range(self.n_measurements)], axis=0)
        q_meas = Camera.angles_from_positions(positions)
        q_meas[0] = robot.state.q[0] # use motor encoder to find q0, camera not needed
        return q_meas, positions[-1]

    # corrections for CL
    def correct_l0(self, robot, target):
        """Rotate the motor so the ee points at the target (direction around the motor).
        Repeats because flex shifts a little as the arm rotates."""
        for _ in range(self.l0_rotations):
            _, ee_meas = self.measure(robot)
            if np.linalg.norm(ee_meas - target) < self.tolerance:
                return
            turn = self.direction(target) - self.direction(ee_meas)
            robot.rotate_motor(robot.state.q[0] + turn)

    def correct_l1(self, robot, q1_meas, q2_command):
        """Unlock joint 2, swing the motor so link 3 hangs at q2_command relative
        to link 2, then lock. Link 3 hangs straight down, so with joint 1 at q1:
            q2 = -(motor angle + q1)   ->   motor angle = -q1 - q2"""
        robot.unlock(2)
        robot.rotate_motor(-q1_meas - q2_command)
        robot.lock(2)

    # geometry helpers
    @staticmethod
    def direction(point):
        """Angle of a point around the motor, measured from straight down."""
        return np.arctan2(point[0], -point[1])

    @staticmethod
    def joint2_for_distance(q_meas, distance, n_grid=801):
        """Joint-2 angle that puts the ee at `distance` from the motor, keeping joint 1
        at its measured angle. If several work, the one closest to the current joint 2.
        Returns None if no angle within the joint limit does."""
        q2_grid = np.linspace(-P.joint_limit, P.joint_limit, n_grid)
        # ee distance from the motor doesn't depend on q0, so set q0 = 0
        model = Model()
        dist = np.array([np.linalg.norm(model.ee([0.0, q_meas[1], q2])) for q2 in q2_grid])
        diff = dist - distance
        crossings = np.flatnonzero(np.sign(diff[:-1]) != np.sign(diff[1:]))
        if crossings.size == 0:
            return None
        # linear interpolation inside each crossing interval, then pick the nearest to current q2
        roots = [q2_grid[i] - diff[i] * (q2_grid[i + 1] - q2_grid[i]) / (diff[i + 1] - diff[i])
                 for i in crossings]
        return min(roots, key=lambda r: abs(r - q_meas[2]))