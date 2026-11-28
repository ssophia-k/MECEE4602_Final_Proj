"""
Planner takes a target tip position and outputs motor angles (a, b, c) for the top-down sequence
(These are motor angles to command in order, NOT the joint angles)

The arm has 3 joint angles but a 2D target, so there is 1 extra dof
Rule used to pick one solution:
    1. reach the target exactly
    2. keep link 3 as close to vertical as possible (tip pointing down, useful for grasping)
    3. keep both passive joint angles (q1, q2) within +/- (joint_limit - plan_margin)
       (plan_margin can be set to 0 in parameters.py)

Top-down sequence the plan is for:
    rotate_motor(a); lock(1)      -> q1 = -a          (links 2, 3 hang straight down)
    rotate_motor(b); lock(2)      -> q2 = a - b       (link 3 hangs straight down)
    rotate_motor(c)               -> link 3 tilt = c - b
"""
import numpy as np

import parameters as P


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Planner:

    def __init__(self, margin=P.plan_margin, tilt_step=P.plan_tilt_step):
        margin = P.plan_margin if margin is None else margin
        tilt_step = P.plan_tilt_step if tilt_step is None else tilt_step

        self.max_bend = P.joint_limit - margin

        # Tilts of link 3 to try, from most to least vertical: 0, +step, -step, +2*step, -2*step, ...
        n_steps = int(np.ceil(np.pi / tilt_step))
        self.tilts = [0.0]
        for k in range(1, n_steps + 1):
            self.tilts += [k * tilt_step, -k * tilt_step]

    # Main planner, uses geometric helper functions defined later
    def plan(self, target):
        """Target tip position (x, y) -> motor angles (a, b, c), or None if unreachable."""
        q = self.ik(target)
        if q is None:
            return None
        return self.motor_angles(q)

    # Inverse kinematics
    def ik(self, target):
        """Joint angles q = [q0, q1, q2] that reach the target with the most
        vertical link 3, or None if no allowed configuration reaches it."""
        for tilt in self.tilts:                 # most vertical first, so the first hit is the best
            q = self.ik_for_tilt(target, tilt)
            if q is not None:
                return q
        return None

    def ik_for_tilt(self, target, tilt):
        """Joint angles that reach the target with link 3 at exactly `tilt` from vertical,
        or None if no allowed configuration does."""
        # Step 1: joint 2 sits one link-3 length "up the link" from the target
        link3_direction = np.array([np.sin(tilt), -np.cos(tilt)])
        joint2 = np.asarray(target, dtype=float) - P.L[2] * link3_direction

        # Step 2: solve links 1-2 to reach joint 2 (up to two mirror-image solutions)
        best_q, best_margin = None, -np.inf
        for q0, q1 in self._two_link_ik(joint2):

            # Step 3: joint-2 bend that makes link 3 point at `tilt`
            q2 = wrap_angle(tilt - q0 - q1)

            # Step 4: keep only allowed solutions; prefer the one farther from the joint limits
            if abs(q1) > self.max_bend or abs(q2) > self.max_bend:
                continue
            margin_left = self.max_bend - max(abs(q1), abs(q2))
            if margin_left > best_margin:
                best_q, best_margin = np.array([q0, q1, q2]), margin_left

        return best_q

    def _two_link_ik(self, point):
        """(q0, q1) pairs that put joint 2 at `point` using links 1 and 2.
        Returns both mirror-image solutions, or [] if the point is out of reach."""
        L1, L2 = P.L[0], P.L[1]

        # Law of cosines: distance to the point fixes the joint-1 angle q1
        dist_sq = point[0] ** 2 + point[1] ** 2
        cos_q1 = (dist_sq - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
        if abs(cos_q1) > 1:
            return []                           # too far or too close to reach

        # Direction of the point, measured from straight down (same convention as q0)
        point_angle = np.arctan2(point[0], -point[1])

        solutions = []
        for q1 in (np.arccos(cos_q1), -np.arccos(cos_q1)):
            # q0 = direction of the point, minus the angle the joint-1 bend adds
            q0 = point_angle - np.arctan2(L2 * np.sin(q1), L1 + L2 * np.cos(q1))
            solutions.append((q0, q1))
        return solutions

    # Turn joint angles into motor commands
    @staticmethod
    def motor_angles(q):
        """Convert joint angles into the top-down motor commands (a, b, c)."""
        q0, q1, q2 = q
        a = -q1          # step 1: links 2-3 hang down, so joint 1 bends by -a
        b = a - q2       # step 2: link 3 hangs down, so joint 2 bends by a - b
        c = q0           # step 3: final motor angle
        return np.array([a, b, c])