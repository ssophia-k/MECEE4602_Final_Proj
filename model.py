import numpy as np
from scipy.optimize import minimize
import parameters as P
from state import State


'''
We assume that x is right, and y is up. 
Motor pivot at the origin (ceiling).
q0 measured from downward vertical
q1, q2 measured as relative bends per convention
counterclockwise positive
'''

class Model:

    def __init__(self, payload=None, lock_stiffness=None, lock_noise_std=None, seed=None):
        self.payload = P.nominal_payload if payload is None else payload
        self.lock_stiffness = P.lock_stiffness if lock_stiffness is None else lock_stiffness
        self.lock_noise_std = P.lock_noise_std if lock_noise_std is None else lock_noise_std
        self.rng = np.random.default_rng(seed)
        self.state = State()
    
    # def __init__(self, payload=P.payload, lock_stiffness=P.lock_stiffness,
    #              lock_noise_std=P.lock_noise_std, seed=None):
        
    #     self.payload = P.nominal_payload if payload is None else payload
    #     self.lock_stiffness = P.lock_stiffness if lock_stiffness is None else lock_stiffness
    #     self.lock_noise_std = P.lock_noise_std if lock_noise_std is None else lock_noise_std
    #     self.rng = np.random.default_rng(seed)
    #     self.state = State() # starts hanging straight down, all unlocked

    def reset(self):
        self.state = State() # reset to initial state of everything hanging w/o locks


    # KINEMATICS
    def joint_positions(self, q=None):
        """(4 x 2) array of points (x,y) of motor pivot, joint 1, joint 2, ee."""
        q = self.state.q if q is None else q
        p0 = np.array([0.0, 0.0]) # position of motor pivot is origin by convention
        p1 = P.L[0] * np.array([np.sin(q[0]), -np.cos(q[0])])
        p2 = p1 + P.L[1] * np.array([np.sin(q[0]+q[1]), -np.cos(q[0]+q[1])])
        p3 = p2 + P.L[2] * np.array([np.sin(q[0]+q[1]+q[2]), -np.cos(q[0]+q[1]+q[2])])
        return np.array([p0, p1, p2, p3])

    def ee(self, q=None):
        return self.joint_positions(q)[-1]

    def com_positions(self, q=None):
        """(3 x 2) array: center of mass of each link."""
        q = self.state.q if q is None else q
        p0, p1, p2, p3 = self.joint_positions(q)
        c1 = p0 + P.com_frac[0] * (p1 - p0)
        c2 = p1 + P.com_frac[1] * (p2 - p1)
        c3 = p2 + P.com_frac[2] * (p3 - p2)
        return np.array([c1, c2, c3])

    # STATICS
    def _masses(self, q):
        """Every point mass: positions, masses, and which link it hangs on."""
        pos = np.vstack([self.com_positions(q), self.ee(q)])
        mass = np.append(P.m_links, self.payload)
        link = np.array([0, 1, 2, 2]) # payload rides on link 3
        return pos, mass, link

    def potential_energy(self, q):
        pos, mass, _ = self._masses(q)
        return P.g * mass @ pos[:, 1] # sum of mgh

    def gravity_torques(self, q=None):
        """Gravity torque at [motor, joint1, joint2], in the direction of increasing angle.
        Zero at a joint when everything below it hangs with its COM straight underneath."""
        q = self.state.q if q is None else q
        joints = self.joint_positions(q)
        pos, mass, link = self._masses(q)
        tau = np.zeros(3)
        for i in range(4):
            tau[0] += -P.g * mass[i]*(pos[i][0]-joints[0][0])
            if i >= 1:
                tau[1] += -P.g * mass[i]*(pos[i][0]-joints[1][0])
            if i >= 2:
                tau[2] += -P.g * mass[i]*(pos[i][0]-joints[2][0])
        return tau

    def _settle(self):
        """Move the passive joints to their rest position (minimum energy).
        - unlocked joints hang freely within +/- joint_limit
        - locked joints stay put if rigid, or flex like springs around q_lock
        """
        s = self.state
        flexible = np.isfinite(self.lock_stiffness) # unless we model perf joint stiffness, then its flexible
        movable = [j for j in (1, 2) if (not s.locked[j - 1]) or flexible] # everything is technically movable, except for perfect locked joints. even locked flexible joints are movable
        if not movable:
            return

        # make energy function to minimize
        def energy(x):
            q = s.q.copy()
            q[movable] = x
            E = self.potential_energy(q) # PE from gravity for this shape
            if flexible: # add in PE from our modeled locking joints (spring energy)
                for j in (1, 2):
                    if s.locked[j - 1]:
                        E += 0.5 * self.lock_stiffness * (q[j] - s.q_lock[j - 1]) ** 2 # Hooke's Law
            return E

        lim = P.joint_limit
        res = minimize(energy, np.clip(s.q[movable], -lim, lim), method="L-BFGS-B",
                       bounds=[(-lim, lim)] * len(movable),
                       options=dict(ftol=1e-14, gtol=1e-10))
        s.q[movable] = res.x

    # ACTIONS
    def rotate_motor(self, angle):
        """Turn the motor to an absolute angle in radians."""
        self.state.q[0] = angle
        self._settle()

    def unlock(self, joint):
        """Release joint 1 or 2; it (and what's below it) swings to rest."""
        self.state.locked[joint - 1] = False
        self._settle()

    def unlock_all(self):
        self.state.locked = [False, False]
        self._settle()

    def lock(self, joint):
        """Brake joint 1 or 2 at its current angle (plus a small random error)."""
        s = self.state
        s.q[joint] += self.rng.normal(0.0, self.lock_noise_std) # brake nudges the joint randomly
        s.q_lock[joint - 1] = s.q[joint]
        s.locked[joint - 1] = True
        s.lock_count += 1
        self._settle() # flexible lock sags under load