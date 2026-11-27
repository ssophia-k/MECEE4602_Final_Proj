import numpy as np

class State:
    def __init__(self):
        self.q = np.zeros(3)               # [motor, joint1, joint2] angles in rad
        self.locked = [False, False]       # [joint1, joint2] locked?
        self.q_lock = np.zeros(2)          # angle each joint was locked at (for flex)
        self.lock_count = 0                # number of lock operations (cost metric)