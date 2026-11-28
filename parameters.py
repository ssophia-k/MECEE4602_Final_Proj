import numpy as np

g = 9.81

# From paper
L = np.array([0.13, 0.12, 0.08])        # link lengths, m
joint_limit = np.deg2rad(40.0)          # joint range, rad

# Not from paper
m_links = 0.5 * L #np.array([0.05, 0.04, 0.03])  # link masses, kg
com_frac = np.array([0.5, 0.5, 0.5]) # COM position along each link, assume each is in the center

# Defaults = ideal robot (what  planner assumes)
nominal_payload = 0.10  # kg, what the planner believes the payload is
lock_stiffness = np.inf # rigid
lock_noise_std = 0.0 # no locking noise

# The "true" robot used in experiments (study assumptions)
true_lock_stiffness = 10.0 # N*m/rad, rough silicone estimate (range ~2-60)
true_lock_noise_std = np.deg2rad(0.7) # matches the paper's ~1 mm repeatability

# Experiment variables
payload_sweep = [0.0, 0.05, 0.10, 0.15, 0.20, 0.25] # kg, true payloads tested
stiffness_sweep = [5, 10, 50] # N*m/rad, sensitivity check

# Planner settings
plan_margin = np.deg2rad(0) # planned bends stay this far inside the joint limit [rad]
plan_tilt_step = np.deg2rad(0.05) # resolution of the search over link-3 tilt [rad]

# Camera
camera_noise_std = 0.0003 # noise added to each joint position measurement, estimated by us, m

# Closed loop settings
cl_tolerance = 0.001 # m, stop when the MEASURED ee error is below this
cl_lock_budget = 4 # extra lock operations allowed after the first open-loop attempt
cl_l0_rotations = 3 # max motor-only corrections per check
cl_measurements = 1 # camera measurements averaged per check