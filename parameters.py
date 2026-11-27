import numpy as np

g = 9.81

# From paper
L = np.array([0.13, 0.12, 0.08])        # link lengths, m
joint_limit = np.deg2rad(40)            # passive joint range, deg

# Not from paper
m_links = 0.5 * L #np.array([0.05, 0.04, 0.03])  # link masses, kg
com_frac = np.array([0.5, 0.5, 0.5])    # COM position along each link, assume each is in the center
payload = 0.10                          # mass at the tip, kg
lock_stiffness = np.inf                 # locked-joint stiffness, N*m/rad; inf = rigid
lock_noise_std = 0.0                    # random angle error each time a joint locks, rad