"""Physics sanity checks for Model. Run with:  python -m pytest -q"""
import numpy as np

from model import Model

DEG = np.pi / 180


def test_starts_hanging_straight_down():
    assert np.allclose(Model().tip(), [0, -0.33])


def test_torque_is_minus_energy_gradient():
    m = Model()
    q = np.array([20, -15, 30]) * DEG
    eps = 1e-6
    num = [-(m.potential_energy(q + eps * e) - m.potential_energy(q - eps * e)) / (2 * eps)
           for e in np.eye(3)]
    assert np.allclose(m.gravity_torques(q), num, atol=1e-6)


def test_unlocked_links_hang_straight_down():
    m = Model()
    m.rotate_motor(30 * DEG)
    assert np.allclose(np.cumsum(m.state.q)[1:], 0, atol=1e-5)   # links 2, 3 vertical
    assert np.isclose(m.state.q[1], -30 * DEG, atol=1e-5)          # joint 1 bends -30


def test_joint_limit_respected():
    m = Model()
    m.rotate_motor(60 * DEG)
    assert np.isclose(m.state.q[1], -40 * DEG, atol=1e-5)


def test_payload_does_not_matter_for_straight_section():
    light, heavy = Model(payload=0.0), Model(payload=0.3)
    light.rotate_motor(30 * DEG)
    heavy.rotate_motor(30 * DEG)
    assert np.allclose(light.state.q, heavy.state.q, atol=1e-5)


def test_top_down_sequence():
    """Slide 4: rotate to a, lock J1, rotate to b, lock J2, rotate to c."""
    a, b, c = 30 * DEG, -5 * DEG, 20 * DEG
    m = Model()
    m.rotate_motor(a); m.lock(1)
    m.rotate_motor(b); m.lock(2)
    m.rotate_motor(c)
    assert np.allclose(m.state.q, [c, -a, a - b], atol=1e-5)
    assert m.state.lock_count == 2


def test_payload_matters_for_bent_section():
    """Bottom-up case (paper Eq. 9): joint 2 locked at a bend, joint 1 free."""
    results = []
    for payload in (0.0, 0.3):
        m = Model(payload=payload)
        m.rotate_motor(30 * DEG); m.lock(1)
        m.rotate_motor(-5 * DEG); m.lock(2)                         # joint 2 now bent
        m.unlock(1)                                                 # bent piece swings
        assert abs(m.gravity_torques()[1]) < 1e-5                   # COM under joint 1
        results.append(m.state.q[1])
    assert not np.isclose(*results, atol=1e-3)


def test_rigid_locks_do_not_flex():
    m = Model(payload=0.3)
    m.rotate_motor(30 * DEG); m.lock(1)
    m.rotate_motor(-10 * DEG); m.lock(2)
    before = m.state.q.copy()
    m.rotate_motor(50 * DEG)
    assert np.allclose(m.state.q[1:], before[1:])


def test_flex_equals_torque_over_stiffness_and_grows_with_payload():
    k = 50.0
    sag = []
    for payload in (0.05, 0.10, 0.20):
        m = Model(payload=payload, lock_stiffness=k)
        m.rotate_motor(30 * DEG); m.lock(1)
        m.rotate_motor(-10 * DEG); m.lock(2)
        m.rotate_motor(50 * DEG)                                    # loads the locks
        flex = m.state.q[1:] - m.state.q_lock
        assert np.allclose(flex, m.gravity_torques()[1:] / k, atol=1e-5)
        sag.append(np.abs(flex).sum())
    assert sag[0] < sag[1] < sag[2]


def test_lock_noise_is_random_but_repeatable_with_seed():
    def run(seed):
        m = Model(lock_noise_std=0.2 * DEG, seed=seed)
        m.rotate_motor(30 * DEG); m.lock(1)
        return m.state.q[1]
    assert run(1) == run(1)
    assert run(1) != run(2)