"""The robot-puck impact with Coulomb friction (model.impact): frictionless limit, sliding on the friction
cone, sticking (the contact point stops sliding, spins included), momentum, numpy against CasADi, and the
measured spins before the hit (slip)."""

import casadi as ca
import numpy as np

from holohover_planner.shot_mpc.model import CLIP_SMOOTH, gate_spin, impact, spin_slip

N = np.array([np.cos(0.3), np.sin(0.3)])  # contact normal, robot -> puck
T = np.array([-N[1], N[0]])


def _shot(P, cut_deg, speed=1.0, v_p=(0.0, 0.0)):
    """Robot velocity at cut_deg from the normal, and the impact with the planner's parameters."""
    c = np.radians(cut_deg)
    v_R = speed * (np.cos(c) * N + np.sin(c) * T)
    v_p = np.array(v_p, dtype=float)
    return v_R, v_p, impact(v_R, v_p, N, P.kappa, P.m_p / P.m_R, P.mu, P.e)


def test_frictionless(P):
    v_R, v_p = np.array([0.9, 0.4]), np.array([0.1, -0.2])
    v_n, v_p_plus, v_R_plus = impact(v_R, v_p, N, P.kappa, P.m_p / P.m_R)
    assert v_n == (v_R - v_p) @ N
    assert np.allclose(v_p_plus, v_p + P.kappa * v_n * N, rtol=0, atol=1e-15)
    assert np.allclose(v_R_plus, v_R - P.kappa * P.m_p / P.m_R * v_n * N, rtol=0, atol=1e-15)


def test_sliding_on_the_cone(P):
    """A cut beyond the stick limit: the puck turns by atan(mu) toward the robot's sliding direction."""
    for cut in (-40.0, 25.0, 60.0):
        v_R, v_p, (v_n, v_p_plus, _) = _shot(P, cut)
        dv = v_p_plus - v_p
        f = dv @ T / P.kappa
        assert abs(f - np.sign(cut) * P.mu * v_n) <= CLIP_SMOOTH
        assert np.isclose(dv @ N, P.kappa * v_n)


def test_sticking(P):
    """A cut inside the stick limit: the tangential impulse stops the sliding at the contact point. A tangential
    impulse also spins each disc (I = m r^2 / 2), so it moves its contact point three times its centre."""
    for cut in (-3.0, 0.0, 4.0):
        v_R, v_p, (v_n, v_p_plus, v_R_plus) = _shot(P, cut)
        u_t = (v_R - v_p) @ T
        assert abs(u_t) < 3 * (1 + P.e) * P.mu * v_n - 5 * CLIP_SMOOTH  # inside the cone
        u_t_plus = u_t + 3 * (v_R_plus - v_R) @ T - 3 * (v_p_plus - v_p) @ T
        assert abs(u_t_plus) < 1e-3 * abs(u_t) + 1e-9


def test_momentum(P):
    for cut in (-30.0, 2.0, 50.0):
        v_R, v_p, (_, v_p_plus, v_R_plus) = _shot(P, cut, v_p=(0.3, -0.5))
        assert np.allclose(P.m_R * (v_R_plus - v_R) + P.m_p * (v_p_plus - v_p), 0.0, atol=1e-12)


def test_casadi_matches_numpy(P):
    vr, vp, n = ca.SX.sym("vr", 2), ca.SX.sym("vp", 2), ca.SX.sym("n", 2)
    fun = ca.Function("impact", [vr, vp, n], list(impact(vr, vp, n, P.kappa, P.m_p / P.m_R, P.mu, P.e)))
    for cut in (-30.0, 2.0, 50.0):
        v_R, v_p, ref = _shot(P, cut, v_p=(0.3, -0.5))
        out = fun(v_R, v_p, N)
        for a, b in zip(out, ref):
            assert np.allclose(np.array(a).ravel(), np.ravel(b), rtol=0, atol=1e-12)


def _cross_z(w, a):
    """w z x a, in the plane."""
    return w * np.array([-a[1], a[0]])


def test_spin_slip_is_the_contact_point_velocity(P):
    """slip = the spins' share of the sliding speed, from the rigid-body velocities of the two contact points:
    the robot's at r_R n from its centre, the puck's at -r_p n from its own."""
    for w_p, w_R in ((10.0, 0.0), (0.0, -3.0), (-17.5, 2.0)):
        rel = _cross_z(w_R, P.r_R * N) - _cross_z(w_p, -P.r_p * N)
        assert np.isclose(spin_slip(w_p, w_R, P), rel @ T)


def test_spin_sticking_and_sliding(P):
    """With spins, the stick limit applies to the contact point's sliding speed, spins included: a head-on hit
    on a slowly spinning puck stops the sliding (the spins change by -2 dv.t / r); a fast spin slides and
    throws the puck along its rim's motion by atan(mu)."""
    v_R, v_p = 1.0 * N, np.zeros(2)
    w_p = 0.5 * (1 + P.e) * P.mu * 1.0 / P.r_p  # inside the stick limit
    v_n, v_p_plus, v_R_plus = impact(v_R, v_p, N, P.kappa, P.m_p / P.m_R, P.mu, P.e, spin_slip(w_p, 0.0, P))
    u_t = spin_slip(w_p, 0.0, P)
    u_t_plus = u_t + 3 * (v_R_plus - v_R) @ T - 3 * (v_p_plus - v_p) @ T
    assert abs(u_t_plus) < 1e-3 * abs(u_t)
    # Fast puck spin, counterclockwise: its rim at the contact moves along -t, so the robot slides along +t
    # relative to it and drags the puck along +t
    v_n, v_p_plus, _ = impact(v_R, v_p, N, P.kappa, P.m_p / P.m_R, P.mu, P.e, spin_slip(17.5, 0.0, P))
    f = (v_p_plus - v_p) @ T / P.kappa
    assert abs(f - P.mu * v_n) <= CLIP_SMOOTH
    assert impact(v_R, v_p, N, P.kappa, P.m_p / P.m_R, P.mu, P.e, 0.0)[1] @ T == 0.0


def test_gate_spin(P):
    assert gate_spin(17.5, P) == 17.5 and gate_spin(-3.0, P) == -3.0
    assert gate_spin(60.0, P) == 0.0 and gate_spin(-159.0, P) == 0.0  # OptiTrack orientation flips
    assert gate_spin(float("nan"), P) == 0.0
    from dataclasses import replace
    assert gate_spin(5.0, replace(P, spin_gate=0.0)) == 0.0  # spin off
