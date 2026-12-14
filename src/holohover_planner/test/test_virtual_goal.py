"""The virtual goal of a bounce sequence (shot_selector.virtual_goal) against the planner's own bounce model
(model.bounce_path, flight_after), for elastic walls, walls with restitution and walls with friction: a puck
aimed at the goal image scores after exactly the bounces of B, on the goal centre and in time T_B; any other
shot crosses the goal line at aim / mouth * h_eff (the aim row of ShotNLP), and misses when that is outside."""

from dataclasses import replace

import numpy as np
import pytest

from holohover_planner.shot_mpc.model import bounce_path, flight_after, wall_bounce
from holohover_planner.shot_mpc.shot_selector import label, sequences, virtual_goal

IMPACTS = ([0.6, 0.1], [1.2, -0.3], [0.3, 0.4])  # puck centre at the impact, planner frame
# (e_w, mu_w, e_t_w): elastic, restitution only, the fitted real wall, a rougher wall
WALLS = [(1.0, 0.0, 0.0), (0.9, 0.0, 0.0), (0.7, 0.0, 0.0), (0.884, 0.070, 0.458), (0.8, 0.1, 0.3)]


@pytest.mark.parametrize("wall", WALLS)
@pytest.mark.parametrize("s,k", [key[:2] for key in sequences(2)])
def test_virtual_goal_scores(P, wall, s, k):
    P = replace(P, e_w=wall[0], mu_w=wall[1], e_t_w=wall[2])
    ybar, hbar, xbar, hs, _, _ = virtual_goal(s, k, P)
    bounces = [] if k == 0 else list(label(s, k))
    for p_c in map(np.array, IMPACTS):
        for offset in (0.0, 0.5, -0.5, 0.9, -0.9, 1.3, -1.3):  # aim off the image's centre, in h_bar
            d = np.array([xbar, ybar + offset * hbar]) - p_c
            v = 2.0 * d / np.linalg.norm(d)
            aim = (p_c[1] - ybar) * v[0] + (xbar - p_c[0]) * v[1]
            y_goal = abs(aim / (hbar * v[0] - hs * v[1]) * P.h_eff)  # predicted crossing of the goal line
            points, hits = bounce_path(p_c, v, P, t_end=10.0)
            # The virtual goal is exact while every bounce slides: cotangent |v_x / v_y| above 3 mu_w (1 + e_w)
            cot = [abs(v[0] / v[1])]
            for _ in range(1, k):
                cot.append((cot[-1] - P.c_w) / P.e_w)
            if k and min(cot) < 3 * P.mu_w * (1 + P.e_w):
                continue
            if y_goal < 0.99 * P.h:  # the scoring rule: the puck centre inside the mouth h (h_eff has margins)
                assert hits == bounces + ["goal_for"]
                assert abs(points[-1][0] - P.x_g) < 1e-9
                assert abs(abs(points[-1][1]) - y_goal) < 1e-9
            elif y_goal > 1.01 * P.h:
                # misses on its first arrival at the end wall (with little drag it may score bouncing on later)
                assert next(h for h in hits if h in ("far", "goal_for")) == "far"
            if offset == 0.0:
                # The goal line is reached at T_B of the unfolded shot to (x_bar, y_bar)
                T_B = -np.log(1 - P.gamma_p * (xbar - p_c[0]) / v[0]) / P.gamma_p
                q, _ = flight_after(p_c, v, P, T_B - 1e-9)
                assert np.allclose(q, [P.x_g, 0.0], atol=1e-6)


def test_wall_bounce_velocity(P):
    """Without friction, a side-wall bounce keeps v_x and reverses v_y scaled by e_w; an end wall does the
    same to v_x."""
    P = replace(P, e_w=0.9, mu_w=0.0)
    t = 0.8
    decay = np.exp(-P.gamma_p * t)
    _, v = flight_after(np.array([1.0, 0.0]), np.array([0.3, 1.0]), P, t)  # wall L at 0.54 s
    assert np.allclose(v, [0.3 * decay, -0.9 * decay])
    _, v = flight_after(np.array([1.5, 0.3]), np.array([1.0, 0.0]), P, t)  # far wall, outside the mouth, at 0.66 s
    assert np.allclose(v, [-0.9 * decay, 0.0])


def test_wall_bounce_friction(P):
    """The simulator's friction_restitution law without spin: sliding removes c_w |v_n| of tangential speed;
    sticking reverses the contact point's slip scaled by e_t (v_t' = v_t (1 - (1 + e_t) / 3))."""
    P = replace(P, e_w=0.884, mu_w=0.07, e_t_w=0.458)
    assert np.allclose(wall_bounce([-1.265, -1.324], "R", P), [-1.265 + P.c_w * 1.324, 0.884 * 1.324])
    assert np.allclose(wall_bounce([0.05, 1.0], "L", P), [0.05 * (1 - 1.458 / 3), -0.884])
    assert np.allclose(wall_bounce([1.0, -0.6], "far", P), [-0.884, -0.6 + P.c_w * 1.0])


def test_regime_cone(P):
    """beta of docs/puck_collision_models.md, Section 5: 0.542 for two bounces on the fitted wall, none below."""
    P = replace(P, e_w=0.884, mu_w=0.07, e_t_w=0.458)
    assert abs(virtual_goal(1, 2, P)[5] - 0.542) < 1e-3
    assert virtual_goal(-1, 1, P)[4:] == (-1, 0.0)
    assert virtual_goal(0, 0, P)[4:] == (0, 0.0)
