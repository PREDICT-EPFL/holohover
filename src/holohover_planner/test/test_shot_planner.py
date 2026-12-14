"""ShotPlanner: a contact drops the plan and pauses the planning for the cooldown; a reset starts afresh."""

import numpy as np
import pytest

from holohover_planner.shot_mpc.model import discrete_matrices
from holohover_planner.shot_planner import Body, ShotPlanner, advance


def bodies(t):
    """h0 at the experiment's start, the puck at rest in front of it (table frame)."""
    return Body(t, 0.835, 0.32, 0.0, 0.0), Body(t, 0.385, -0.13, 0.0, 0.0)


def test_contact_cooldown_and_reset(P, frame, nlp):
    planner = ShotPlanner(P, frame, nlp)
    plans = planner.tick(0.0, *bodies(0.0))
    assert plans is not None and plans.chosen >= 0 and planner.plan is not None

    none = planner.on_contact(0.1)
    assert none.chosen == -1 and all(c is None for c in none.candidates)
    assert planner.on_contact(0.2) is None  # during the cooldown: ignored
    assert planner.tick(0.15, *bodies(0.15)) is None and planner.plan is None  # dropped, no planning
    assert planner.drops == 1
    assert planner.attack_after == 0.1 + P.contact_cooldown

    t = 0.1 + P.contact_cooldown
    while planner.plan is None and t < 2.0:  # after the cooldown, the next outer update adopts a plan
        t += 0.05
        planner.tick(t, *bodies(t))
    assert planner.plan is not None
    planner.reset()
    t += 0.05
    plans = planner.tick(t, *bodies(t))  # no cooldown any more, and an outer update
    assert plans is not None and plans.chosen >= 0
    assert planner.drops == 2  # the reset dropped the plan, though the same tick adopted a new one
    assert planner.selector.logs[-1].kind == "outer"


def test_advance(P, frame, nlp):
    """The robot is advanced to the tick's time under the followed plan's inputs."""
    planner = ShotPlanner(P, frame, nlp)
    plans = planner.tick(0.0, *bodies(0.0))
    assert plans.plan.t0 == pytest.approx(0.0)

    # advance() is the exact rollout of the plan's ZOH inputs, from a node or from inside an interval
    p = planner.plan
    A_d, B_d = discrete_matrices(p.dt, P.gamma)
    nodes = [p.sol.X[:, 0]]
    for k in range(P.N):
        nodes.append(A_d @ nodes[-1] + B_d @ p.sol.U[:, k])
    for k in (1, 7, P.N):
        assert np.allclose(advance(p.sol.X[:, 0], p.t0, p.t0 + k * p.dt, p, None, P.gamma), nodes[k], atol=1e-12)
    x_mid = advance(p.sol.X[:, 0], p.t0, p.t0 + 2.4 * p.dt, p, None, P.gamma)
    assert np.allclose(advance(x_mid, p.t0 + 2.4 * p.dt, p.t0 + 9 * p.dt, p, None, P.gamma), nodes[9], atol=1e-12)


def test_puck_age(P, frame, nlp):
    """A puck state older than max_state_age is still planned from, up to max_puck_age; the robot's is not."""
    planner = ShotPlanner(P, frame, nlp, max_state_age=0.05, max_puck_age=0.3)
    robot, puck = bodies(0.0)
    assert planner.tick(0.2, Body(0.2, robot.x, robot.y, 0.0, 0.0), puck) is not None  # puck 0.2 s old: plans
    assert planner.plan is not None

    for t, r, p in [(0.4, Body(0.4, robot.x, robot.y, 0.0, 0.0), puck),  # puck 0.4 s old
                    (0.2, robot, Body(0.2, puck.x, puck.y, 0.0, 0.0))]:  # robot 0.2 s old
        planner = ShotPlanner(P, frame, nlp, max_state_age=0.05, max_puck_age=0.3)
        assert planner.tick(t, r, p) is None and planner.plan is None
