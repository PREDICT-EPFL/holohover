"""Planning a puck segment ahead (shot_mpc.segments): the virtual post-bounce flight, the re-keying of the plans
when the puck bounces, and a real strike after a bounce."""
from types import SimpleNamespace

import numpy as np

from holohover_planner.shot_mpc.model import flight_after, puck_segments
from holohover_planner.shot_mpc.shot_selector import ShotSelector


def test_segments_are_the_bounce_path(P):
    """Each segment's virtual free flight is the puck's bounce path (flight_after, spin 0) on the segment."""
    rng = np.random.default_rng(0)
    for _ in range(100):
        q, v = np.array([rng.uniform(0.2, 2.0), rng.uniform(-0.4, 0.4)]), rng.uniform(-1.5, 1.5, 2)
        segs = puck_segments(q, v, P, 2)
        assert segs[0].t_start == 0.0 and segs[0].pre is None
        for seg in segs:
            for t in np.linspace(seg.t_start, min(seg.tau1, seg.t_start + 3.0), 6)[1:-1]:
                for a, b in zip(seg.state_at(t), flight_after(q, v, P, t)):
                    assert np.allclose(a, b, atol=1e-9)


def test_rekey_after_a_bounce(P, nlp):
    """A plan struck after the next bounce (j = 1) is the j = 0 plan once the puck has bounced."""
    sel = ShotSelector(P, nlp)
    plan = SimpleNamespace(key=(1, 1, 1), label="L+1", t0=0.0, t_impact=0.5)
    sel.store[(1, 1, 1)] = sel.candidates[(1, 1, 1)] = plan
    sel.key_prev = (1, 1, 1)
    before = [SimpleNamespace(t_start=0.0, tau1=0.3), SimpleNamespace(t_start=0.3, tau1=0.9)]
    sel.rekey(0.0, before)
    assert plan.key == (1, 1, 1)
    after = [SimpleNamespace(t_start=0.0, tau1=0.5), SimpleNamespace(t_start=0.5, tau1=1.1)]  # at t = 0.4
    sel.rekey(0.4, after)
    assert plan.key == (1, 1, 0) and plan.label == "L" and sel.store == {(1, 1, 0): plan}
    assert sel.key_prev == (1, 1, 0)
    sel.rekey(2.0, after)  # its impact is now long past
    assert plan.key is None and sel.store == {} and sel.candidates == {}


def test_strike_after_a_bounce(P, frame, nlp):
    """A puck about to hit wall L, too soon to strike before: the plan strikes it after the bounce, where it is."""
    sel = ShotSelector(P, nlp)
    robot = np.concatenate([frame.pos_to_planner([0.835, 0.32]), [0.0, 0.0]])
    q, v = np.array([0.9, P.w - 0.03]), np.array([-0.6, 0.8])
    segs = puck_segments(q, v, P, P.segments)
    assert P.segments == 2 and segs[0].tau1 < P.t_min
    plan = sel.update(0.0, robot, np.zeros(2), segs, outer=True)
    assert plan is not None and plan.sol.valid and plan.key[2] == 1
    assert plan.tf > segs[0].tau1
    assert np.allclose(plan.sol.p_c, flight_after(q, v, P, plan.tf)[0], atol=1e-6)
