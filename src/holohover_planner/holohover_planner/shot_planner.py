"""
The shot MPC planner without ROS: the ROS node (shot_planner_node.py) and python-sim
(holohover_simulator/python-sim) both run this class. States and plans are in the table frame,
times in s.

    planner = ShotPlanner(P, Frame(P, "left"), nlp)
    plans = planner.tick(t, robot, puck)     # at shot_mpc.rates.inner_hz: a PlanSet, or None
    plans = planner.on_contact(t)            # a robot-puck contact: the PlanSet with no plan, or None
    planner.reset()                          # a new episode: start afresh at the next tick

Each tick re-solves the bounce sequence of the plan being followed (inner update); every
inner_hz / outer_hz ticks all sequences are re-solved and the cheapest valid one is chosen (outer
update). Without a plan, only the outer updates run. Closer than t_commit to the impact the
sequence is committed, closer than t_stop_replan the plan is no longer re-solved, and a plan whose
impact passed by more than plan_expiry is dropped.

Every bounce sequence is planned against the puck's next P.segments flight segments (shot_selector): with 2,
also a strike after the puck's next wall hit, so the robot moves early on a puck that bounces before it is in reach.

A plan starts at the tick's time t (its candidates' t0), from the robot and puck states advanced
from their stamps to t with the planner's models: the robot under the inputs of the plan being
followed (the last input without one), the puck in free flight with its wall bounces. Their spins
(Body.w) are held as measured, gated by spin_gate (model.gate_spin), and enter the impact's friction.

A contact drops the plan and the warm starts at the next tick and pauses the planning for
contact_cooldown. on_contact and reset may run in another thread than tick (the node's callbacks):
they only set flags, and a tick whose solve overlaps a contact discards its result.
"""

from dataclasses import dataclass

import numpy as np

from .shot_mpc.model import discrete_matrices, flight_after, gate_spin, puck_segments, zoh_interval
from .shot_mpc.shot_selector import ShotSelector, label


@dataclass
class Body:
    """A body's measured state at time t, table frame: position (x, y), velocity (vx, vy) and spin w
    (rad/s, counterclockwise; 0 if not measured)."""
    t: float
    x: float
    y: float
    vx: float
    vy: float
    w: float = 0.0


@dataclass
class Candidate:
    """One bounce sequence's plan, table frame: the states (x, y, vx, vy) at the N + 1 nodes
    t0 + k tf / N up to the impact, and the acceleration (a_x, a_y) held on each of the N intervals."""
    label: str
    cost: float
    t0: float
    tf: float
    states: np.ndarray  # (N + 1, 4)
    acc: np.ndarray  # (N, 2)
    impact_puck: np.ndarray  # (2,) puck position at the impact
    puck_velocity: np.ndarray  # (2,) puck velocity right after the impact


@dataclass
class PlanSet:
    """What the planner publishes after an update: one entry per bounce sequence, in the order of
    labels (None: no valid plan), and the index of the plan to follow (-1: none)."""
    labels: list
    candidates: list
    chosen: int = -1

    @property
    def plan(self):
        """The candidate to follow, or None."""
        return self.candidates[self.chosen] if self.chosen >= 0 else None


def advance(x, t_from, t_to, plan, u_hold, gamma):
    """Robot state (x, y, vx, vy), planner frame, at t_to from x at t_from: under the ZOH inputs of plan
    (shot_selector.Plan: its first input before its t0, its last one after its impact), or under u_hold
    without a plan. x itself if t_to <= t_from."""
    t = t_from
    while t_to - t > 1e-12:
        if plan is None:
            u, end = u_hold, t_to
        else:
            N = plan.sol.U.shape[1]
            k = int(zoh_interval(t - plan.t0, plan.dt, N))
            end = plan.t0 + (k + 1) * plan.dt if k < N - 1 else t_to
            if end <= t:  # t on a node, rounded down: the next interval
                k = min(k + 1, N - 1)
                end = plan.t0 + (k + 1) * plan.dt if k < N - 1 else t_to
            u, end = plan.sol.U[:, k], min(end, t_to)
        A_d, B_d = discrete_matrices(end - t, gamma)
        x = A_d @ x + B_d @ u
        t = end
    return x


def candidates(selector, plan):
    """[(label, shot_selector.Plan or None)], one per sequence of the selector in its order: the plan
    being followed for its sequence, otherwise the sequence's latest solve if valid, otherwise None. A
    sequence not re-solved at an inner update keeps its result (and its t0) from the last outer update."""
    out = []
    for key in selector.seqs:
        if plan is not None and plan.key == key:
            entry = plan
        else:
            entry = selector.candidates.get(key)
            if entry is not None and not entry.sol.valid:
                entry = None
        out.append((label(*key), entry))
    return out


class ShotPlanner:
    def __init__(self, P, frame, nlp, max_state_age=np.inf, log=None, bounces=None, max_puck_age=None):
        """P: ShotParams. frame: params.Frame (the attacked goal). nlp: ShotNLP, shared by planners
        (python-sim builds one per process). max_state_age: s, no planning from older robot states.
        max_puck_age: s, the same for the puck (None: max_state_age), whose state is carried to the tick by
        its free flight (flight_after, wall bounces included): planning goes on through OptiTrack dropouts.
        log: callable(str) for the plan switches and drops, None for silence.
        bounces: plan only the shots with that many wall bounces (0, 1 or 2), None: the cheapest of all."""
        self.P, self.frame = P, frame
        self.selector = ShotSelector(P, nlp, bounces)
        self.labels = [label(*seq) for seq in self.selector.seqs]
        self.outer_every = max(1, int(round(P.inner_hz / P.outer_hz)))
        self.max_state_age = max_state_age
        self.max_puck_age = max_state_age if max_puck_age is None else max_puck_age
        self.log = log or (lambda message: None)

        self.plan = None  # the plan to follow (shot_selector.Plan), planner frame
        self.adopted = None  # the plan adopted by the last tick (a new solve), else None
        self.ticks = 0
        self.attack_after = -np.inf  # end of the contact cooldown
        self.contact_pending = False  # a contact the next tick has not handled yet
        self.reset_pending = False  # a reset the next tick has not handled yet
        self.drops = 0  # plans dropped so far (contact, expiry, reset): a tick may drop one and adopt another

    def none(self):
        """The PlanSet with no plan and no candidates."""
        return PlanSet(self.labels, [None] * len(self.labels))

    def on_contact(self, t):
        """A robot-puck contact at time t: the PlanSet to publish (no plan), or None for a contact
        during the cooldown of an earlier one (ignored)."""
        if t < self.attack_after:
            return None
        self.attack_after = t + self.P.contact_cooldown
        self.contact_pending = True
        return self.none()

    def reset(self):
        """Start afresh at the next tick (a new episode): no plan, no warm starts, no cooldown, and that
        tick an outer update."""
        self.reset_pending = True

    def tick(self, t, robot, puck, u_prev=None):
        """One planning tick at time t from the latest robot and puck states (Body, or None if none
        yet). u_prev: the last applied acceleration (a_x, a_y), table frame; None: the plan's own input
        at t (zero without a plan). Returns the PlanSet to publish, or None if nothing changed."""
        P = self.P
        if self.reset_pending:
            self.reset_pending = self.contact_pending = False
            self.reset_plan()
            self.attack_after = -np.inf
            self.ticks = 0
        outer_tick = self.ticks % self.outer_every == 0
        self.ticks += 1
        self.adopted = None
        out = None

        if self.contact_pending:
            self.contact_pending = False
            self.reset_plan()
        if self.plan is not None and self.plan.remaining(t) < -P.plan_expiry:
            self.log(f"t={t:.2f}s plan {self.plan.label} expired without contact")
            self.reset_plan()
            out = self.none()

        fresh = (robot is not None and puck is not None
                 and t - robot.t <= self.max_state_age and t - puck.t <= self.max_puck_age)
        if fresh and t >= self.attack_after and (self.plan is not None or outer_tick):
            out = self.update(t, robot, puck, u_prev, outer_tick) or out
        return out

    def update(self, t, robot, puck, u_prev, outer_tick):
        P, fr = self.P, self.frame
        remaining = self.plan.remaining(t) if self.plan is not None else np.inf
        if remaining <= P.t_stop_replan:
            return None
        if u_prev is None:
            u_prev = self.plan.input_at(t) if self.plan is not None else np.zeros(2)
        else:
            u_prev = fr.vec_to_planner(u_prev)
        # The states at t, planner frame: the robot under the plan's inputs (u_prev without a plan), the puck
        # in free flight
        xR = np.concatenate([fr.pos_to_planner([robot.x, robot.y]), fr.vec_to_planner([robot.vx, robot.vy])])
        xR = advance(xR, robot.t, t, self.plan, u_prev, P.gamma)
        q, v = flight_after(fr.pos_to_planner([puck.x, puck.y]), fr.vec_to_planner([puck.vx, puck.vy]), P,
                            max(t - puck.t, 0.0))

        committed = self.plan is not None and remaining < P.t_commit
        spin = (gate_spin(puck.w, P), gate_spin(robot.w, P))  # the same in both frames (Frame: rotation by pi)
        segs = puck_segments(q, v, P, P.segments, spin[0])
        new = self.selector.update(t, xR, u_prev, segs, outer=outer_tick or self.plan is None,
                                   commit=self.plan if committed else None, spin=spin)
        if self.contact_pending:  # a contact during the solve: the plans are stale
            return None
        if new is None and self.plan is not None and self.plan.key is None:  # re-keyed out of every puck segment
            self.log(f"t={t:.2f}s plan dropped: its impact is off the puck's predicted path")
            self.reset_plan()
        if new is not None:
            if self.plan is None or new.key != self.plan.key:
                sol = new.sol
                self.log(f"t={t:.2f}s plan {new.label}: tf={new.tf:.3f}s cost={sol.cost:.3f} "
                         f"({'cold' if sol.cold else 'warm'}, {sol.iters} it, {1e3 * new.t_spent:.1f} ms)")
            self.plan = self.adopted = new
        return self.plan_set()

    def reset_plan(self):
        if self.plan is not None:
            self.drops += 1
        self.plan = None
        self.selector.reset()

    def plan_set(self):
        """Every sequence's candidate, and the plan to follow."""
        entries = candidates(self.selector, self.plan)
        chosen = next((i for i, (_, plan) in enumerate(entries) if plan is self.plan), -1) if self.plan else -1
        return PlanSet(self.labels, [None if plan is None else self.candidate(name, plan) for name, plan in entries],
                       chosen)

    def candidate(self, name, plan):
        """A shot_selector.Plan as a Candidate, table frame."""
        sol, fr = plan.sol, self.frame
        return Candidate(
            label=name, cost=float(plan.sol.cost), t0=float(plan.t0), tf=float(plan.tf),
            states=np.hstack([fr.pos_to_table(sol.X[0:2].T), fr.vec_to_table(sol.X[2:4].T)]),
            acc=fr.vec_to_table(sol.U.T),
            impact_puck=fr.pos_to_table(sol.p_c), puck_velocity=fr.vec_to_table(sol.vp),
        )
