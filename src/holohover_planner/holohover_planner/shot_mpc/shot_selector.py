"""
Outer problem: choose the bounce sequence (Section 6), with the warm and cold
starts of Section 7.

A sequence B = (s, k) has first wall s (+1 = L, -1 = R) and k alternating
side-wall bounces; it scores iff the unfolded straight shot hits the mouth of the
goal image (virtual_goal: y_bar = 2 s k w with elastic walls, Section 4).

Every B keeps its own warm start; one sequence is never warm-started from
another's solution. All times handed to the NLP are relative to the current
planning instant t_now; plans store their absolute start time t0.

The sequences are therefore independent: an update that solves several of them
runs one task per sequence in the worker processes of nlp.pool, if started
(solve_pool), with results bit-identical to the serial solves.
"""

import time
from dataclasses import dataclass, field

import numpy as np

from .model import zoh_interval


#########################
### Bounce sequences  ###
#########################
def sequences(K):
    """All sequences with at most K bounces, direct shot first: [(s, k)].
    for K=2 it return  [(0, 0), (1, 1), (-1, 1), (1, 2), (-1, 2)]"""
    out = [(0, 0)]
    for k in range(1, K + 1):
        for s in (+1, -1):
            out.append((s, k))
    return out


def label(s, k):
    """Return a string label for the sequence (s, k).
    s = +1: first bounce on L, s = -1: first bounce on R, k = 0: direct shot."""
    if k == 0:
        return "direct"
    return "".join("L" if s * (-1) ** j > 0 else "R" for j in range(k))


def virtual_goal(s, k, P):
    """
    The goal image after k bounces starting on wall s: (y_bar, h_bar), its centre and the half-width of
    its mouth for the puck centre (Section 4).

    A side-wall bounce keeps v_x and reverses v_y scaled by e_w, so past the j-th wall the puck's
    y-velocity is e_w^j that of the mirrored elastic flight, at every instant. Stretching y past the j-th
    mirrored wall by 1 / e_w^j makes the unfolded path straight again, with the same x(t):
        y_bar = s w (1 + 2 / e_w + ... + 2 / e_w^(k-1) + 1 / e_w^k),   h_bar = h_eff / e_w^k
    e.g. y_bar = 2 s k w and h_bar = h_eff for elastic walls (e_w = 1).

    Wall friction (model.wall_bounce, sliding): the i-th bounce also removes c_w |v_y| of v_x, with
    |v_y| = e_w^(i-1) dY/dt in the stretched coordinate Y. Both decay at gamma, so x lags the free flight
    by c_w sum_i e_w^(i-1) (Y - Y_i) after the bounces i, and at the goal centre (Y = Y_bar) by c_w G,
    a constant of B: the shot aimed at the goal centre aims at (x_bar, y_bar), x_bar = x_g + c_w G, and
    reaches it in the T_B of that unfolded shot. The mouth narrows with the angle, since the last cotangent
    |v_x / v_y| = (v_x - c_w S |v_y|) / (e_w^k |v_y|), S = sum_i e_w^(i-1): the aim row of ShotNLP is
        |aim| <= h_bar v_x - h_s v_y,   h_s = s h_bar c_w S
    Exact while every bounce slides (|v_x| > 3 mu_w (1 + e_w) |v_y|, at most ~68 deg from the x axis).

    The later bounces slide forward while v_x >= beta |v_y| (docs/puck_collision_models.md, Section 5),
        beta = c_w (1 + e_w + ... + e_w^(k-2)) + lam e_w^(k-1),   lam = 3 mu_w (1 + e_w)
    for the k-th (the strictest); the first bounce depends on the hit's spin (ShotNLP's regime rows).

    Returns (y_bar, h_bar, x_bar, h_s, s, beta); (0, h_eff, x_g, 0, 0, 0) for the direct shot, beta 0 for k = 1.
    """
    if k == 0:
        return 0.0, P.h_eff, P.x_g, 0.0, 0, 0.0
    e = P.e_w
    stretch = sum(2 / e**j for j in range(1, k)) + 1 / e**k
    hbar = P.h_eff / e**k
    # Y_bar - Y_i: stretched y from the i-th bounce to the goal centre
    to_goal = [P.w * (sum(2 / e**m for m in range(i, k)) + 1 / e**k) for i in range(1, k + 1)]
    G = sum(e ** (i - 1) * d for i, d in enumerate(to_goal, start=1))
    S = sum(e ** (i - 1) for i in range(1, k + 1))
    lam = 3 * P.mu_w * (1 + e)
    beta = P.c_w * sum(e**j for j in range(k - 1)) + lam * e ** (k - 1) if k >= 2 else 0.0
    return s * P.w * (1 + stretch), hbar, P.x_g + P.c_w * G, s * hbar * P.c_w * S, s, beta


#############
### Plan  ###
#############
@dataclass
class Plan:
    key: tuple  # (s, k)
    label: str
    t0: float  # absolute time of node 0
    sol: object  # shot_nlp.Solution; sol.cost, the inner cost J*(B), is the selection criterion (Section 6)
    t_spent: float = 0.0  # wall time of all solves that produced this plan

    @property
    def tf(self):
        return self.sol.tf

    @property
    def dt(self):
        return self.sol.tf / self.sol.U.shape[1]

    def remaining(self, t):
        return self.t0 + self.sol.tf - t

    def input_at(self, t):
        """ZOH input (a_x, a_y) of the plan at absolute time(s) t (last input after t_f)."""
        k = zoh_interval(np.asarray(t, dtype=float) - self.t0, self.dt, self.sol.U.shape[1])
        return self.sol.U[:, k]


@dataclass
class SelectorLog:
    t: float
    outer: bool
    # label -> (valid, cost, tf, t_spent, iters, cold, start); start: solve_sequence
    results: dict = field(default_factory=dict)
    chosen: str = None
    t_total: float = 0.0  # sum of the solve times
    t_wall: float = 0.0  # wall time of the update: less than t_total when the sequences run in parallel
    kind: str = None  # "outer": every sequence, "inner": B* only, "commit": the committed B* near impact
    parallel: bool = False  # sequences solved at once in the worker processes, else one after the other
    # Why no sequence was solved: "wall" (the puck hits a wall before t_min) or "reach" (it stays out of
    # our half until min(t_max, tau1)); None when they were
    skip: str = None


##########################
### One sequence P(B)  ###
##########################
def solve_sequence(nlp, key, t_now, xR, u_prev, puck, t_lo, t_hi, warm, spin=(0.0, 0.0)):
    """
    Solve P(B) for one B = (s, k), with t_lo <= t_f <= t_hi: warm start from
    warm = (Solution, t0) of B's stored plan if there is one; if not, or if it fails,
    cold starts with t_f seeds, keeping the cheapest valid one. spin: (w_p, w_R) of ShotNLP.make_params. Returns (best Solution
    or None, wall time of all its solves, start), start being "warm", "cold" or "warm+cold"
    (the warm start failed) for the solves run (None if none). Free of selector state,
    so that it can run in a worker process (solve_pool).
    """
    P = nlp.P
    best = None
    t_spent = 0.0  # all solves for this key, including every cold seed
    start = None
    goal = virtual_goal(*key, P)
    p = nlp.make_params(xR, u_prev, goal, puck.q, puck.v, spin)
    if warm is not None:
        sol, t0 = warm
        w0 = nlp.warm_guess(sol, t_now - t0, xR, t_lo, t_hi)
        best = nlp.solve(nlp.init_slacks(w0, p), p, t_lo, t_hi, cold=False)
        t_spent += best.t_wall
        start = "warm"

    if best is None or not best.valid:
        start = "cold" if start is None else "warm+cold"
        n_seeds = max(1, P.n_tf_seeds)
        seeds = np.linspace(t_lo, t_hi, n_seeds + 2)[1:-1] if n_seeds > 1 else [0.5 * (t_lo + t_hi)]
        for tf0 in seeds:
            w0 = nlp.init_slacks(nlp.cold_guess(xR, puck, goal, tf0, spin), p)
            sol = nlp.solve(w0, p, t_lo, t_hi, cold=True)
            t_spent += sol.t_wall
            if best is None or (sol.valid and (not best.valid or sol.cost < best.cost)):
                best = sol
    return best, t_spent, start


################
### Selector ###
################
class ShotSelector:
    def __init__(self, P, nlp):
        self.P = P
        self.nlp = nlp
        self.seqs = sequences(P.K)
        self.store = {}  # (s, k) -> Plan (last valid)
        self.candidates = {}  # (s, k) -> Plan of the latest solve, valid or not (visualisation)
        self.key_prev = None
        self.logs = []

    def reset(self):
        self.store.clear()
        self.candidates.clear()
        self.key_prev = None

    def _contact_possible(self, puck, t_lo, t_hi):
        """
        Necessary condition for any shot: with the whole robot in its own half, contact
        needs the puck at x <= x_mid + r_p. Before tau1 x(t) is monotone, so checking
        both ends is exact. Skips the costly infeasible solves (puck gone).
        """
        x_lo = puck.state_at(t_lo)[0][0]
        x_hi = puck.state_at(t_hi)[0][0]
        return min(x_lo, x_hi) <= self.P.x_mid + self.P.r_p

    def _solve_keys(self, keys, t_now, xR, u_prev, puck, log, spin):
        """solve_sequence of every key: {key: (best Solution or None, t_spent, start)}, empty if no shot
        is possible (log.skip says why). Several keys run in parallel in nlp.pool when started (log.parallel)."""
        # t_min <= t_f <= min(t_max, tau1): strike before the puck's next wall hit (Section 5)
        t_lo, t_hi = self.P.t_min, min(self.P.t_max, puck.tau1)
        if t_hi < t_lo:
            log.skip = "wall"
            return {}
        if not self._contact_possible(puck, t_lo, t_hi):
            log.skip = "reach"
            return {}
        tasks = []
        for key in keys:
            plan = self.store.get(key)
            warm = (plan.sol, plan.t0) if plan is not None else None
            tasks.append((key, t_now, xR, u_prev, puck, t_lo, t_hi, warm, spin))
        log.parallel = self.nlp.pool is not None and len(tasks) > 1
        if log.parallel:
            results = self.nlp.pool.map(solve_sequence, tasks)
        else:
            results = [solve_sequence(self.nlp, *task) for task in tasks]
        return dict(zip(keys, results))

    def update(self, t_now, xR, u_prev, puck, outer=True, commit_key=None, spin=(0.0, 0.0)):
        """
        One planning update. With outer=True every sequence is solved and the one with
        the lowest inner cost J*(B) is selected; otherwise only the current (or committed)
        sequence is re-solved. xR = (x, y, vx, vy), u_prev = (a_x, a_y), puck: PuckFlight,
        spin = (w_p, w_R) the puck's and robot's spins (rad/s, already gated: model.gate_spin).
        Returns the chosen valid Plan or None.
        """
        t_start = time.perf_counter()
        log = SelectorLog(t=t_now, outer=outer)
        if commit_key is not None:
            keys, log.kind = [commit_key], "commit"
        elif outer or self.key_prev is None:
            keys, log.kind = list(self.seqs), "outer"
        else:
            keys, log.kind = [self.key_prev], "inner"

        results = self._solve_keys(keys, t_now, xR, u_prev, puck, log, tuple(spin))
        chosen = None
        for key in keys:
            sol, t_spent, start = results.get(key, (None, 0.0, None))
            if sol is None:
                self.candidates.pop(key, None)
                continue
            s, k = key
            plan = Plan(key=key, label=label(s, k), t0=t_now, sol=sol, t_spent=t_spent)
            if sol.valid:
                self.store[key] = plan
            self.candidates[key] = plan
            log.results[plan.label] = (sol.valid, sol.cost, sol.tf, plan.t_spent, sol.iters, sol.cold, start)
            log.t_total += plan.t_spent
            if sol.valid and (chosen is None or sol.cost < chosen.sol.cost):
                chosen = plan

        if chosen is not None:
            self.key_prev = chosen.key
            log.chosen = chosen.label
        log.t_wall = time.perf_counter() - t_start
        self.logs.append(log)
        return chosen
