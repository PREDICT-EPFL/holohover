"""
Outer problem: choose the bounce sequence (Section 6), with the warm and cold
starts of Section 7.

A sequence B = (s, k) has first wall s (+1 = L, -1 = R) and k alternating
side-wall bounces; it scores iff the unfolded straight shot hits the mouth of the
goal image (virtual_goal: y_bar = 2 s k w with elastic walls, Section 4).

Every B keeps its own warm start; one sequence is never warm-started from
another's solution.

Each B is planned against every puck segment j < P.segments (model.puck_segments): j = 0 strikes before the
puck's next wall hit, j = 1 between that hit and the following one (one bounce of anticipation). A key is
(s, k, j), each with its own warm start; the cheapest valid key over all of them is chosen. When the puck
bounces, the j = 1 plans become j = 0 plans: every update re-keys the stored plans by the segment that holds
their impact time (rekey). All times handed to the NLP are relative to the current
planning instant t_now; plans store their absolute start time t0.

The sequences are therefore independent: an update that solves several of them
runs one task per sequence in the worker processes of nlp.pool, if started
(solve_pool), with results bit-identical to the serial solves.
"""

import time
from dataclasses import dataclass, field

import numpy as np

from .model import zoh_interval

REKEY_TOL = 0.1  # s: a stored plan whose impact time is this far outside every puck segment is dropped


#########################
### Bounce sequences  ###
#########################
def sequences(K, bounces=None, segments=1):
    """All sequences with at most K bounces, direct shot first, each against the puck segments j < segments:
    [(s, k, j)]. For K=2, segments=1 it returns [(0, 0, 0), (1, 1, 0), (-1, 1, 0), (1, 2, 0), (-1, 2, 0)];
    segments=2 adds the same with j = 1.
    bounces: only the sequences with exactly that many bounces (0: direct, 1: L and R, 2: LR and RL),
    None: all of them."""
    out = [(0, 0)]
    for k in range(1, K + 1):
        for s in (+1, -1):
            out.append((s, k))
    if bounces is not None:
        if not 0 <= bounces <= K:
            raise ValueError(f"bounces {bounces}: expected 0 to K = {K}")
        out = [(s, k) for s, k in out if k == bounces]
    return [(s, k, j) for j in range(segments) for s, k in out]


def label(s, k, j=0):
    """Return a string label for the sequence (s, k) against puck segment j.
    s = +1: first bounce on L, s = -1: first bounce on R, k = 0: direct shot; "+j" for a strike after the
    puck's j-th wall hit from now (e.g. "LR+1")."""
    name = "direct" if k == 0 else "".join("L" if s * (-1) ** i > 0 else "R" for i in range(k))
    return name + (f"+{j}" if j else "")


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
    key: tuple  # (s, k, j), j the puck segment of the impact (re-keyed as the puck bounces)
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

    @property
    def t_impact(self):
        return self.t0 + self.sol.tf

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
    Solve P(B) for one key (s, k, j), puck its segment j (model.PuckFlight; its spin w, if set, replaces
    spin's w_p), with t_lo <= t_f <= t_hi: warm start from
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
    goal = virtual_goal(*key[:2], P)
    if puck.w is not None:
        spin = (puck.w, spin[1])
    p = nlp.make_params(xR, u_prev, goal, puck.q, puck.v, spin, puck.pre, puck.t_start)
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
    def __init__(self, P, nlp, bounces=None):
        self.P = P
        self.nlp = nlp
        # bounces: only the sequences with that many bounces, None: all
        self.seqs = sequences(P.K, bounces, P.segments)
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
        needs the puck at x <= x_mid + r_p. Within a segment x(t) is monotone, so checking
        both ends is exact. Skips the costly infeasible solves (puck gone).
        """
        x_lo = puck.state_at(t_lo)[0][0]
        x_hi = puck.state_at(t_hi)[0][0]
        return min(x_lo, x_hi) <= self.P.x_mid + self.P.r_p

    def window(self, seg):
        """[t_lo, t_hi] of t_f on a puck segment: t_min <= t_f <= t_max, inside the segment (Section 5)."""
        return max(self.P.t_min, seg.t_start), min(self.P.t_max, seg.tau1)

    def segment_of(self, t_impact, t_now, segs):
        """(j, d): the puck segment j nearest to an absolute impact time and its distance d to it (0 inside),
        (None, inf) if none is within REKEY_TOL of it."""
        best = (None, np.inf)
        for j, seg in enumerate(segs):
            d = max(t_now + seg.t_start - t_impact, t_impact - (t_now + seg.tau1), 0.0)
            if d <= REKEY_TOL and d < best[1]:
                best = (j, d)
        return best

    def rekey(self, t_now, segs, extra=()):
        """Re-key the stored plans (and `extra` ones) by the segment holding their impact time: after a puck
        bounce, a (s, k, 1) plan is now (s, k, 0). Plans in no segment leave the store, and of two plans on one
        key the one nearer its segment stays."""
        dist = {}
        for plan in {id(p): p for p in [*self.store.values(), *self.candidates.values(), *extra]}.values():
            j, dist[id(plan)] = self.segment_of(plan.t_impact, t_now, segs)
            plan.key = None if j is None else (*plan.key[:2], j)
            plan.label = None if j is None else label(*plan.key)
        moved = {}
        for table in (self.store, self.candidates):
            entries = list(table.items())
            table.clear()
            for old, plan in entries:
                moved[old] = plan.key
                if plan.key is not None and (plan.key not in table or dist[id(plan)] < dist[id(table[plan.key])]):
                    table[plan.key] = plan
        if self.key_prev is not None:
            self.key_prev = moved.get(self.key_prev, self.key_prev)

    def _solve_keys(self, keys, t_now, xR, u_prev, segs, log, spin):
        """solve_sequence of every key on its puck segment: {key: (best Solution or None, t_spent, start)}, without
        the keys with no possible shot (log.skip says why when none has one). Several keys run in parallel in
        nlp.pool when started (log.parallel)."""
        tasks, skips = [], []
        for key in keys:
            j = key[2]
            if j >= len(segs):
                skips.append("wall")  # no such segment: the puck stops or scores before
                continue
            seg = segs[j]
            t_lo, t_hi = self.window(seg)
            if t_hi < t_lo:
                skips.append("wall")
                continue
            if not self._contact_possible(seg, t_lo, t_hi):
                skips.append("reach")
                continue
            plan = self.store.get(key)
            warm = (plan.sol, plan.t0) if plan is not None else None
            tasks.append((key, t_now, xR, u_prev, seg, t_lo, t_hi, warm, spin))
        if not tasks:
            log.skip = "reach" if "reach" in skips else "wall"
            return {}
        log.parallel = self.nlp.pool is not None and len(tasks) > 1
        if log.parallel:
            results = self.nlp.pool.map(solve_sequence, tasks)
        else:
            results = [solve_sequence(self.nlp, *task) for task in tasks]
        return dict(zip([task[0] for task in tasks], results))

    def update(self, t_now, xR, u_prev, puck, outer=True, commit=None, spin=(0.0, 0.0)):
        """
        One planning update. With outer=True every key is solved and the one with
        the lowest inner cost J*(B) is selected; otherwise only the current (or committed)
        key is re-solved. xR = (x, y, vx, vy), u_prev = (a_x, a_y), puck: the puck segments
        (model.puck_segments), or one PuckFlight for segment 0 only; commit: the committed Plan (re-keyed
        here), or None; spin = (w_p, w_R) the puck's and robot's spins (rad/s, already gated:
        model.gate_spin). Returns the chosen valid Plan or None.
        """
        t_start = time.perf_counter()
        log = SelectorLog(t=t_now, outer=outer)
        segs = list(puck) if isinstance(puck, (list, tuple)) else [puck]
        self.rekey(t_now, segs, extra=() if commit is None else (commit,))
        if commit is not None and commit.key is not None:
            keys, log.kind = [commit.key], "commit"
        elif outer or self.key_prev is None:
            keys, log.kind = list(self.seqs), "outer"
        else:
            keys, log.kind = [self.key_prev], "inner"

        results = self._solve_keys(keys, t_now, xR, u_prev, segs, log, tuple(spin))
        chosen = None
        for key in keys:
            sol, t_spent, start = results.get(key, (None, 0.0, None))
            if sol is None:
                self.candidates.pop(key, None)
                continue
            plan = Plan(key=key, label=label(*key), t0=t_now, sol=sol, t_spent=t_spent)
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
