"""
Prediction model shared by the planner, the tracker and the display, in the planner frame.

- Damped free flight (Section 1): from (q, v) the puck moves as
      p(t) = q + v * phi(t),   v(t) = v * exp(-gamma t)
  with phi(t) = (1 - exp(-gamma t)) / gamma (-> t for gamma -> 0).
- Exact ZOH map of the robot double integrator with viscous friction (Section 2).
- Impulsive robot-puck impact with restitution and Coulomb friction (Section 3).
- Puck prediction up to the first wall hit tau1, its later segments (puck_segments), and the drawn puck paths.

The flight, ZOH and impact functions use only elementwise operations, so they work
on numpy arrays and on CasADi symbols alike.
"""

from dataclasses import dataclass

import numpy as np
import casadi as ca

GAMMA_EPS = 1e-9
CLIP_SMOOTH = 2e-3  # m/s, rounding of the friction cap (impact): at most CLIP_SMOOTH / 2 off, ~0.06 deg / v_n[m/s]


def _symbolic(*xs):
    return any(isinstance(x, (ca.SX, ca.MX, ca.DM)) for x in xs)


def _exp(x):
    return ca.exp(x) if _symbolic(x) else np.exp(x)


def _vec2(x, y):
    return ca.vertcat(x, y) if _symbolic(x, y) else np.array([x, y], dtype=float).ravel()


#####################
### Free flight   ###
#####################
def flight_phi(t, gamma):
    """Distance factor of the damped free flight; works on floats, arrays and CasADi."""
    if gamma < GAMMA_EPS:
        return t
    return (1 - _exp(-gamma * t)) / gamma


def flight_decay(t, gamma):
    if gamma < GAMMA_EPS:
        return 1 + 0 * t
    return _exp(-gamma * t)


def free_flight(q, v, t, gamma):
    """Position and velocity at time t of a puck in free flight from (q, v)."""
    return q + v * flight_phi(t, gamma), v * flight_decay(t, gamma)


def hit_time(c, q, v, gamma):
    """Time for a coordinate at q moving with v to reach c (inf if it never does)."""
    d = c - q
    if v == 0.0 or d * v <= 0.0:
        return np.inf
    if gamma < GAMMA_EPS:
        return d / v
    arg = 1.0 - gamma * d / v
    if arg <= 0.0:
        return np.inf  # the puck stops before reaching the wall
    return -np.log(arg) / gamma


#################
### ZOH map   ###
#################
def zoh_coefficients(dt, gamma):
    """
    (e1, a, b) of the exact ZOH map p+ = p + a v + b u, v+ = e1 v + a u (Section 2).

    a = (1 - e^{-x}) / gamma and b = (dt - a) / gamma with x = gamma dt. The closed form of
    b cancels for small x: its absolute error is about 1e-16 / gamma^2, negligible for
    gamma >= 1e-3 (below that, use gamma = 0).
    """
    if gamma < GAMMA_EPS:
        return 1 + 0 * dt, dt, 0.5 * dt**2
    e1 = flight_decay(dt, gamma) # exp(-gamma * t)
    a = (1 - e1) / gamma # called beta(s) in the explanation document.
    b = (dt - a) / gamma
    return e1, a, b


def zoh_interval(s, dt, N):
    """Index of the ZOH interval holding time s (since node 0) on a grid of N intervals of
    length dt; times before the grid get the first interval, at or after its end the last."""
    return np.clip(np.floor(s / dt).astype(int), 0, N - 1)


def discrete_matrices(dt, gamma, axes=2):
    """
    A_d, B_d of the robot double integrator with viscous friction, state (p, v):
        x+ = A_d x + B_d u,   A_d = [[I, a I], [0, e1 I]],   B_d = [[b I], [a I]]
    axes = 2 is the planner's (x, y); the tracker adds the heading (axes = 3).

    Numpy for a numeric dt, CasADi SX for a symbolic one. The SX zero blocks are
    structural, so A_d x + B_d u builds the same expressions as writing its rows out
    with the coefficients.
    """
    e1, a, b = zoh_coefficients(dt, gamma)
    if _symbolic(dt):
        I = ca.SX.eye(axes)
        A = ca.blockcat([[I, a * I], [ca.SX(axes, axes), e1 * I]])
        B = ca.vertcat(b * I, a * I)
        return A, B
    I = np.eye(axes)
    A = np.block([[I, a * I], [np.zeros((axes, axes)), e1 * I]])
    B = np.vstack([b * I, a * I])
    return A, B


##############
### Impact ###
##############
def smooth_clip(x, a, delta=CLIP_SMOOTH):
    """clip(x, -a, a) with its corners rounded over ~delta, twice differentiable; 0 for a = 0."""
    sqrt = ca.sqrt if _symbolic(x, a) else np.sqrt
    return 0.5 * (sqrt((x + a) ** 2 + delta**2) - sqrt((x - a) ** 2 + delta**2))


def impact(v_R, v_p, n, kap, mass_ratio, mu=0.0, e=0.0, slip=0.0):
    """
    Robot-puck impact along the contact normal n, with Coulomb friction; returns (v_n, v_p_plus, v_R_plus).

        v_n  = (v_R - v_p) . n,   u_t = (v_R - v_p) . t + slip,   t = n turned by +90 deg
        slip = r_R w_R + r_p w_p (spin_slip): the spins' share of the sliding speed at the contact point
        f    = clip(u_t / (3 (1 + e)), -mu v_n, mu v_n)
        v_p+ = v_p + kappa (v_n n + f t)
        v_R+ = v_R - kappa (m_p / m_R) (v_n n + f t),   kappa = (1 + e) m_R / (m_R + m_p)

    The normal impulse gives the restitution e. The tangential one is the impulse that stops the sliding at
    the contact point (with both discs free to spin, I = m r^2 / 2, a third of what a pure translation would
    need), capped by friction at mu times the normal one: Box2D's contact of two discs. The clip is smooth_clip,
    for the NLP. mu = 0: frictionless, v_p+ = v_p + kappa v_n n.

    mass_ratio = m_p / m_R; kappa, mu and e are ShotParams.kappa, .mu and .e.
    """
    v_n = (v_R[0] - v_p[0]) * n[0] + (v_R[1] - v_p[1]) * n[1]
    if mu == 0.0:
        v_p_plus = _vec2(v_p[0] + kap * v_n * n[0], v_p[1] + kap * v_n * n[1])
        v_R_plus = _vec2(v_R[0] - kap * mass_ratio * v_n * n[0], v_R[1] - kap * mass_ratio * v_n * n[1])
        return v_n, v_p_plus, v_R_plus
    u_t = -(v_R[0] - v_p[0]) * n[1] + (v_R[1] - v_p[1]) * n[0] + slip
    f = smooth_clip(u_t / (3 * (1 + e)), mu * v_n)
    j_x, j_y = v_n * n[0] - f * n[1], v_n * n[1] + f * n[0]  # v_n n + f t
    v_p_plus = _vec2(v_p[0] + kap * j_x, v_p[1] + kap * j_y)
    v_R_plus = _vec2(v_R[0] - kap * mass_ratio * j_x, v_R[1] - kap * mass_ratio * j_y)
    return v_n, v_p_plus, v_R_plus


def spin_slip(w_p, w_R, P):
    """The spins' share of the sliding speed (robot minus puck) along t at the contact point: the robot's
    contact point r_R n moves by w_R r_R t, the puck's -r_p n by -w_p r_p t (w: rad/s, counterclockwise;
    the same in the table and planner frames, a rotation by pi or a translation)."""
    return P.r_R * w_R + P.r_p * w_p


def gate_spin(w, P):
    """A measured spin as the planner uses it: 0 if spin_gate is 0 (spin off) or |w| above it (an OptiTrack
    orientation flip: the puck EKF spikes to 25-160 rad/s, real spins stay under ~18)."""
    return float(w) if P.spin_gate > 0 and abs(w) <= P.spin_gate else 0.0


def invert(sigma, d, v_p_minus, kap):
    """
    Contact normal and closing speed that send the puck along unit d at speed sigma, frictionless (the
    cold guess's: friction turns the puck by at most atan(mu)).

    Requiring v_p+ = sigma d gives kappa v_n n = sigma d - v_p-.
    Returns (n, v_n, phi) with v_n > 0 by construction.
    """
    diff = sigma * np.asarray(d, dtype=float) - np.asarray(v_p_minus, dtype=float)
    norm = np.linalg.norm(diff)
    n = diff / norm
    return n, norm / kap, float(np.arctan2(n[1], n[0]))


########################
### Puck prediction  ###
########################
@dataclass
class PuckFlight:
    """Free flight from the puck state (q, v) at time 0, valid until the first wall hit tau1.
    The planner only strikes before tau1.

    A later segment of the bounce path (puck_segments) is valid on [t_start, tau1] only: (q, v) is then the
    virtual state at time 0 whose free flight is the puck's after its wall bounce at t_start, and pre the
    puck's real flight (q, v) before it, for the NLP's puck avoidance. w: the puck's spin on the segment
    (None: the measured one)."""

    q: np.ndarray  # (2,) position at time 0
    v: np.ndarray  # (2,) velocity at time 0
    tau1: float  # first wall hit, inf if the puck stops before any wall
    wall: str  # wall hit at tau1: 'L', 'R', 'near' (our end), 'far' (opponent end); None if none
    gamma: float
    t_start: float = 0.0  # the segment starts at this wall bounce (0: now)
    pre: tuple = None  # (q, v) of the real flight before t_start, None for the first segment
    w: float = None  # puck spin on the segment, rad/s; None: the measured one

    def state_at(self, t):
        return free_flight(self.q, self.v, t, self.gamma)


def predict(q0, v0, P):
    """
    Puck flight from the measured state. Side walls are at y = +-w, our end wall at
    x = r_p and the opponent end wall at x = x_g (puck centre); the puck moves toward
    at most one side wall and one end wall, so tau1 = min(tau_side, tau_end).
    """
    # A collision's position correction can leave the puck marginally outside the effective walls
    q = np.array([np.clip(q0[0], P.r_p, P.x_g), np.clip(q0[1], -P.w, P.w)], dtype=float)
    v = np.array(v0, dtype=float)
    hits = [
        (hit_time(P.w, q[1], v[1], P.gamma_p), "L"),
        (hit_time(-P.w, q[1], v[1], P.gamma_p), "R"),
        (hit_time(P.x_g, q[0], v[0], P.gamma_p), "far"),
        (hit_time(P.r_p, q[0], v[0], P.gamma_p), "near"), # r_p is the effective wall for the puck centre, not the real wall at x = 0
    ]
    tau1, wall = min(hits, key=lambda hit: hit[0])
    return PuckFlight(q=q, v=v, tau1=tau1, wall=wall if np.isfinite(tau1) else None, gamma=P.gamma_p)


##########################
### Drawn puck paths   ###
##########################
# Normal n towards the puck of each wall, planner frame; t = z x n
_WALL_NORMALS = {"L": (0.0, -1.0), "R": (0.0, 1.0), "near": (1.0, 0.0), "far": (-1.0, 0.0)}


def wall_bounce(v, wall, P, w=None):
    """
    Puck velocity just after a bounce on `wall`: the simulator's friction_restitution law
    (simulator_collisions.hpp walton_impact) for a disc (kappa = I / (m r^2) = 1/2):
        u_t = v_t - r w,   du = -sign(u_t) (1 + e_t) min(|u_t|, 3 mu (1 + e_w) |v_n|)
        v_n' = -e_w v_n,   v_t' = v_t + du / 3,   w' = w - 2 du / (3 r)
    Sliding (|u_t| above the cap) removes c_w |v_n| of tangential speed, whatever the angle.
    w None: the puck's spin taken as 0, and only v' returned; otherwise (v', w').
    """
    n = np.array(_WALL_NORMALS[wall])
    t = np.array([-n[1], n[0]])
    v = np.array(v, dtype=float)
    v_n, v_t = v @ n, v @ t
    slip = v_t - P.r_p * (w or 0.0)
    du = -np.sign(slip) * (1 + P.e_t_w) * min(abs(slip), 3 * P.mu_w * (1 + P.e_w) * abs(v_n))
    v_out = -P.e_w * v_n * n + (v_t + du / 3) * t
    if w is None:
        return v_out
    return v_out, w - 2 * du / (3 * P.r_p)


def puck_segments(q0, v0, P, n, w=0.0):
    """
    The first n segments of the puck's bounce path, as PuckFlights in time from now: segment 0 is
    predict(q0, v0), segment j the flight between the j-th and the (j+1)-th wall hit. Each later
    one's (q, v) is the virtual state at time 0 of the post-bounce flight: from the bounce state (q_b, v_b)
    at t_b, q_b + v_b phi(t - t_b) = q + v phi(t) for all t with
        v = v_b exp(gamma t_b),   q = q_b - v phi(t_b)
    (phi(t) - phi(t_b) = exp(-gamma t_b) phi(t - t_b)), so the NLP plans a strike after the bounce as one
    before it. Stops at a goal and when the puck stops before a wall. w: the puck's spin now, carried
    through the bounces (wall_bounce).
    """
    g = P.gamma_p
    first = predict(q0, v0, P)
    first.w = w
    out = [first]
    while len(out) < n:
        seg = out[-1]
        if not np.isfinite(seg.tau1):
            break
        q_b, v_b = seg.state_at(seg.tau1)
        if seg.wall in ("near", "far") and abs(q_b[1]) <= P.h:
            break  # a goal
        v_b, w_b = wall_bounce(v_b, seg.wall, P, seg.w)
        nxt = predict(q_b, v_b, P)  # in time from the bounce
        v = v_b / flight_decay(seg.tau1, g)
        q = nxt.q - v * flight_phi(seg.tau1, g)
        out.append(PuckFlight(q=q, v=v, tau1=seg.tau1 + nxt.tau1, wall=nxt.wall, gamma=g, t_start=seg.tau1,
                              pre=(seg.q, seg.v), w=w_b))
    return out


def _bounces(q0, v0, P, t_end, max_hits):
    """bounce_path's walk, with the velocity at the last vertex."""
    flight = predict(q0, v0, P)
    points, hits = [flight.q], []
    for _ in range(max_hits):
        if flight.tau1 > t_end:
            break
        t_end -= flight.tau1
        q, v = flight.state_at(flight.tau1)
        points.append(q)
        if flight.wall in ("near", "far") and abs(q[1]) <= P.h:
            hits.append("goal_for" if flight.wall == "far" else "goal_against")
            return np.array(points), hits, v * flight_decay(t_end, P.gamma_p)
        hits.append(flight.wall)
        flight = predict(q, wall_bounce(v, flight.wall, P), P)
    q, v = flight.state_at(t_end)
    points.append(q)
    return np.array(points), hits, v


def bounce_path(q0, v0, P, t_end, max_hits=30):
    """
    Vertices of the free puck path from now to t_end, for display and tests: the start,
    every wall hit, and the position at t_end. Chains predict() through the wall
    bounces (wall_bounce); crossing an end wall inside the mouth (|y| <= h, the
    simulator's scoring rule on the puck centre) ends the path there.

    Returns (points (n, 2), hits): hits[j] names vertex j + 1, one of 'L', 'R', 'near',
    'far', 'goal_for' or 'goal_against'. The last vertex has no entry unless it is a goal.
    """
    points, hits, _ = _bounces(q0, v0, P, t_end, max_hits)
    return points, hits


def flight_after(q0, v0, P, t):
    """Puck position and velocity t after (q0, v0): the free flight of bounce_path with its wall
    bounces (a puck entering a goal stops on the goal line)."""
    points, _, v = _bounces(q0, v0, P, t, 30)
    return points[-1], v
