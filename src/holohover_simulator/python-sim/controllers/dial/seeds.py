"""
Extra initial guesses ("seeds") for DIAL's plans from DEF (config dial.seeds), besides its own
initial_plan ("dial"). Each seed is (tf, knots): the impact time and the input spline's K+1 knot
values (world-frame forces at knot_times * tf, the first one kept by every sample). DIAL then
spreads dial.Nw / len(seeds) samples around each seed and keeps the best plan (controller.py).

    windup     back up along the shot line, then accelerate through the impact point: gives the
               robot a run-up when the puck is close to it
    shot_cold  shot_mpc's cold-start guesses (holohover_planner ShotNLP.cold_guess), one per bounce
               sequence: virtual-goal aim, inverted impact and a Hermite cubic from the robot's
               state to the impact state, at the middle of shot_mpc's impact-time window
"""

import numpy as np

WINDUP_LENGTH = 0.2  # m of run-up behind the impact point (less if the table is shorter)
WINDUP_ACC = 0.8  # share of the acceleration limit used for the run-up
WINDUP_MIN_T1 = 0.15  # s, shortest time to reach the back point


def hermite(p0, v0, pf, vf, T, s):
    """Position, velocity and acceleration of the cubic Hermite from (p0, v0) to (pf, vf) over T at
    normalised times s (shot_nlp.cold_guess's)."""
    s = np.asarray(s, dtype=float)[:, None]
    pos = ((2 * s**3 - 3 * s**2 + 1) * p0 + (s**3 - 2 * s**2 + s) * T * v0
           + (3 * s**2 - 2 * s**3) * pf + (s**3 - s**2) * T * vf)
    vel = ((6 * s**2 - 6 * s) * p0 + (3 * s**2 - 4 * s + 1) * T * v0
           + (6 * s - 6 * s**2) * pf + (3 * s**2 - 2 * s) * T * vf) / T
    acc = ((12 * s - 6) * p0 + (6 * s - 4) * T * v0 + (6 - 12 * s) * pf + (6 * s - 2) * T * vf) / T**2
    return pos, vel, acc


def puck_at(q, v, friction, t):
    """Puck position after t in DIAL's free flight (velocity decays at rate friction), no walls."""
    return q + v * (1.0 - np.exp(-friction * t)) / friction if friction > 0 else q + v * t


class Seeds:
    def __init__(self, config, knot_times):
        self.config = config
        self.knot_times = np.asarray(knot_times, dtype=float)
        self.u_max = np.asarray(config["simulation"]["u_limits"][:2], dtype=float)
        self.mass = config["robot"]["mass"]
        self.friction = config["table"]["friction"]
        self.names = config["dial"].get("seeds", ["dial"])
        self.shot = ShotColdSeeds(config) if "shot_cold" in self.names else None

    def knots(self, force_at, tf):
        """The K+1 knot values (forces at knot_times * tf) of a seed whose force is force_at(t) (2,)."""
        F = np.array([force_at(t) for t in self.knot_times * tf])
        F = np.clip(F, -self.u_max, self.u_max)
        return np.hstack([F, np.zeros((len(F), 1))])  # no torque

    def windup(self, state, tf0):
        """Back up along the shot line to a point behind the impact point, then accelerate from rest
        through it toward the goal centre."""
        c, r = self.config, self.config["robot"]["radius"]
        width, height = c["table"]["width"], c["table"]["height"]
        a = WINDUP_ACC * self.u_max[0] / self.mass
        p0, v0 = state[0:2], state[3:5]
        q, vq = state[12:14], state[15:17]
        tf = float(np.clip(tf0 + 0.4, 0.4, 1.0))
        for _ in range(3):  # the impact point moves with the puck, tf with the run-up
            pc = puck_at(q, vq, self.friction, tf)
            d = np.array([0.0, 0.5 * height]) - pc
            d /= np.linalg.norm(d)
            pf = pc - (r + c["puck"]["radius"]) * d
            back = np.clip(pf - WINDUP_LENGTH * d, [r, r], [width - r, height - r])
            L = max(float(np.linalg.norm(pf - back)), 1e-3)
            v_imp = np.sqrt(2 * a * L)
            T2 = 2 * L / v_imp
            T1 = max(tf - T2, WINDUP_MIN_T1)
            tf = T1 + T2
        vf = v_imp * (pf - back) / L

        def force_at(t):
            if t < T1:
                _, vel, acc = hermite(p0, v0, back, np.zeros(2), T1, [t / T1])
            else:
                vel = (vf * (t - T1) / T2)[None, :]
                acc = (vf / T2)[None, :]
            return self.mass * (acc[0] + self.friction * vel[0])  # DIAL's model: dv = (F/m - friction v) dt

        return tf, self.knots(force_at, tf)

    def __call__(self, state, tf0, dial_seed):
        """[(name, tf, knots (K+1, 3) or None)]: knots None means DIAL's own initial_plan (dial_seed)."""
        out = []
        for name in self.names:
            if name == "dial":
                out.append((name, *dial_seed))
            elif name == "windup":
                out.append((name, *self.windup(np.asarray(state, dtype=float), tf0)))
            elif name == "shot_cold":
                out += self.shot(np.asarray(state, dtype=float), self)
            else:
                raise ValueError(f"dial.seeds: unknown seed {name!r} (dial, windup, shot_cold)")
        if not out:  # e.g. no shot_mpc seed: the puck is out of reach
            out.append(("dial", *dial_seed))
        return out


class ShotColdSeeds:
    """shot_mpc's cold-start guesses as DIAL seeds: ShotNLP.cold_guess of every bounce sequence, run on
    a stand-in for the NLP (its parameters and a pack that returns the trajectory), so the seed is
    shot_mpc's guess without building the NLP."""

    def __init__(self, config):
        from holohover_planner.shot_mpc.shot_nlp import ShotNLP
        from holohover_planner.shot_mpc.shot_selector import label, sequences, virtual_goal
        from holohover_planner.shot_mpc.model import predict
        from controllers.shot_mpc.frames import shot_params, state_world_to_planner

        self.P = shot_params(config)
        self.cold_guess, self.label, self.sequences, self.virtual_goal = ShotNLP.cold_guess, label, sequences, virtual_goal
        self.predict, self.to_planner = predict, state_world_to_planner

        class Stub:  # what cold_guess uses of the NLP
            P = self.P

            @staticmethod
            def pack(X, U, tf, phi, vp, zeta):
                return X, U, tf

        self.stub = Stub()

    def __call__(self, state, seeds):
        P = self.P
        robot, puck = self.to_planner(state[0:6], P), self.to_planner(state[12:18], P)
        xR = robot[[0, 1, 3, 4]]
        flight = self.predict(puck[0:2], puck[3:5], P)
        t_lo, t_hi = P.t_min, min(P.t_max, flight.tau1)
        if t_hi < t_lo:
            return []
        out = []
        for s, k in self.sequences(P.K):
            ybar, _ = self.virtual_goal(s, k, P)
            tf_seed = 0.5 * (t_lo + t_hi)  # shot_selector.solve_sequence with n_tf_seeds 1
            _, U, tf = self.cold_guess(self.stub, xR, flight, ybar, tf_seed)
            U = -np.asarray(U, dtype=float)  # planner -> world: rotation by pi; U = acceleration + drag (DIAL's F/m)
            N = U.shape[1]

            def force_at(t, U=U, tf=tf, N=N):
                return seeds.mass * U[:, min(int(t / tf * N), N - 1)]

            out.append((f"shot_{self.label(s, k)}", float(tf), seeds.knots(force_at, tf)))
        return out
