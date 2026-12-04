"""
Open-loop comparison of the first plan of shot_mpc and of DIAL from the same states (the evaluation
starts): do the two optimisers find the same shot? Run from python-sim/ (needs holohover_planner):

    python compare_plans.py --config config/config_E5.json --starts 100 --out plans.json [--gpu]

From each start, shot_mpc plans once (ShotPlanner.tick at t = 0, outer update, the selector's choice)
and DIAL plans once (DialController.step at step 0, from DEF, with the given config). Both plans are
then rolled out in DIAL's model, each on its own input grid (DIAL's H spline samples, shot_mpc's
N piecewise-constant inputs, both held over tf / steps), and scored with the same function, rollout.rollout_dial with
shot_mpc's cost (dial.shot_cost): so the costs compare the two optimisers on one objective. A plan's
shot is read from that rollout: bounce code, valid (scores in the mouth), puck velocity after the
impact (the rollout's coast past tf, see rollout._rollout_shot_cost).

Two more plans per start, scored the same way:
    fit        shot_mpc's plan in DIAL's input family: the cubic spline of DIAL's K+1 knots (and the
               slope at 0) closest to shot_mpc's forces (least squares on a fine grid), with the robot
               state at tf that shot_mpc's inputs reach in DIAL's model kept exactly, sampled at DIAL's
               H control times. Cheap like shot_mpc's: the spline can express the shot.
    dial_best  the cheapest single sample with a valid shot of DIAL's diffusion steps (all seeds),
               against DIAL's plan, the weighted average: what the averaging costs.
"""

import argparse
import json
import math
import time

import numpy as np
from scipy.optimize import minimize

# Bounce codes of DIAL's rollouts (wall indices as digits, first bounce last) for shot_mpc's labels:
# planner wall L (y_p = +W/2) is the world's bottom wall (5), R the top wall (2)
SHOT_LABEL_CODE = {"direct": 0, "L": 5, "R": 2, "LR": 25, "RL": 52}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True, help="a DIAL config with dial.shot_cost (config_E5.json, config_E6.json)")
    ap.add_argument("--starts", type=int, default=100)
    ap.add_argument("--out")
    ap.add_argument("--gpu", action="store_true", help="DIAL's planner on the GPU")
    args = ap.parse_args()

    from simulation.setup import load_config, load_starts, physics_from_config, start_state
    config = load_config(args.config)
    config["controller"] = "dial"
    if args.gpu:
        config["dial"]["planner_device"] = "gpu"
    from controllers.dial.controller import DialFactory
    factory = DialFactory(config)  # before physics_from_config: the default device
    physics = physics_from_config(config)

    import jax
    import jax.numpy as jnp
    from holohover_planner.shot_mpc.params import Frame
    from holohover_planner.shot_mpc.shot_nlp import ShotNLP
    from holohover_planner.shot_planner import Body, ShotPlanner
    from controllers.shot_mpc.frames import shot_params, state_world_to_table
    from controllers.dial.controller import build_parts
    from controllers.dial.rollout import _rollout_shot_cost

    P = shot_params(config)
    nlp = ShotNLP(P)
    d = config["dial"]
    H = d["H"]
    dt_goal = 1 / d["goal_check_hz"]
    H_goal = int(round(d["goal_check_horizon"] / dt_goal))
    mass = config["robot"]["mass"]
    parts = build_parts(config, physics)
    factory.parts = parts
    control_times = np.linspace(0.0, 1.0, H, endpoint=False)
    fit = SplineFit(config, physics)

    def score(x0, inputs, tf):
        """The rollout over len(inputs) steps of tf / len(inputs): each plan on its own grid (DIAL: H spline
        samples, shot_mpc: its N piecewise-constant inputs), no resampling."""
        _, cost, code, v = _rollout_shot_cost(x0, inputs, tf, physics, inputs.shape[0], H_goal, dt_goal,
                                              parts["def_controller"], lambda x: jnp.zeros(3), d["shot_cost"],
                                              exit_velocity=True)
        return cost, code, v

    score = jax.jit(score)

    def shot_of(x0, inputs, tf):
        cost, code, v = score(jnp.asarray(x0, jnp.float32), jnp.asarray(inputs, jnp.float32), jnp.float32(tf))
        return {"cost": float(cost), "code": int(code), "valid": int(code) != 67 and bool(np.isfinite(float(cost))),
                "speed": float(np.hypot(*v)), "angle": float(math.degrees(math.atan2(float(v[1]), float(v[0]))))}

    rows = []
    for i, start in enumerate(load_starts(config["evaluation"]["starts"])[:args.starts]):
        state = start_state(config, start)
        row = {"start": i}

        # shot_mpc: one tick from the start, table frame
        planner = ShotPlanner(P, Frame(P, "left"), nlp)
        r, p = state_world_to_table(state[0:6], P), state_world_to_table(state[12:18], P)
        t0 = time.perf_counter()
        planner.tick(0.0, Body(0.0, r[0], r[1], r[3], r[4]), Body(0.0, p[0], p[1], p[3], p[4]), u_prev=np.zeros(2))
        row["shot_ms"] = 1e3 * (time.perf_counter() - t0)
        plan = planner.plan
        if plan is not None:
            sol = plan.sol
            U = -np.asarray(sol.U, dtype=float)  # planner -> world (rotation by pi); acceleration + drag = F / m
            inputs = np.hstack([mass * U.T, np.zeros((U.shape[1], 1))])  # its N inputs, each held tf / N
            row["shot"] = {"label": plan.label, "code_planned": SHOT_LABEL_CODE.get(plan.label), "tf": float(sol.tf),
                           "J_nlp": float(sol.cost), **shot_of(state, inputs, sol.tf)}
            fitted, err = fit(state, inputs, float(sol.tf))
            row["fit"] = {"tf": float(sol.tf), "rms_force": err, **shot_of(state, fitted, sol.tf)}

        # DIAL: one step from DEF
        ctrl = factory.new(physics, state)
        t0 = time.perf_counter()
        ctrl.step(0, state)
        row["dial_ms"] = 1e3 * (time.perf_counter() - t0)
        row["dial"] = {"seed": ctrl.seed_name, "tf": float(ctrl.tf), "valid_planner": bool(ctrl.valid_shot),
                       "J_planner": float(ctrl.cost), **shot_of(state, np.asarray(ctrl.plan)[:, 6:9], float(ctrl.tf))}
        b_cost, b_inputs, b_tf = ctrl.best_sample
        if np.isfinite(float(b_cost)):
            row["dial_best"] = {"tf": float(b_tf), "J_sample": float(b_cost),
                                **shot_of(state, np.asarray(b_inputs), float(b_tf))}
        rows.append(row)
        s, dl, fi, db = row.get("shot"), row["dial"], row.get("fit"), row.get("dial_best")
        nan = float("nan")
        print(f"start {i:3d} | shot {s['label'] if s else '-':6s} tf {s['tf'] if s else nan:.2f} "
              f"cost {s['cost'] if s else nan:8.3f} code {s['code'] if s else '-':>2} | "
              f"fit cost {fi['cost'] if fi else nan:8.3f} code {fi['code'] if fi else '-':>2} | "
              f"dial {dl['seed']:12s} tf {dl['tf']:.2f} cost {dl['cost']:8.3f} code {dl['code']:>2} | "
              f"best cost {db['cost'] if db else nan:8.3f} code {db['code'] if db else '-':>2}", flush=True)

    summarise(rows)
    if args.out:
        with open(args.out, "w") as f:
            json.dump({"config": args.config, "rows": rows}, f, indent=1)


class SplineFit:
    """Fits an input sequence (n, 3) held over tf / n each with DIAL's input spline: per axis, the K+1 knot
    values and the slope at 0 (planner.py's spline: values at knot_times, given slope at 0, not-a-knot at
    the end) minimising the squared force error on a fine grid, subject to the robot's position and
    velocity at tf in DIAL's model (no walls, no puck) equal to those of the sequence and its H samples
    within u_limits (DIAL clips them). Returns the spline sampled at DIAL's H control times (H, 3; zero
    torque) and the rms force error."""

    def __init__(self, config, physics, n_fine=400):
        import interpax
        import jax.numpy as jnp
        d = config["dial"]
        self.H, K = d["H"], d["n_knots"]
        knot_times = jnp.linspace(0.0, 1.0, K + 1, endpoint=False)
        self.fine = (np.arange(n_fine) + 0.5) / n_fine
        control_times = np.linspace(0.0, 1.0, self.H, endpoint=False)

        def basis(times):  # (len(times), K + 2): the spline at times per unit knot value / unit slope
            cols = [interpax.CubicSpline(knot_times, jnp.eye(K + 1)[j], bc_type=((1, 0.0), "not-a-knot"),
                                         check=False)(jnp.asarray(times)) for j in range(K + 1)]
            cols.append(interpax.CubicSpline(knot_times, jnp.zeros(K + 1), bc_type=((1, 1.0), "not-a-knot"),
                                             check=False)(jnp.asarray(times)))
            return np.stack([np.asarray(c, dtype=float) for c in cols], axis=1)

        self.B_fine, self.B_H = basis(self.fine), basis(control_times)
        self.m, self.friction = float(physics.robot.mass), float(physics.table.friction)
        self.u_max = np.asarray(config["simulation"]["u_limits"][:2], dtype=float)

    def final_map(self, n, tf):
        """(Phi (2, 2), Gamma (2, n)): (p, v) at tf = Phi (p0, v0) + Gamma F over n steps of tf / n, one axis,
        model.integrate_body: p += v dt + F/m dt^2 / 2, v = v (1 - friction dt) + F/m dt."""
        dt = tf / n
        A = np.array([[1.0, dt], [0.0, 1.0 - self.friction * dt]])
        b = np.array([0.5 * dt**2, dt]) / self.m
        Phi, Gamma = np.eye(2), np.zeros((2, n))
        for k in range(n):
            Phi, Gamma = A @ Phi, A @ Gamma
            Gamma[:, k] += b
        return Phi, Gamma

    def __call__(self, state, inputs, tf):
        inputs = np.asarray(inputs, dtype=float)
        n = len(inputs)
        u_fine = inputs[np.minimum((self.fine * n).astype(int), n - 1), :2]
        Phi_n, G_n = self.final_map(n, tf)
        Phi_H, G_H = self.final_map(self.H, tf)
        out, err = np.zeros((self.H, 3)), []
        for a in range(2):
            x0 = np.array([state[a], state[3 + a]])
            target = Phi_n @ x0 + G_n @ inputs[:, a]
            C, d = G_H @ self.B_H, target - Phi_H @ x0
            nz = self.B_fine.shape[1]
            kkt = np.block([[2 * self.B_fine.T @ self.B_fine, C.T], [C, np.zeros((2, 2))]])
            z = np.linalg.lstsq(kkt, np.concatenate([2 * self.B_fine.T @ u_fine[:, a], d]), rcond=None)[0][:nz]
            if np.any(np.abs(self.B_H @ z) > self.u_max[a]):  # with DIAL's input limits on its H samples
                Bf, u, um, sc = self.B_fine, u_fine[:, a], self.u_max[a], 1.0 / self.m
                res = minimize(lambda z: np.sum((Bf @ z - u) ** 2), z, jac=lambda z: 2 * Bf.T @ (Bf @ z - u),
                               method="SLSQP", options={"maxiter": 500, "ftol": 1e-12},
                               constraints=[{"type": "eq", "fun": lambda z: sc * (C @ z - d), "jac": lambda z: sc * C},
                                            {"type": "ineq", "fun": lambda z: um - self.B_H @ z, "jac": lambda z: -self.B_H},
                                            {"type": "ineq", "fun": lambda z: um + self.B_H @ z, "jac": lambda z: self.B_H}])
                z = res.x
            out[:, a] = np.clip(self.B_H @ z, -self.u_max[a], self.u_max[a])
            err.append(np.mean((self.B_fine @ z - u_fine[:, a]) ** 2))
        return out, float(np.sqrt(np.mean(err)))


def summarise(rows):
    both = [r for r in rows if r.get("shot") and r["shot"]["valid"] and r["dial"]["valid"]]
    print(f"\n{len(rows)} starts | shot_mpc plans: {sum(1 for r in rows if r.get('shot'))}, valid in DIAL's model: "
          f"{sum(1 for r in rows if r.get('shot') and r['shot']['valid'])} | DIAL plans valid: "
          f"{sum(1 for r in rows if r['dial']['valid'])} | both valid: {len(both)}")
    if not both:
        return
    ds, dd = np.array([r["shot"]["cost"] for r in both]), np.array([r["dial"]["cost"] for r in both])
    same_code = np.mean([r["shot"]["code"] == r["dial"]["code"] for r in both])
    dtf = np.array([r["dial"]["tf"] - r["shot"]["tf"] for r in both])
    dang = np.array([abs((r["dial"]["angle"] - r["shot"]["angle"] + 180) % 360 - 180) for r in both])
    ratio = np.array([r["dial"]["speed"] / max(r["shot"]["speed"], 1e-6) for r in both])
    print(f"On the {len(both)} starts where both are valid (same objective: shot_mpc's cost, DIAL's model):")
    print(f"  cost: shot_mpc median {np.median(ds):.3f}, DIAL median {np.median(dd):.3f}; DIAL cheaper on "
          f"{np.mean(dd < ds) * 100:.0f}% of the starts, median DIAL - shot {np.median(dd - ds):+.3f}")
    print(f"  same bounce sequence: {same_code * 100:.0f}% | tf DIAL - shot: median {np.median(dtf):+.3f} s, "
          f"|.| median {np.median(abs(dtf)):.3f} s")
    print(f"  puck exit direction difference: median {np.median(dang):.1f} deg, p90 {np.percentile(dang, 90):.1f} deg | "
          f"speed DIAL / shot: median {np.median(ratio):.2f}")

    # Check 1: shot_mpc's plan in DIAL's spline family
    sv = [r for r in rows if r.get("shot") and r["shot"]["valid"] and r.get("fit")]
    if sv:
        fv = [r for r in sv if r["fit"]["valid"]]
        print(f"\nshot_mpc's plan fitted with DIAL's spline (DIAL's H inputs), on the {len(sv)} starts "
              f"where shot_mpc's plan is valid: fit valid on {len(fv)} ({100 * len(fv) / len(sv):.0f}%), "
              f"same bounce sequence as shot_mpc's on {sum(r['fit']['code'] == r['shot']['code'] for r in fv)}, "
              f"rms force error median {np.median([r['fit']['rms_force'] for r in sv]):.4f} N")
        if fv:
            fs, ff = np.array([r["shot"]["cost"] for r in fv]), np.array([r["fit"]["cost"] for r in fv])
            print(f"  cost: shot_mpc median {np.median(fs):.3f}, fit median {np.median(ff):.3f}, "
                  f"fit - shot median {np.median(ff - fs):+.3f}, p90 {np.percentile(ff - fs, 90):+.3f}")
        both_f = [r for r in fv if r["dial"]["valid"]]
        if both_f:
            ff, dd = np.array([r["fit"]["cost"] for r in both_f]), np.array([r["dial"]["cost"] for r in both_f])
            print(f"  on the {len(both_f)} where DIAL's plan is valid too: fit median {np.median(ff):.3f}, DIAL median "
                  f"{np.median(dd):.3f}, fit cheaper on {100 * np.mean(ff < dd):.0f}%")

    # Check 2: DIAL's best single sample against its averaged plan
    db = [r for r in rows if r.get("dial_best")]
    if db:
        bv = [r for r in db if r["dial_best"]["valid"]]
        print(f"\nDIAL's cheapest single sample: {len(db)} starts with a valid sample (rescored valid on {len(bv)}), "
              f"DIAL's averaged plan valid on {sum(r['dial']['valid'] for r in rows)}")
        both_d = [r for r in bv if r["dial"]["valid"]]
        if both_d:
            bb, dd = np.array([r["dial_best"]["cost"] for r in both_d]), np.array([r["dial"]["cost"] for r in both_d])
            print(f"  both valid ({len(both_d)}): best sample median {np.median(bb):.3f}, averaged plan median "
                  f"{np.median(dd):.3f}, best - averaged median {np.median(bb - dd):+.3f}, sample cheaper on "
                  f"{100 * np.mean(bb < dd):.0f}%")
        only = [r for r in bv if not r["dial"]["valid"]]
        print(f"  starts where the best sample is valid but the averaged plan is not: {len(only)}")
        three = [r for r in bv if r.get("shot") and r["shot"]["valid"]]
        if three:
            bb, ss = np.array([r["dial_best"]["cost"] for r in three]), np.array([r["shot"]["cost"] for r in three])
            print(f"  against shot_mpc ({len(three)} both valid): best sample median {np.median(bb):.3f}, shot_mpc "
                  f"median {np.median(ss):.3f}, sample cheaper on {100 * np.mean(bb < ss):.0f}%, "
                  f"same bounce sequence {100 * np.mean([r['dial_best']['code'] == r['shot']['code'] for r in three]):.0f}%")


if __name__ == "__main__":
    main()
