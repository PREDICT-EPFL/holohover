"""
Profile one DIAL plan on the default device: which part of a diffusion step grows with the sample
count. Run from python-sim/:  python profile_dial.py --nw 2000 8000 [--out profile.json]

1. Parts of one diffusion step, each jitted and timed alone: sampling, the input splines
   (interpax, one tridiagonal solve per sample), the rollouts, the clustering/averaging.
2. The whole planner as it is, then with jax.lax.linalg.tridiagonal_solve replaced by an unrolled
   Thomas algorithm in plain jnp (same maths), and the plans of both compared.
3. Whether the compiled planner holds a tridiagonal custom call (cuSPARSE gtsv2 on GPU).
"""

import argparse
import json
import time

import jax
import jax.numpy as jnp
import jax.lax.linalg as lax_linalg
import interpax
import numpy as np

from controllers.dial.controller import build_parts
from controllers.dial.planner import build_dial_path_planner
from controllers.dial.rollout import rollout_dial
from simulation.setup import load_config, load_starts, physics_from_config, start_state

ORIGINAL_TRIDIAGONAL = lax_linalg.tridiagonal_solve


def thomas(dl, d, du, b):
    """tridiagonal_solve(dl, d, du, b) for one system (n,), b (n, m), unrolled: plain elementwise ops."""
    n = d.shape[0]
    c, y = [None] * n, [None] * n
    c[0] = du[0] / d[0]
    y[0] = b[0] / d[0]
    for i in range(1, n):
        den = d[i] - dl[i] * c[i - 1]
        c[i] = du[i] / den
        y[i] = (b[i] - dl[i] * y[i - 1]) / den
    x = [None] * n
    x[-1] = y[-1]
    for i in range(n - 2, -1, -1):
        x[i] = y[i] - c[i] * x[i + 1]
    return jnp.stack(x)


def timeit(f, *args, reps=5):
    jax.block_until_ready(f(*args))  # compile
    t = []
    for _ in range(reps):
        t0 = time.perf_counter()
        jax.block_until_ready(f(*args))
        t.append(time.perf_counter() - t0)
    return 1e3 * float(np.median(t))


def parts(config, physics, x0, nw):
    d = config["dial"]
    H, K = d["H"], d["n_knots"]
    dt_goal = 1 / d["goal_check_hz"]
    H_goal = int(round(d["goal_check_horizon"] / dt_goal))
    u_max = jnp.array(config["simulation"]["u_limits"])
    knot_times = jnp.linspace(0.0, 1.0, K + 1, endpoint=False)
    control_times = jnp.linspace(0.0, 1.0, H, endpoint=False)
    def_controller = build_parts(config, physics)["def_controller"]
    enemy = lambda x: jnp.zeros(3)
    cov = jnp.eye(3 * K + 1) * 0.01

    def knots_to_control(knots, initial_control, initial_rate):
        spline = interpax.CubicSpline(knot_times, jnp.vstack((initial_control, knots.reshape(K, 3))), axis=0,
                                      bc_type=((1, initial_rate), "not-a-knot"), check=False)
        return spline(control_times)

    sample = jax.jit(lambda key: jax.random.multivariate_normal(key, jnp.zeros(3 * K + 1), cov, shape=(nw,)))
    W = sample(jax.random.PRNGKey(0))
    tf = jnp.clip(W[:, -1] + 0.5, 0, 5.0)
    knots = jnp.clip(W[:, :-1].reshape(nw, K, 3), -u_max, u_max)
    splines = jax.jit(lambda kn, tf: jax.vmap(knots_to_control, in_axes=(0, None, 0))(
        kn, jnp.zeros(3), jnp.zeros(3) * tf[:, None]))
    inputs = splines(knots, tf)
    rollouts = jax.jit(lambda u, kn, tf: jax.vmap(
        rollout_dial, in_axes=(None, 0, 0, 0, None, None, None, None, None, None))(
        x0, u, kn, tf, physics, H, H_goal, dt_goal, def_controller, enemy))
    _, costs, seq = rollouts(inputs, knots, tf)

    @jax.jit
    def cluster(costs, seq, kn):
        shifted = costs - jnp.min(costs)
        group = jnp.searchsorted(jnp.arange(67), seq)
        size = jnp.bincount(group, length=67)
        gcost = jnp.bincount(group, weights=shifted, length=67) / jnp.maximum(size, 1.0)
        best = jnp.argmin(jnp.where(size >= 20, gcost, jnp.inf))
        w = jnp.where(seq == best, jnp.exp(-shifted / 10.0), 0.0)
        w = w / jnp.maximum(jnp.sum(w), 1e-12)
        return jnp.sum(w[:, None, None] * kn, axis=0)

    return {"sampling": timeit(sample, jax.random.PRNGKey(1)),
            "splines (interpax)": timeit(splines, knots, tf),
            "rollouts (plan + goal check)": timeit(rollouts, inputs, knots, tf),
            "clustering + average": timeit(cluster, costs, seq, knots)}


def whole(config, physics, states, nw):
    config = json.loads(json.dumps(config))
    config["dial"]["Nw"] = nw
    p = build_parts(config, physics)
    planner, initial_plan = p["planner"], p["initial_plan"]
    key = jax.random.PRNGKey(0)
    times, outs = [], []
    for j, x in enumerate(states):
        x = jnp.asarray(x, dtype=jnp.float32)
        tf, spline = initial_plan(x)
        t0 = time.perf_counter()
        out = jax.block_until_ready(planner(key, x, spline, tf, jnp.inf, physics))
        times.append(time.perf_counter() - t0)
        outs.append((float(out[3]), float(out[4]), bool(out[8])))  # tf, cost, valid
    hlo = ""
    if j == len(states) - 1:
        x = jnp.asarray(states[0], dtype=jnp.float32)
        tf, spline = initial_plan(x)
        hlo = planner.lower(key, x, spline, tf, jnp.inf, physics).compile().as_text()
    custom = sorted({line.split('custom_call_target="')[1].split('"')[0]
                     for line in hlo.splitlines() if 'custom_call_target="' in line})
    return 1e3 * float(np.median(times[1:])), outs, custom


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nw", type=int, nargs="+", default=[2000, 8000])
    ap.add_argument("--starts", type=int, default=8)
    ap.add_argument("--out")
    ap.add_argument("--thomas", action="store_true",
                    help="replace jax.lax.linalg.tridiagonal_solve by the plain-jnp Thomas algorithm (whole plans only)")
    args = ap.parse_args()
    if args.thomas:
        lax_linalg.tridiagonal_solve = thomas

    config = load_config("config/config.json")
    physics = physics_from_config(config)
    states = [start_state(config, s) for s in load_starts(config["evaluation"]["starts"])[:args.starts]]
    x0 = jnp.asarray(states[1], dtype=jnp.float32)
    print({"device": jax.devices()[0].device_kind, "jax": jax.__version__}, flush=True)
    result = {"device": jax.devices()[0].device_kind, "thomas": args.thomas, "parts": {}, "whole": {}}
    for nw in ([] if args.thomas else args.nw):
        result["parts"][nw] = parts(config, physics, x0, nw)
        print(f"Nw {nw}: one diffusion step, ms: "
              + ", ".join(f"{k} {v:.2f}" for k, v in result["parts"][nw].items()), flush=True)
    for nw in args.nw:
        t, outs, calls = whole(config, physics, states, nw)
        result["whole"][nw] = {"median_ms": t, "plans": outs, "custom_calls": calls}
        print(f"Nw {nw}: whole plan median {t:.1f} ms ({'Thomas' if args.thomas else 'as is'}) | "
              f"(tf, cost, valid) {[(round(a, 4), round(b, 3), c) for a, b, c in outs]} | custom calls {calls}",
              flush=True)
    if args.out:
        with open(args.out, "w") as f:
            json.dump(result, f, indent=1)


if __name__ == "__main__":
    main()
