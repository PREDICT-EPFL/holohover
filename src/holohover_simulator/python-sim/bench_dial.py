"""
DIAL planner benchmark: the time of one plan (controllers/dial/planner.py) on JAX's default device
(CPU, or GPU with jax[cuda12]), for several sample counts. Run from python-sim/:

    python bench_dial.py --nw 2000 8000 32000 --starts 20 --out bench.json

For each of the first `starts` evaluation starts it times the two kinds of plan the controller makes:
"def" (from initial_plan, as in DEF) and "att" (warm-started from that plan, as in ATT). The first
call of each kind compiles and is left out. It also reports how many plans are valid shots and
their cost, to see what more samples buy.
"""

import argparse
import json
import platform
import time

import jax
import numpy as np

from controllers.dial.controller import build_parts
from simulation.setup import load_config, load_starts, physics_from_config, start_state


def bench(config, physics, states, nw):
    config = json.loads(json.dumps(config))
    config["dial"]["Nw"] = nw
    parts = build_parts(config, physics)
    planner, initial_plan, warm_start = parts["planner"], parts["initial_plan"], parts["warm_start"]
    key = jax.random.PRNGKey(0)
    times = {"def": [], "att": []}
    valid, costs = [], []
    for j, x in enumerate(states):
        x = jax.numpy.asarray(x, dtype=jax.numpy.float32)
        tf, spline = initial_plan(x)
        t0 = time.perf_counter()
        out = planner(key, x, spline, tf, jax.numpy.inf, physics)
        jax.block_until_ready(out)
        times["def"].append(time.perf_counter() - t0)
        key, spline, _, tf, cost, _, _, _, ok = out
        valid.append(bool(ok))
        costs.append(float(cost))
        spline, tf, cost = warm_start(spline, tf, cost)
        t0 = time.perf_counter()
        out = planner(key, x, spline, tf, cost, physics)
        jax.block_until_ready(out)
        times["att"].append(time.perf_counter() - t0)
    row = {"Nw": nw, "valid": int(np.sum(valid)), "plans": len(states),
           "cost_median": float(np.median([c for c, v in zip(costs, valid) if v])) if any(valid) else None}
    for kind, t in times.items():
        ms = 1e3 * np.array(t[1:])  # first call compiles
        row[kind] = {"compile_ms": 1e3 * t[0], "median_ms": float(np.median(ms)), "p95_ms": float(np.percentile(ms, 95)),
                     "max_ms": float(ms.max())}
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="config/config.json")
    p.add_argument("--nw", type=int, nargs="+", default=[2000, 8000, 32000])
    p.add_argument("--starts", type=int, default=20)
    p.add_argument("--out")
    args = p.parse_args()

    config = load_config(args.config)
    physics = physics_from_config(config)
    starts = load_starts(config["evaluation"]["starts"])[:args.starts]
    states = [start_state(config, s) for s in starts]
    dev = jax.devices()[0]
    info = {"device": str(dev), "device_kind": dev.device_kind, "cpu": platform.processor() or platform.machine(),
            "jax": jax.__version__, "N": config["dial"]["N"], "H": config["dial"]["H"]}
    print(info)
    rows = []
    for nw in args.nw:
        row = bench(config, physics, states, nw)
        rows.append(row)
        print(f"Nw {nw:6d}: def median {row['def']['median_ms']:8.1f} ms p95 {row['def']['p95_ms']:8.1f} | "
              f"att median {row['att']['median_ms']:8.1f} ms p95 {row['att']['p95_ms']:8.1f} | "
              f"compile {row['def']['compile_ms'] / 1e3:.1f} s | valid {row['valid']}/{row['plans']} "
              f"cost {row['cost_median']}", flush=True)
    if args.out:
        with open(args.out, "w") as f:
            json.dump({"info": info, "rows": rows}, f, indent=1)


if __name__ == "__main__":
    main()
