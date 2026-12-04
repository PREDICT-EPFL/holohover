"""
Compare evaluation runs start by start (the JSON files of `main.py evaluate --json`). Run from python-sim/:

    python compare.py shot.json dial_s0.json dial_s1.json ...   # markdown report on stdout
    python compare.py shot.json soft:out/dial_s0.log soft:out/dial_s1.log --starts 100

A run is an evaluate --json file, or the printed output of evaluate (a .log: outcomes only, no
metrics). GROUP:path names the run's group, used to pool runs (default: the run's controller).
--starts N keeps the starts below N.

The first file is the reference: every other run is paired with it on the starts they share
(McNemar's exact test on the starts where only one scores). Runs of the same controller (DIAL seeds)
are also pooled. A success is a first-shot goal (one contact, then the goal), as in evaluate.
Timing uses the controller's wall-clock time per control step, without the first episode
(JAX compilation, solver warm-up).
"""

import argparse
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

from simulation.setup import load_starts

OUTCOMES = ("goal", "late_goal", "miss", "own_goal", "no_contact", "no_attack")


def load_log(path):
    """The episodes of an evaluate printout: "episode   i: outcome    contacts=k". The episode stops
    at the goal (no MCAP tail), so its contacts are the contacts at the goal."""
    episodes = []
    for line in open(path):
        m = re.match(r"episode\s+(\d+): (\w+)\s+contacts=(\d+)", line)
        if m:
            i, outcome, k = int(m[1]), m[2], int(m[3])
            episodes.append({"start": i, "outcome": outcome, "contacts_at_goal": k if outcome == "goal" else None,
                             "first_shot": outcome == "goal" and k == 1})
    return {"controller": "dial", "episodes": episodes, "metrics": False}


def load(spec):
    group, _, path = spec.rpartition(":") if ":" in spec else ("", "", spec)
    if path.endswith(".log"):
        run = load_log(path)
    else:
        with open(path) as f:
            run = json.load(f)
        run["metrics"] = True
    run["name"] = (f"{group}/" if group else "") + Path(path).stem
    run["group"] = group or run["controller"]
    for e in run["episodes"]:
        if e["outcome"] == "goal" and not e["first_shot"]:
            e["outcome"] = "late_goal"
    return run


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def mcnemar(b, c):
    """Two-sided exact McNemar p-value for b and c discordant pairs."""
    n = b + c
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float("nan")


def start_bins(start, config):
    """The bins a start falls in, for the breakdown."""
    px, py, _, vx, vy, _ = start["puck"]
    speed = math.hypot(vx, vy)
    bins = {}
    if speed < 1e-9:
        bins["puck"] = "stationary"
        bins["speed"] = "0"
        bins["heading"] = "-"
    else:
        bins["puck"] = "moving"
        bins["speed"] = "0.3-0.6" if speed < 0.6 else ("0.6-0.9" if speed < 0.9 else "0.9-1.2")
        h = abs(math.degrees(math.atan2(vy, vx)))
        bins["heading"] = "0-15 deg" if h < 15 else ("15-30 deg" if h < 30 else "30-45 deg")
    width = config["table"]["width"]
    bins["puck x"] = "x < W/3" if px < width / 3 else ("W/3-2W/3" if px < 2 * width / 3 else "x > 2W/3")
    return bins


def shot_metrics(run, config):
    """Medians over the run's first-shot goals: time to contact and goal, shot speed, goal margin."""
    table = config["table"]
    r_puck = config["puck"]["radius"]
    t_contact, t_goal, speed, margin = [], [], [], []
    for e in run["episodes"]:
        if not e["first_shot"]:
            continue
        t_contact.append(e["contacts"][0])
        t_goal.append(e["t_goal"])
        _, _, vx, vy = e["puck_after_contact"][0]
        speed.append(math.hypot(vx, vy))
        if e["puck_at_goal"] is not None:
            y = e["puck_at_goal"][1]
            margin.append(0.5 * table["goal_width"] - r_puck - abs(y - 0.5 * table["height"]))
    return {k: (float(np.median(v)) if v else float("nan"))
            for k, v in (("t_contact", t_contact), ("t_goal", t_goal), ("speed", speed), ("margin", margin))}


def control_metrics(run, hz):
    eps = run["episodes"]
    steps = sum(e["steps"] for e in eps)
    effort = sum(e["effort"] for e in eps) / (steps / hz)  # mean |F|^2 over the run's time
    sat = sum(e["saturated"] for e in eps) / steps
    ms = np.concatenate([e["step_ms"] for e in eps[1:]]) if len(eps) > 1 else np.array([])
    return {"effort": effort, "saturated": sat, "ms": ms}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", help="evaluate --json files; the first is the reference")
    parser.add_argument("--list", action="store_true", help="also list the starts where the runs disagree")
    parser.add_argument("--starts", type=int, help="only the starts below this index")
    parser.add_argument("--config", default="config/config.json", help="for runs without one (logs)")
    args = parser.parse_args()

    runs = [load(p) for p in args.runs]
    if args.starts:
        for r in runs:
            r["episodes"] = [e for e in r["episodes"] if e["start"] < args.starts]
    config = next((r["config"] for r in runs if "config" in r), None) or json.load(open(args.config))
    hz = config["simulation"]["hz"]
    starts = load_starts(config["evaluation"]["starts"])
    common = set.intersection(*({e["start"] for e in r["episodes"]} for r in runs))
    succ = [{e["start"]: e["first_shot"] for e in r["episodes"]} for r in runs]
    print(f"# Comparison on {len(common)} common starts ({min(common)}..{max(common)})\n")

    print("## Outcomes\n")
    print("| Run | Group | First-shot goals | 95% CI | " + " | ".join(OUTCOMES) + " |")
    print("|---|---|---|---|" + "---|" * len(OUTCOMES))
    for r, s in zip(runs, succ):
        k = sum(s[i] for i in common)
        lo, hi = wilson(k, len(common))
        counts = defaultdict(int)
        for e in r["episodes"]:
            if e["start"] in common:
                counts[e["outcome"]] += 1
        print(f"| {r['name']} | {r['group']} | {k}/{len(common)} = {100 * k / len(common):.1f}% "
              f"| {100 * lo:.0f}-{100 * hi:.0f}% | " + " | ".join(str(counts[o]) for o in OUTCOMES) + " |")

    by_ctrl = defaultdict(list)
    for r, s in zip(runs, succ):
        by_ctrl[r["group"]].append(s)
    pooled = {c: {i: float(np.mean([s[i] for s in ss])) for i in common} for c, ss in by_ctrl.items()}
    if any(len(ss) > 1 for ss in by_ctrl.values()):
        print("\nPooled over runs of one controller:\n")
        for c, ss in by_ctrl.items():
            rates = [100 * sum(s[i] for i in common) / len(common) for s in ss]
            always = sum(pooled[c][i] == 1.0 for i in common)
            never = sum(pooled[c][i] == 0.0 for i in common)
            print(f"- {c}: {len(ss)} run(s), mean {np.mean(rates):.1f}%, range {min(rates):.1f}-{max(rates):.1f}%; "
                  f"scores on every run: {always} starts, on none: {never}")

    print(f"\n## Paired with {runs[0]['name']}\n")
    print("| Run | Both score | Only reference | Only this run | Neither | McNemar p |")
    print("|---|---|---|---|---|---|")
    ref = succ[0]
    for r, s in zip(runs[1:], succ[1:]):
        both = sum(ref[i] and s[i] for i in common)
        only_ref = sum(ref[i] and not s[i] for i in common)
        only = sum(s[i] and not ref[i] for i in common)
        print(f"| {r['name']} | {both} | {only_ref} | {only} | {len(common) - both - only_ref - only} "
              f"| {mcnemar(only_ref, only):.2g} |")

    print("\n## By start type (first-shot goal rate; pooled over runs of one controller)\n")
    ctrls = list(by_ctrl)
    for key in ("puck", "speed", "heading", "puck x"):
        groups = defaultdict(list)
        for i in common:
            groups[start_bins(starts[i], config)[key]].append(i)
        print(f"| {key} | n | " + " | ".join(ctrls) + " |")
        print("|---|---|" + "---|" * len(ctrls))
        for g in sorted(groups):
            ids = groups[g]
            print(f"| {g} | {len(ids)} | "
                  + " | ".join(f"{100 * np.mean([pooled[c][i] for i in ids]):.0f}%" for c in ctrls) + " |")
        print()

    print("## Shots (medians over first-shot goals) and control\n")
    print("| Run | t contact (s) | t goal (s) | shot speed (m/s) | goal margin (cm) | mean F^2 (N^2) | saturated |")
    print("|---|---|---|---|---|---|---|")
    for r in (r for r in runs if r["metrics"]):
        m, c = shot_metrics(r, config), control_metrics(r, hz)
        print(f"| {r['name']} | {m['t_contact']:.2f} | {m['t_goal']:.2f} | {m['speed']:.2f} | {100 * m['margin']:.1f} "
              f"| {c['effort']:.4f} | {100 * c['saturated']:.0f}% |")

    print("\n## Controller time per control step (wall clock, first episode left out)\n")
    print("| Run | steps | median (ms) | p95 | p99 | max | > 10 ms | controller s per episode |")
    print("|---|---|---|---|---|---|---|---|")
    for r in (r for r in runs if r["metrics"]):
        ms = control_metrics(r, hz)["ms"]
        per_ep = ms.sum() / 1e3 / max(len(r["episodes"]) - 1, 1)
        print(f"| {r['name']} | {len(ms)} | {pct(ms, 50):.2f} | {pct(ms, 95):.1f} | {pct(ms, 99):.1f} | "
              f"{ms.max() if len(ms) else float('nan'):.1f} | {100 * np.mean(ms > 10):.1f}% | {per_ep:.2f} |")

    if args.list:
        print(f"\n## Starts where the runs disagree (1 = first-shot goal)\n")
        print("| start | " + " | ".join(r["name"] for r in runs) + " |")
        print("|---|" + "---|" * len(runs))
        for i in sorted(common):
            row = [s[i] for s in succ]
            if any(row) and not all(row):
                print(f"| {i} | " + " | ".join(str(int(x)) for x in row) + " |")


if __name__ == "__main__":
    main()
