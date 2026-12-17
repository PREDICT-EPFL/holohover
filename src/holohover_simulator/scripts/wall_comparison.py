#!/usr/bin/env python3
"""Measured puck-wall impacts vs the wall models: formulas (Walton, the planner's Walton without spin, the old
planner's elastic) and the simulator itself (collision_replay: box2d, elastic, walton of config/*.yaml).

The impacts are the `kind: wall` events of identify.py segments files that lie in a reviewed wall_impact segment:
measured velocity and spin before and after. The simulator runs start 20 ms before the contact, no damping, no tilt.

    ros2 run holohover_simulator wall_comparison.py <segments.yaml>... [--csv out.csv]
"""
import math
import os
import subprocess
import sys

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

R_P, KAPPA, BACK = 0.035, 0.5, 0.02
EW_OLD = 0.9  # table.restitution of the old planner (elastic)


def walton(v, w, n, e_n, mu, e_t):
    """identification/puck_id/model.py impact(): velocity and spin after a wall impact, n into the table."""
    t = np.array([-n[1], n[0]])
    vn, vt = v @ n, v @ t
    ut = vt - R_P * w
    du = -np.sign(ut) * (1 + e_t) * min(abs(ut), mu * (1 + e_n) * -vn * (1 + KAPPA) / KAPPA)
    return -e_n * vn * n + (vt + KAPPA / (1 + KAPPA) * du) * t, w - du / (R_P * (1 + KAPPA))


def impacts(path):
    s = yaml.safe_load(open(path))
    walls = {w["name"]: np.array(w["normal"], float) for w in s["walls"]}
    win = [(g["t0"], g["t1"]) for g in s["segments"] if g["label"] == "wall_impact"]
    name = os.path.basename(os.path.dirname(os.path.abspath(path)))
    for e in s["events"]:
        if e["kind"] != "wall" or not any(a <= e["t"] <= b for a, b in win):
            continue
        n = walls[e["wall"]] / np.linalg.norm(walls[e["wall"]])
        v0, v1 = np.array(e["v_pre"], float), np.array(e["v_post"], float)
        if v0 @ n > -0.1 or v1 @ n < 0.05:  # not a clean bounce
            continue
        yield {"set": name, "n": n, "x": np.array(e["contact"], float), "v0": v0, "w0": float(e["w_pre"]),
               "v1": v1, "w1": float(e["w_post"])}


def replay(tool, h, model, p):
    case = {"model": model, **p, "radius": R_P, "linear_damping": 0.0, "angular_damping": 0.0,
            "period": 0.002, "substeps": 5, "duration": 2 * BACK + 0.02,
            "state": [*(h["x"] - BACK * h["v0"]).tolist(), 0.0, *h["v0"].tolist(), h["w0"]],
            "walls": [{"normal": h["n"].tolist(), "offset": float(h["n"] @ h["x"])}]}
    out = subprocess.run([tool], input=yaml.safe_dump(case), capture_output=True, text=True, check=True).stdout
    last = out.strip().splitlines()[-1].split(",")
    return np.array(last[4:6], float), float(last[6])


def main():
    args = sys.argv[1:]
    csv = args[args.index("--csv") + 1] if "--csv" in args else None
    files = [a for a in args if a.endswith(".yaml")]
    tool = os.path.join(get_package_prefix("holohover_simulator"), "lib", "holohover_simulator", "collision_replay")
    cfg = lambda f: yaml.safe_load(open(os.path.join(get_package_share_directory("holohover_simulator"), "config", f)))
    wal = cfg("walton.yaml")["/**"]["ros__parameters"]["walton"]["wall"]
    ela = cfg("elastic.yaml")["/**"]["ros__parameters"]["elastic"]["wall"]["restitution"]
    W = {k: float(wal[k]) for k in ("e_n", "mu", "e_t")}
    H = [h for f in files for h in impacts(f)]
    models = {
        "walton": lambda h: walton(h["v0"], h["w0"], h["n"], **W),
        "planner": lambda h: walton(h["v0"], 0.0, h["n"], **W),            # spin taken as 0
        "elastic_old": lambda h: walton(h["v0"], h["w0"], h["n"], EW_OLD, 0.0, 0.0),
        "sim_box2d": lambda h: replay(tool, h, "box2d", {}),
        "sim_elastic": lambda h: replay(tool, h, "elastic", {"restitution": float(ela)}),
        "sim_walton": lambda h: replay(tool, h, "walton", W),
    }
    ang = lambda v: math.degrees(math.atan2(v[1], v[0]))
    rms = lambda a: float(np.sqrt(np.mean(np.square(a))))
    rows = [[h["set"], *h["v1"], h["w1"]] for h in H]
    print(f"{len(H)} wall impacts from {len(files)} files; walton {W}, elastic {ela}")
    print(f"{'model':12} {'exit dir [deg]':>15} {'exit speed [m/s]':>17} {'bias [m/s]':>11} {'spin [rad/s]':>13}")
    for name, f in models.items():
        d, s, w = [], [], []
        for i, h in enumerate(H):
            v, wp = f(h)
            rows[i] += [*np.asarray(v).tolist(), wp]
            d.append((ang(v) - ang(h["v1"]) + 180) % 360 - 180)
            s.append(np.linalg.norm(v) - np.linalg.norm(h["v1"]))
            w.append(wp - h["w1"])
        print(f"{name:12} {rms(d):15.1f} {rms(s):17.3f} {np.mean(s):+11.3f} {rms(w):13.2f}")
    if csv:
        with open(csv, "w") as fo:
            fo.write("set,vx,vy,w," + ",".join(f"{m}_vx,{m}_vy,{m}_w" for m in models) + "\n")
            fo.writelines(",".join(str(x) for x in r) + "\n" for r in rows)


if __name__ == "__main__":
    main()
