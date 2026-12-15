#!/usr/bin/env python3
"""Measured puck-hovercraft hits vs the simulator's hovercraft collision models (box2d, walton two-body).

Every hit of an identify.py hits file is replayed by collision_replay: puck and hovercraft at their measured
pre-impact states, set back 20 ms along their velocities, no damping, no control. Prints the exit errors of the puck.

    ros2 run holohover_simulator hit_comparison.py docker/data/collisions-robot-puck/hits_20261208_weighed.yaml [out.csv]

out.csv: per hit, the bag and the puck's exit velocity and spin, measured and of each model.
"""
import math
import os
import subprocess
import sys

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix

WALTON = {"e_n": 0.705, "mu": 0.082, "e_t": 0.0}   # config/walton.yaml hovercraft
BACK = 0.02                                        # s before contact


def replay(tool, h, model, robot, r_p):
    n = np.array(h["n"]) / np.linalg.norm(h["n"])      # from the hovercraft to the puck
    vp, vr = np.array(h["v_puck_pre"]), np.array(h["v_robot_pre"])
    xr = np.array(h["robot"])
    xp = xr + (robot["radius"] + r_p + 5e-4) * n
    case = {"model": model, **WALTON, "radius": r_p, "linear_damping": 0.0, "angular_damping": 0.0,
            "period": 0.002, "substeps": 5, "duration": 2 * BACK + 0.02,
            "state": [*(xp - BACK * vp).tolist(), 0.0, *vp.tolist(), h["w_puck_pre"]],
            "hovercraft": {"state": [*(xr - BACK * vr).tolist(), 0.0, *vr.tolist(), h["w_robot_pre"]],
                           "radius": robot["radius"], "mass": robot["mass"], "inertia": robot["inertia"]}}
    out = subprocess.run([tool], input=yaml.safe_dump(case), capture_output=True, text=True, check=True).stdout
    last = out.strip().splitlines()[-1].split(",")
    return np.array(last[4:6], float), float(last[6]), float(last[12])


def main():
    hits_file = yaml.safe_load(open(sys.argv[1]))
    tool = os.path.join(get_package_prefix("holohover_simulator"), "lib", "holohover_simulator", "collision_replay")
    hits = [h for h in hits_file["hits"] if "reject" not in h]
    robot, r_p = hits_file["robot"], hits_file["puck"]["radius"]
    print(f"{len(hits)} hits, {sys.argv[1]}")
    rows = [[h["bag"], *h["v_puck_post"], h["w_puck_post"]] for h in hits]
    print(f"{'model':8} {'exit dir [deg]':>15} {'exit speed [m/s]':>17} {'bias [m/s]':>11} {'w puck [rad/s]':>15} {'w robot [rad/s]':>16}")
    for model in ("box2d", "walton"):
        d, s, w, wr = [], [], [], []
        for h in hits:
            v, wp, wh = replay(tool, h, model, robot, r_p)
            rows[len(d)] += [*v.tolist(), wp]
            vm = np.array(h["v_puck_post"])
            d.append(math.degrees(math.atan2(v[1], v[0]) - math.atan2(vm[1], vm[0])))
            s.append(np.linalg.norm(v) - np.linalg.norm(vm))
            w.append(wp - h["w_puck_post"])
            wr.append(wh - h["w_robot_post"])
        d = (np.array(d) + 180) % 360 - 180
        rms = lambda a: float(np.sqrt(np.mean(np.square(a))))
        print(f"{model:8} {rms(d):15.1f} {rms(s):17.3f} {np.mean(s):+11.3f} {rms(w):15.2f} {rms(wr):16.2f}")
    if len(sys.argv) > 2:
        with open(sys.argv[2], "w") as f:
            f.write("bag,vx,vy,w,box2d_vx,box2d_vy,box2d_w,walton_vx,walton_vy,walton_w\n")
            f.writelines(",".join(str(x) for x in r) + "\n" for r in rows)


if __name__ == "__main__":
    main()
