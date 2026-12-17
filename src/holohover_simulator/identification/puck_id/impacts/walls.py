"""Puck-wall impacts of reviewed recordings, fitted by contact regime (regimes.py).

    uv run identify.py walls BAG [BAG ...]      -> walls.yaml next to the bag (or in the bags' common folder)

Uses the `kind: wall` events of segments.yaml (velocities and spin before / after from the local line fits of
`identify.py segment`) that lie in a reviewed wall_impact segment. The wall does not move:
u_t = v.t - r w, and M_t = m kappa / (1 + kappa) (m / 3 for a uniform disc).
"""

import os

import numpy as np

from puck_id import data
from puck_id.impacts import regimes


def measure(seg_file, r_p):
    """Per wall impact: u_n, e_n, u_t before / after, velocity change along n and t."""
    s = data.load_yaml(seg_file)
    walls = {w["name"]: np.array(w["normal"], float) for w in s["walls"]}
    windows = [(g["t0"], g["t1"]) for g in s["segments"] if g["label"] == "wall_impact"]
    out = []
    for e in s["events"]:
        if e["kind"] != "wall" or not any(a <= e["t"] <= b for a, b in windows):
            continue
        n = walls[e["wall"]] / np.linalg.norm(walls[e["wall"]])  # into the table
        t = np.array([-n[1], n[0]])
        v0, v1 = np.array(e["v_pre"], float), np.array(e["v_post"], float)
        if v0 @ n > -0.1 or v1 @ n < 0.05:  # not a clean bounce
            continue
        dv = v1 - v0
        out.append(
            {
                "t": e["t"],
                "wall": e["wall"],
                "u_n": float(-(v0 @ n)),
                "e_n": float(-(v1 @ n) / (v0 @ n)),
                "u_t_pre": float(v0 @ t - r_p * e["w_pre"]),
                "u_t_post": float(v1 @ t - r_p * e["w_post"]),
                "p_n": float(dv @ n),
                "p_t": float(dv @ t),
            }
        )
    return out


def run(bags, cfg, out=None):
    kappa = cfg["puck"]["kappa"]
    impacts, out_dirs = [], []
    for bag in bags:
        _, out_dir = data.bag_paths(bag)
        seg_file = os.path.join(out_dir, "segments.yaml")
        if not os.path.exists(seg_file):
            raise SystemExit(f"{seg_file} not found, run `identify.py segment` and `review` first")
        found = measure(seg_file, cfg["puck"]["radius"])
        name = os.path.basename(out_dir.rstrip("/"))
        print(f"{name}: {len(found)} wall impacts")
        impacts += [{"bag": name, **h} for h in found]
        out_dirs.append(out_dir)
    if len(impacts) < 3:
        raise SystemExit(f"only {len(impacts)} wall impacts")
    col = lambda k: [h[k] for h in impacts]
    r = regimes.fit(
        col("e_n"),
        col("u_t_pre"),
        col("u_t_post"),
        col("p_n"),
        col("p_t"),
        kappa / (1 + kappa),
        cfg["regimes"]["wall_min_slip"],
    )
    for h, s in zip(impacts, r["slide"]):
        h["regime"] = "slide" if s else "stick"
    if out is None:
        out = os.path.join(out_dirs[0] if len(out_dirs) == 1 else os.path.commonpath(out_dirs), "walls.yaml")
    doc = {
        "bags": out_dirs,
        "puck": cfg["puck"],
        "parameters": regimes.report(r),
        "impacts": [{k: round(v, 4) if isinstance(v, float) else v for k, v in h.items()} for h in impacts],
    }
    data.save_yaml(out, doc, header="Puck-wall impacts (identify.py walls): Walton parameters fitted by regime.")
    print(regimes.summary(r, "walls"))
    print(f"wrote {out}")
    return r, impacts
