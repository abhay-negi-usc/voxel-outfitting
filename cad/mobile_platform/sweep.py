"""Coarse parameter sweep of every layout family (parallel), saved to out/platform/sweep.json.

    ../.venv/bin/python -m mobile_platform.sweep            # from cad/
"""
from __future__ import annotations

import itertools
import json
import os
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from . import evaluate as E, layout as L

OUT = Path(__file__).resolve().parents[2] / "out" / "platform"
MAX_HEIGHT = 2.0       # stowed, m (standard 2.03 m door)

GRIDS = {
    "deck": dict(x_m=[0.25, 0.30, 0.35], y_m=[0.18, 0.24, 0.30], h_p=[0.1, 0.2, 0.3, 0.4, 0.5],
                 alpha=[0, 30, 60, 75, 90, 105], beta=[-20, 0, 20, 40]),
    "torso": dict(H=[0.95, 1.05, 1.15, 1.25, 1.35], elev=[-45, -30, -15, 0, 15, 30, 45, 60],
                  yaw=[15, 30, 45, 60, 75, 90], x_c=[0.03, 0.169]),
    "inverted": dict(H=[1.15, 1.22, 1.30, 1.40, 1.55], x_m=[0.35, 0.45, 0.55], y_m=[0.22, 0.30, 0.36],
                     eps=[15, 30, 45], beta=[0, 20]),
}


def summarise(r, d):
    keep = {k: r[k] for k in ("key", "name", "family", "params", "mass", "stow", "mount", "worst_reach", "camera")}
    for z in ("wall", "wall_pair", "table", "floor", "box"):
        keep[z] = {k: v for k, v in r[z].items() if not isinstance(v, list)}
    for p in E.PROFILES:
        keep[f"score_{p}"] = r[f"score_{p}"]
    return keep


def run_one(args):
    fam, params, g, n_psi, ss = args
    d = L.make(fam, "sweep", **params)
    bad = d.interferences()
    if bad:
        return dict(family=fam, params=params, valid=False, why=f"interference {bad[0]}")
    try:
        r = E.evaluate(d, g=g, n_psi=n_psi, stand_step=ss, keep_maps=False)
    except Exception as ex:  # noqa: BLE001
        return dict(family=fam, params=params, valid=False, why=repr(ex))
    s = summarise(r, d)
    s["valid"] = bool(all(r["stow"]["ok"]) and r["stow"]["height"] <= MAX_HEIGHT)
    s["why"] = "" if s["valid"] else ("stow collision" if not all(r["stow"]["ok"]) else "too tall")
    return s


def jobs(g=0.1, n_psi=16, ss=0.1):
    out = []
    for fam, grid in GRIDS.items():
        keys = list(grid)
        for vals in itertools.product(*grid.values()):
            p = dict(zip(keys, vals))
            if fam == "deck" and p["alpha"] == 0 and p["beta"] != 0:
                continue                      # yaw is meaningless for a vertical axis
            out.append((fam, p, g, n_psi, ss))
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    J = jobs()
    t = time.time()
    with Pool(max(1, (os.cpu_count() or 4) - 2)) as pool:
        res = []
        for i, r in enumerate(pool.imap_unordered(run_one, J, chunksize=2)):
            res.append(r)
            if i % 200 == 0:
                print(f"{i}/{len(J)}  {time.time() - t:.0f}s", flush=True)
    (OUT / "sweep.json").write_text(json.dumps(res, default=float))
    ok = [r for r in res if r["valid"]]
    print(f"{len(res)} evaluated, {len(ok)} valid, {time.time() - t:.0f}s")
    for fam in GRIDS:
        best = sorted([r for r in ok if r["family"] == fam], key=lambda r: -r["score_balanced"])[:5]
        for r in best:
            print(fam, round(r["score_balanced"], 3), r["params"],
                  {z: round(r[z]["score"], 2) for z in ("wall", "wall_pair", "table", "floor", "box")})


if __name__ == "__main__":
    main()
