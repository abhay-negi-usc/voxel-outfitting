"""Local refinement of the best coarse-sweep layouts per architecture class at full resolution,
then the final per-option evaluation (with maps) -> out/platform/options.json + maps.npz.

    ../.venv/bin/python -m mobile_platform.refine          # from cad/, after sweep
"""
from __future__ import annotations

import json
import os
import pickle
import time
from collections import defaultdict
from multiprocessing import Pool

import numpy as np

from . import evaluate as E, layout as L
from .sweep import OUT, MAX_HEIGHT, summarise

ZONES = ("wall", "wall_pair", "table", "floor", "box")
CLASSES = {
    "A": ("Upright deck pair", "deck", lambda p: p["alpha"] == 0),
    "B": ("Forward-tilted deck pair", "deck", lambda p: 0 < p["alpha"] < 75),
    "C": ("V-torso, shoulders up and out", "torso", lambda p: p["elev"] >= 30),
    "D": ("Angled shoulders on a torso", "torso", lambda p: p["elev"] < 30),
    "E": ("Hung from a front gantry", "inverted", lambda p: True),
    "F": ("Front-facing deck pair", "deck", lambda p: p["alpha"] >= 75),
}
STEPS = {
    "deck": dict(x_m=0.025, y_m=0.03, h_p=0.05, alpha=7.5, beta=10),
    "torso": dict(H=0.05, elev=7.5, yaw=7.5, x_c=0.05),
    "inverted": dict(H=0.05, x_m=0.05, y_m=0.03, eps=7.5, beta=10),
}
BOUNDS = {
    "deck": dict(x_m=(0.20, 0.35), y_m=(0.15, 0.31), h_p=(0.0, 0.6), alpha=(0, 105), beta=(-30, 45)),
    "torso": dict(H=(0.95, 1.5), elev=(-50, 80), yaw=(0, 90), x_c=(-0.1, 0.169)),
    "inverted": dict(H=(1.10, 1.85), x_m=(0.15, 0.55), y_m=(0.15, 0.37), eps=(0, 60), beta=(0, 30)),
}
FINE = dict(g=0.05, n_psi=24, stand_step=0.05)


def classify(r):
    for k, (_, fam, f) in CLASSES.items():
        if r["family"] == fam and f(r["params"]):
            return k
    return None


def rel(r, mx, prof="balanced"):
    w = E.PROFILES[prof]
    return sum(w[z] * r[z]["score"] / mx[z] for z in ZONES)


def run_fine(args):
    cls, fam, params = args
    d = L.make(fam, cls, **params)
    if d.interferences():
        return None
    r = E.evaluate(d, keep_maps=False, **FINE)
    s = summarise(r, d)
    s["valid"] = bool(all(r["stow"]["ok"]) and r["stow"]["height"] <= MAX_HEIGHT)
    s["cls"] = cls
    return s if s["valid"] else None


def neighbours(fam, p, cls):
    out = [dict(p)]
    for k, st in STEPS[fam].items():
        for sgn in (-1, 1):
            q = dict(p)
            lo, hi = BOUNDS[fam][k]
            q[k] = float(np.clip(p[k] + sgn * st, lo, hi))
            if q != p and CLASSES[cls][2](q):
                out.append(q)
    return out


def main(top=3):
    sweep = [r for r in json.loads((OUT / "sweep.json").read_text()) if r["valid"]]
    mx = {z: max(r[z]["score"] for r in sweep) for z in ZONES}
    by = defaultdict(list)
    for r in sweep:
        c = classify(r)
        if c:
            by[c].append(r)
    jobs, seen = [], set()
    for c, rs in by.items():
        rs.sort(key=lambda r: -rel(r, mx))
        for r in rs[:top]:
            for q in neighbours(r["family"], r["params"], c):
                key = (c, tuple(sorted(q.items())))
                if key not in seen:
                    seen.add(key)
                    jobs.append((c, r["family"], q))
    t = time.time()
    print(f"refining {len(jobs)} layouts", flush=True)
    with Pool(max(1, (os.cpu_count() or 4) - 2)) as pool:
        res = [r for r in pool.imap_unordered(run_fine, jobs) if r]
    print(f"done in {time.time() - t:.0f}s", flush=True)
    (OUT / "refine.json").write_text(json.dumps(res, default=float))
    mxf = {z: max(r[z]["score"] for r in res) for z in ZONES}
    picks = {}
    for c in CLASSES:
        rs = [r for r in res if r["cls"] == c]
        best = max(rs, key=lambda r: rel(r, mxf))
        picks[c] = best
        print(c, round(rel(best, mxf), 3), best["params"])
    # final evaluation with maps
    final = {}
    for c, b in picks.items():
        d = L.make(b["family"], c, name=CLASSES[c][0], **b["params"])
        r = E.evaluate(d, g=0.05, n_psi=36, stand_step=0.05, keep_maps=True)
        r.pop("_stow")
        final[c] = r
        print(c, "final", {z: round(r[z]["score"], 3) for z in ZONES}, flush=True)
    with open(OUT / "options.pkl", "wb") as f:
        pickle.dump(final, f)


if __name__ == "__main__":
    main()
