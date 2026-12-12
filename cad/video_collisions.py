"""Gripper collision audit for the assembly videos (animate.SETUPS): replays each video's timeline and reports
every instant where a gripper (housing, fingers, knuckles) penetrates the panel/box, the voxels, the
neighbouring hardware or the other gripper by more than TOL mm.

Intended contact is allowed: the fingertip groups (L, R) may touch the part they grasp (keys, handles, tabs),
up to GRASP_TOL mm (fingertip pegs sit in the key sockets with 0.05 mm clearance).

Method: surface samples (~SPACING mm apart) of each moving mesh, signed distance to the other closed meshes
(VTK implicit poly-data distance), both directions, AABB culled.
Usage:  ../.venv/bin/python video_collisions.py [R1 R2-RD ...] [--fps 10] [--json out.json]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import pyvista as pv
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

import animate as A
import animate_boxes_multi  # noqa: F401  (registers M setups)
import animate_boxes_single  # noqa: F401  (registers B setups)
import animate_round2  # noqa: F401  (registers R setups)
from voxel_panels.gripper import gripper_local
from voxel_panels.render import to_poly
from voxel_panels.voxel import voxel_cell
from voxel_panels import wall

for _k, _fn in animate_boxes_multi.SETUPS.items():        # M setups return (setup, poster time)
    A.SETUPS.setdefault(_k, (lambda f=_fn: f()[0]))

TOL = 0.6
GRASP_TOL = 2.5
SPACING = 2.5
GRASPED = ("key", "Key", "handle", "Handle", "tab", "Tab", "Grasp", "grasp", "rib", "contact pads")


def sample_surface(poly: pv.PolyData, spacing=SPACING, rng=np.random.default_rng(0)) -> np.ndarray:
    poly = poly.triangulate()
    V = np.asarray(poly.points)
    F = np.asarray(poly.faces).reshape(-1, 4)[:, 1:]
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.maximum((area / spacing ** 2).astype(int), 0)
    n += rng.random(len(area)) < (area / spacing ** 2 - n)
    idx = np.repeat(np.arange(len(F)), n)
    r1, r2 = rng.random(len(idx)), rng.random(len(idx))
    s = np.sqrt(r1)
    P = (1 - s)[:, None] * a[idx] + (s * (1 - r2))[:, None] * b[idx] + (s * r2)[:, None] * c[idx]
    return np.vstack([V, P])


class Body:
    def __init__(self, name, group, poly, moving):
        self.name, self.group, self.moving = name, group, moving
        poly = poly.clean().triangulate()         # keep OCC's outward ordering (the sign depends on it)
        self.poly = poly
        self.pts = sample_surface(poly)
        self.lo, self.hi = np.asarray(poly.bounds[::2]), np.asarray(poly.bounds[1::2])
        self.f = vtk.vtkImplicitPolyDataDistance()
        self.f.SetInput(poly)
        self.f.SetTolerance(1e-6)

    def corners(self):
        return np.array([[x, y, z] for x in (self.lo[0], self.hi[0]) for y in (self.lo[1], self.hi[1])
                         for z in (self.lo[2], self.hi[2])])

    def world_box(self, M):
        C = self.corners() @ M[:3, :3].T + M[:3, 3]
        return C.min(0), C.max(0)

    def depth(self, P_local):
        """Max penetration depth [mm] of local-frame points into this body (0 if none)."""
        if len(P_local) == 0:
            return 0.0, None
        out = vtk.vtkDoubleArray()
        self.f.FunctionValue(numpy_to_vtk(np.ascontiguousarray(P_local, float), deep=1), out)
        d = vtk_to_numpy(out)
        cand = np.where(d < -0.3)[0]
        if len(cand) == 0:
            return 0.0, None
        # confirm with ray parity (the distance sign is unreliable near unsewn tessellation seams)
        inside = pv.PolyData(np.ascontiguousarray(P_local[cand], float)).select_interior_points(
            self.poly, check_surface=False)["selected_points"].astype(bool)
        cand = cand[inside]
        if len(cand) == 0:
            return 0.0, None
        k = cand[int(np.argmin(d[cand]))]
        return float(-d[k]), P_local[k]


def bodies_for(s, key):
    moving, static = [], []
    g = gripper_local()
    for prefix in s.grippers:
        for k, items in g.items():
            grp = prefix if k == "body" else prefix + k
            for i, (shp, _) in enumerate(items):
                p = to_poly(shp)
                if p is not None:
                    moving.append(Body(f"{prefix}:{k}{i}", grp, p, True))
    for part in s.parts:
        if part.name.startswith("Payload bay"):
            continue
        p = to_poly(part.shape)
        if p is not None:
            static.append(Body(part.name, s.group(part), p, False))
    vox = s.scene.get("solids") or voxel_cell().solids()
    for i, sld in enumerate(vox):
        p = to_poly(sld)
        if p is not None:
            static.append(Body(f"voxel{i}", "static", p, False))
    ctx = s.scene.get("context", wall.context() if "solids" not in s.scene else [])
    for i, (shp, _) in enumerate(ctx):
        p = to_poly(shp)
        if p is not None:
            static.append(Body(f"context{i}", "static", p, False))
    return moving, static


def overlap(a, b, pad=0.5):
    return np.all(a[0] <= b[1] + pad) and np.all(b[0] <= a[1] + pad)


def audit(key, fps=10.0, verbose=False):
    s = A.SETUPS[key]()
    total, at = A.timeline(s, key)
    moving, static = bodies_for(s, key)
    hits = []
    n = int(round(total * fps))
    for i in range(n + 1):
        t = i / fps
        st, cap, phase = at(t)
        mats = st["M"]
        M = {b: mats.get(b.group, np.eye(4)) for b in moving + static}
        box = {b: b.world_box(M[b]) for b in moving + static}
        for ia, a in enumerate(moving):
            Ma = M[a]
            Pa = a.pts @ Ma[:3, :3].T + Ma[:3, 3]
            for b in static + moving[ia + 1:]:
                if b.moving and b.name.split(":")[0] == a.name.split(":")[0]:
                    continue                                      # same gripper
                if not overlap(box[a], box[b]):
                    continue
                Mb = M[b]
                Mbi = np.linalg.inv(Mb)
                Pab = Pa @ Mbi[:3, :3].T + Mbi[:3, 3]
                lo, hi = b.lo - 1, b.hi + 1
                m = np.all((Pab >= lo) & (Pab <= hi), 1)
                d1, p1 = b.depth(Pab[m])
                Pb = b.pts @ Mb[:3, :3].T + Mb[:3, 3]
                Pba = Pb @ np.linalg.inv(Ma)[:3, :3].T + np.linalg.inv(Ma)[:3, 3]
                m2 = np.all((Pba >= a.lo - 1) & (Pba <= a.hi + 1), 1)
                d2, p2 = a.depth(Pba[m2])
                d = max(d1, d2)
                finger = a.group[-1:] in ("L", "R") and not b.moving
                tol = GRASP_TOL if (finger and b.name.startswith(GRASPED)) or (finger and any(
                    w in b.name for w in GRASPED)) else TOL
                if d > tol:
                    pw = (p1 @ Mb[:3, :3].T + Mb[:3, 3]) if d1 >= d2 else (p2 @ Ma[:3, :3].T + Ma[:3, 3])
                    Mp = M[next((x for x in static if x.group == "panel"), b)] if False else mats.get("panel", np.eye(4))
                    pl = np.linalg.inv(Mp) @ np.append(pw, 1.0)
                    hits.append(dict(t=round(t, 2), phase=phase, a=a.name, b=b.name, depth=round(d, 1),
                                     at=[round(float(x), 1) for x in pw], local=[round(float(x), 1) for x in pl[:3]],
                                     cap=cap))
                    if verbose:
                        print(f"  t={t:5.2f} {phase:7s} {a.name:10s} x {b.name:34s} {d:5.1f} mm  {cap}", flush=True)
    return hits, total


def summarise(hits):
    """Group consecutive hits by (a-gripper, b) into intervals."""
    out = {}
    for h in hits:
        k = (h["a"], h["b"])
        o = out.setdefault(k, dict(t0=h["t"], t1=h["t"], depth=0.0, cap=h["cap"], at=h["at"], local=h["local"]))
        o["t1"] = h["t"]
        if h["depth"] > o["depth"]:
            o["depth"], o["at"], o["cap"], o["local"] = h["depth"], h["at"], h["cap"], h["local"]
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="*")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--json", default="")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    keys = [k.upper() for k in a.keys] or list(A.SETUPS)
    res = {}
    for k in keys:
        t0 = time.time()
        try:
            hits, total = audit(k, a.fps, a.v)
        except Exception as e:                      # noqa: BLE001
            print(f"[{k}] ERROR {e}", flush=True)
            continue
        sm = summarise(hits)
        res[k] = dict(n=len(hits), worst=max([h["depth"] for h in hits], default=0.0),
                      pairs=[dict(gripper=g, other=b, **v) for (g, b), v in sm.items()])
        print(f"[{k}] {len(hits)} hit samples, worst {res[k]['worst']} mm ({time.time() - t0:.0f}s)", flush=True)
        for (g, b), v in sm.items():
            print(f"    {g} x {b}: t {v['t0']}-{v['t1']} s, {v['depth']} mm at {v['at']} (panel frame {v['local']})"
                  f"  [{v['cap']}]", flush=True)
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1))
