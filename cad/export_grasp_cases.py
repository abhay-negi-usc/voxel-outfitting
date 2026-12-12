"""Export the grasp-wrench test cases for the Newton contact-dynamics study (sim/grasp/wrench.py).

For every design (C1-C26, B1-B7, M1-M6, R1..R4-RD): total mass, centre of mass, an approximate inertia
(uniform box over the installed hardware's bounding box), the carry grasp(s) (grip point + yaw) and the
load points: the corners of the part where it meets the wall (the far corners that touch neighbours
first). Everything is in the face frame (mm, Z out of the wall); the sim turns it into the gripper frame.

Usage:  ../.venv/bin/python export_grasp_cases.py [keys...]   ->  out/sim/grasp_cases.json
"""
from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path

import numpy as np

from build_all import MODULES as C_MODULES
from build_boxes_multi import MODULES as M_MODULES
from build_boxes_single import MODULES as B_MODULES
from voxel_panels.common import DENSITY
from voxel_panels.r2 import designs as D

OUT = Path(__file__).resolve().parents[1] / "out" / "sim"


def builders():
    for m in C_MODULES:
        yield "C" + m.split("_")[0][1:], lambda m=m: importlib.import_module(f"voxel_panels.concepts.{m}").build()
    for m in B_MODULES:
        yield "B" + m.split("_")[0][1:], lambda m=m: importlib.import_module(f"voxel_boxes.single.{m}").build()
    for m in M_MODULES:
        yield "M" + m.split("_")[0][1:], lambda m=m: importlib.import_module(f"voxel_boxes.multi.{m}").build()
    for k in D.BUILDERS:
        yield k, lambda k=k: D.build(k)


def case(key: str, c) -> dict:
    m_tot, mc = 0.0, np.zeros(3)
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for p in c.parts:
        rho = DENSITY.get(p.material.split(" (")[0], 1.2e-3)
        m = p.shape.volume * rho * p.qty / 1000.0                    # kg
        if m <= 0:
            continue
        ctr = p.shape.center()
        m_tot += m
        mc += m * np.array([ctr.X, ctr.Y, ctr.Z])
        bb = p.shape.bounding_box()
        lo = np.minimum(lo, [bb.min.X, bb.min.Y, bb.min.Z])
        hi = np.maximum(hi, [bb.max.X, bb.max.Y, bb.max.Z])
    com = mc / m_tot
    ext = hi - lo
    I = m_tot / 12.0 * np.array([ext[1] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[1] ** 2])
    two_arm = key.startswith("M")                                    # 2x3 boxes: both arms carry, one key each
    carry = c.grasp if two_arm else c.grasp[:1]
    z_wall = max(lo[2], 0.0)                                         # where the part meets the wall
    corners = [[x, y, z_wall] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]
    return dict(key=key, title=c.title, mass_kg=round(m_tot, 4), com_mm=com.round(2).tolist(),
                inertia_kgmm2=I.round(1).tolist(), bbox_mm=[lo.round(2).tolist(), hi.round(2).tolist()],
                grasps=[dict(center=[float(v) for v in g["center"]], yaw=float(g["yaw"]), jaw=float(g["jaw"]))
                        for g in carry],
                corners_mm=[[round(float(v), 2) for v in cc] for cc in corners], arms=2 if two_arm else 1)


def main(keys):
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "grasp_cases.json"
    res = json.loads(path.read_text()) if (keys and path.exists()) else {}
    for k, fn in builders():
        if keys and k not in keys:
            continue
        c = fn()
        res[k] = case(k, c)
        r = res[k]
        print(f"{k:6s} {r['mass_kg']:7.3f} kg  com {r['com_mm']}  grasps {len(r['grasps'])}", flush=True)
    path.write_text(json.dumps(res, indent=1))
    print("wrote", path, len(res))


if __name__ == "__main__":
    main(sys.argv[1:])
