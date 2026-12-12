"""Dump the chosen platform layout (assets/platform.json) as plain JSON for the mechanical design package:
every part (oriented box / cylinder, mass, group, T-slot profile), arm mount frames, cut list, mass budget.

    cd sim && PYTHONPATH=../cad .venv/bin/python -m lunar.design_dump ../Mobile_Manipulator_Design_Package/data/layout_H_geometry.json
"""
from __future__ import annotations

import json
import sys

import numpy as np

from . import robot as RB, tslot as TS
from mobile_platform import kin, layout as L


def part_dict(p):
    d = dict(name=p.name, kind=p.kind, group=p.group, color=p.color, mass_kg=float(p.mass), collide=bool(p.collide),
             profile=getattr(p, "profile", None))
    if p.kind == "box":
        d.update(center=p.c.tolist(), R=np.asarray(p.R).tolist(), size=(2 * p.h).tolist())
    else:
        d.update(p0=p.p0.tolist(), p1=p.p1.tolist(), r=float(p.r))
    return d


def main(out):
    spec = RB.load_spec()
    d = RB.design(spec)
    mounts = RB.mount_frames(d)
    parts = [part_dict(p) for p in d.parts if p.name not in ("tyre", "rim")]
    groups = {}
    for p in d.parts:
        groups[p.group] = groups.get(p.group, 0.0) + float(p.mass)
    m_fixed, mp = d.fixed_mass()
    arms_moving = 2 * (kin.MASS - kin.M_FIXED + kin.M_TOOL)
    data = dict(
        spec=spec,
        units="m, kg; robot base frame: x forward, y left, z up, origin at the chassis centre on the ground",
        base=dict(name="Super Mega Bot", length=L.BASE_L, width=L.BASE_W, wheelbase=L.WHEELBASE, track=L.TRACK,
                  tyre_radius=L.TYRE_R, tyre_width=L.TYRE_W, deck_top_z=L.DECK_Z, deck_half=0.419, mass_kg=L.M_BASE,
                  payload_rating_kg=L.PAYLOAD_RATING),
        components=dict(cabinet=dict(size=L.CAB, mass_kg=L.M_CAB, qty=2), battery=dict(size=L.BATT, mass_kg=L.M_BATT),
                        inverter=dict(size=L.INV, mass_kg=L.M_INV), compute=dict(size=L.CPU, mass_kg=L.M_CPU)),
        arm=dict(model="KUKA LBR iiwa 14 R820", mass_kg=kin.MASS, tool_mass_kg=kin.M_TOOL,
                 tool="Robotiq 2F-85 + RealSense D415 + bracket"),
        mounts=[dict(arm="LR"[i], R=R.tolist(), t=t.tolist(), a1_axis=R[:, 2].tolist()) for i, (R, t) in enumerate(mounts)],
        parts=parts,
        bom=TS.bom(d),
        mass=dict(by_group=groups, fixed_total_kg=float(m_fixed), fixed_cog=(mp / m_fixed).tolist(),
                  arms_moving_kg=float(arms_moving), total_with_arms_kg=float(m_fixed + arms_moving)),
    )
    json.dumps(data)
    with open(out, "w") as f:
        json.dump(data, f, indent=1, default=float)
    print("wrote", out, len(parts), "parts")


if __name__ == "__main__":
    main(sys.argv[1])
