"""Validate a scenario in the Newton simulation: per-frame clearances from the simulated state.

Uses the iiwa 14 collision spheres of the Menagerie model as imported into the Newton model (shape_type
SPHERE on each arm's link bodies) and the simulated body poses; platform parts are the layout's OBBs.
    .venv/bin/python -m lunar.validate panel box1 box2        -> ../out/sim/validate.json
"""
from __future__ import annotations

import json
import sys

import numpy as np

import newton

from . import plan as PL
from . import robot as RB
from . import run as RN
from .paths import OUT


def arm_spheres(model, H):
    """Per arm: (body index, local centre, radius) for the collision spheres of links 1..7 (link0 is the
    fixed base on its mount)."""
    st = model.shape_type.numpy()
    sb = model.shape_body.numpy()
    tf = model.shape_transform.numpy()
    sc = model.shape_scale.numpy()
    out = []
    for bodies in H.arm_bodies:
        ids = [k for k in range(len(st)) if st[k] == int(newton.GeoType.SPHERE) and sb[k] in bodies[1:]]
        out.append(dict(body=sb[ids], p=tf[ids, :3], r=sc[ids, 0], link=np.array([bodies.index(b) for b in sb[ids]])))
    return out


def world_points(bq, S):
    q = bq[S["body"]]
    x, y, z, w = q[:, 3], q[:, 4], q[:, 5], q[:, 6]
    p = S["p"]
    # rotate p by quaternion (x, y, z, w)
    t = 2 * np.cross(np.stack([x, y, z], 1), p)
    return q[:, :3] + p + w[:, None] * t + np.cross(np.stack([x, y, z], 1), t)


def obb_dist(X, c, R, h):
    q = np.abs((X - c) @ R) - h
    return np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(-1), 0)


def platform_obbs(D):
    out = []
    for p in D.parts:
        if p.group in ("hidden", "detail", "sensor") or p.name in ("tyre", "rim") or p.name.endswith("iiwa base"):
            continue
        c, R, h = p.obb()
        out.append((p.name, c, R, h))
    return out


def validate(name):
    r = RN.Runner(name, 320, 180, render=False)
    model, H, plan = r.sc.model, r.H, r.plan
    S = arm_spheres(model, H)
    obbs = platform_obbs(PL.D)
    n = int(plan.duration * RN.FPS)
    tt = plan.site["t"]
    worst = dict(arm_arm=(np.inf, 0), arm_platform=(np.inf, 0, ""), track_deg=0.0)
    series = []
    for f in range(n):
        t = r.step_frame(f)
        bq = r.s0.body_q.numpy()
        B = RN.mat_from_bodyq(bq[H.base])
        Bi = np.linalg.inv(B)
        P = [world_points(bq, s) for s in S]
        PB = [p @ Bi[:3, :3].T + Bi[:3, 3] for p in P]
        dd = np.linalg.norm(P[0][:, None] - P[1][None], axis=-1) - (S[0]["r"][:, None] + S[1]["r"][None])
        aa = float(dd.min())
        ap, apn = np.inf, ""
        for a in (0, 1):
            lab = "LR"[a]
            m = S[a]["link"] >= 2                      # links 2..7 (1 sits on the mount)
            for nm, c, R, h in obbs:
                if nm.startswith(lab + " ") and S[a]["link"][m].min() < 3 and ("pedestal" in nm or "adapter" in nm):
                    mm = m & (S[a]["link"] >= 3)
                else:
                    mm = m
                if not mm.any():
                    continue
                dv = float((obb_dist(PB[a][mm], c, R, h) - S[a]["r"][mm]).min())
                if dv < ap:
                    ap, apn = dv, nm
        q = r.s0.joint_q.numpy()
        trk = 0.0
        for a in (0, 1):
            qa = np.array([q[i] for i in H.arm_q[a]]) * RB.SIGNS
            trk = max(trk, float(np.degrees(np.abs(PL.wrap(qa - plan.arms[a].q(t))).max())))
        if aa < worst["arm_arm"][0]:
            worst["arm_arm"] = (aa, t)
        if ap < worst["arm_platform"][0]:
            worst["arm_platform"] = (ap, t, apn)
        worst["track_deg"] = max(worst["track_deg"], trk) if t > 0.5 else worst["track_deg"]
        series.append((round(t, 3), round(aa, 4), round(ap, 4)))
    poses = r._payload_poses(r.s0.body_q.numpy())
    Mi = plan.site["M"]
    place = {}
    for bk, M in poses.items():
        dR = Mi[:3, :3].T @ M[:3, :3]
        place[bk] = dict(pos_mm=float(np.linalg.norm(M[:3, 3] - Mi[:3, 3]) * 1000),
                         rot_deg=float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))))
    out = dict(scenario=name, key=plan.key, layout=RB.load_spec(), standoff=plan.site["standoff"],
               dy=plan.site["y_offset"], arms=plan.site["arms"],
               min_arm_arm_m=worst["arm_arm"][0], t_arm_arm=worst["arm_arm"][1],
               min_arm_platform_m=worst["arm_platform"][0], t_arm_platform=worst["arm_platform"][1],
               arm_platform_part=worst["arm_platform"][2], max_tracking_deg=worst["track_deg"], placement=place,
               finite=bool(np.isfinite(r.s0.joint_q.numpy()).all()), series=series)
    return out


if __name__ == "__main__":
    names = sys.argv[1:] or ["panel", "box1", "box2"]
    res = {}
    for nm in names:
        v = validate(nm)
        res[nm] = v
        print(f"{nm}: arm-arm min {v['min_arm_arm_m'] * 1000:.0f} mm @ {v['t_arm_arm']:.1f}s, arm-platform min "
              f"{v['min_arm_platform_m'] * 1000:.0f} mm @ {v['t_arm_platform']:.1f}s ({v['arm_platform_part']}), "
              f"tracking {v['max_tracking_deg']:.2f} deg, placement "
              + ", ".join(f"{k} {p['pos_mm']:.1f} mm/{p['rot_deg']:.1f} deg" for k, p in v["placement"].items()),
              flush=True)
    tag = RB.load_spec().get("key", "X")
    (OUT / f"validate_{tag}.json").write_text(json.dumps(res, default=float))
