"""Close-up stills of the arm mounts (T-slot structure) in the Newton scene -> out/sim/mount_*.jpg

    cd sim && PYTHONPATH=../cad .venv/bin/python -m lunar.mount_still
"""
from __future__ import annotations

import numpy as np
from PIL import Image

from . import run as RN
from .paths import OUT

VIEWS = {   # (azimuth offset from the sun [deg], distance, height, target in the base frame, fov)
    "a": (-10.0, 2.7, 1.45, (0.2, 0.0, 0.6), 34.0),
    "b": (-60.0, 1.9, 0.75, (0.25, -0.35, 0.6), 34.0),
}


def main(scen="box1", tag=""):
    r = RN.Runner(scen, 1600, 1000)
    import newton
    t = r.step_frame(0)
    B, _, _ = RN.base_pose(r.plan, t)
    m = r.sc.model                                   # arms parked (end of the job), payload out of view
    q = r.s0.joint_q.numpy()
    for a in (0, 1):
        for k, idx in enumerate(r.H.arm_q[a]):
            q[idx] = RN.RB.SIGNS[k] * r.plan.arms[a].q(r.plan.duration)[k]
    yaw = RN.SUN_AZ - np.deg2rad(25.0)                 # turn the robot to face the sun for the stills
    B = B.copy()
    B[:3, :3] = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1.0]])
    rq = RN.RB.quat_from_R(B[:3, :3])
    q[r.H.base_q:r.H.base_q + 7] = [*B[:3, 3], rq[0], rq[1], rq[2], rq[3]]
    for iq in r.sc.payload_q.values():
        q[iq:iq + 7] = [0, 0, -5, 0, 0, 0, 1]
    r.s0.joint_q.assign(q)
    newton.eval_fk(m, r.s0.joint_q, r.s0.joint_qd, r.s0)
    for nm, (daz, dist, hz, g, fov) in VIEWS.items():
        az = RN.SUN_AZ + np.deg2rad(daz)
        tw = (B @ np.r_[g, 1.0])[:3]
        cam = r.viewer.camera
        cam.fov = fov
        cam.pos = cam._as_vec3(tw + np.array([dist * np.cos(az), dist * np.sin(az), hz]))
        cam.look_at(tw)
        r.viewer.begin_frame(t)
        r.viewer.log_state(r.s0)
        r.viewer.end_frame()
        img = r.viewer.get_frame().numpy()
        Image.fromarray(img).save(OUT / f"mount_{nm}{tag}.jpg", quality=90)
        print("wrote", OUT / f"mount_{nm}{tag}.jpg")


if __name__ == "__main__":
    import os
    main(tag=f"_{RN.RB.load_spec()['key']}" if os.environ.get("LUNAR_SPEC") else "")
