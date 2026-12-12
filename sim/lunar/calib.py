"""Calibrate the analytic iiwa model (cad/mobile_platform/kin.py) against Newton's import of the
Menagerie iiwa14 + 2F-85: joint sign map, link7 rotation offset, gripper TCP and closing axis,
and the 2F-85 driver angle for a given jaw opening. Writes sim/assets/calib.json.

    cd sim && .venv/bin/python -m lunar.calib
"""
from __future__ import annotations

import itertools
import json

import numpy as np
import warp as wp

import newton

from .paths import ASSETS, MEN, kin

LINKS = ("link2", "link4", "link6", "link7")


def build(q_grip=0.0):
    b = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
    newton.solvers.SolverMuJoCo.register_custom_attributes(b)
    b.add_mjcf(f"{MEN}/kuka_iiwa_14/iiwa14.xml", xform=wp.transform_identity(), floating=False,
               enable_self_collisions=False)
    l7 = [i for i in range(b.body_count) if b.body_label[i].endswith("link7")][0]
    b.add_mjcf(f"{MEN}/robotiq_2f85/2f85.xml", xform=wp.transform((0, 0, 0.045), wp.quat_identity()),
               parent_body=l7, floating=False, enable_self_collisions=False)
    return b.finalize(), b


def body_index(model, suffix):
    return [i for i, l in enumerate(model.body_label) if l.endswith(suffix)][0]


def joint_dofs(model):
    """label -> dof index for 1-dof joints."""
    out = {}
    qs = model.joint_qd_start.numpy()
    for j, lab in enumerate(model.joint_label):
        out[lab.split("/")[-1]] = int(qs[j])
    return out


def fk_poses(model, q):
    st = model.state()
    jq = model.joint_q.numpy().copy()
    jq[: len(q)] = q
    newton.eval_fk(model, wp.array(jq, dtype=float), model.joint_qd, st)
    bq = st.body_q.numpy()
    return bq


def rot(qxyzw):
    x, y, z, w = qxyzw
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    model, b = build()
    dof = joint_dofs(model)
    print("dofs", dof)
    iq = [dof[f"joint{k}"] for k in range(1, 8)]
    assert iq == list(range(7)), iq
    idx = {n: body_index(model, n) for n in LINKS}
    gb = {n: body_index(model, n) for n in ("robotiq_2f85/worldbody/base_mount/base", "right_pad", "left_pad")}
    rng = np.random.default_rng(3)
    lim = np.deg2rad([165, 115, 165, 115, 165, 115, 170])
    Q = rng.uniform(-lim, lim, (40, 7))
    data = []
    for q in Q:
        bq = fk_poses(model, q)
        S, E, W, L7 = (bq[idx[n], :3] for n in LINKS)
        data.append((q, S, E, W, L7, rot(bq[idx["link7"], 3:7])))
    best = None
    for signs in itertools.product((1, -1), repeat=6):
        s = np.array(signs + (1,), float)
        err = 0.0
        for q, S, E, W, L7, _ in data:
            k = kin.fk(s * q)
            err += np.linalg.norm(k["E"] - E) + np.linalg.norm(k["W"] - W) + np.linalg.norm(
                (k["W"] + 0.081 * k["a"]) - L7)
        if best is None or err < best[0]:
            best = (err, s)
    err, s = best
    print("sign map", s[:6], "pos error sum", err)
    # A7 sign + link7 rotation offset: R_l7 = R7_mine(s*q) @ Roff, find s7
    out = None
    for s7 in (1, -1):
        s[6] = s7
        offs = [kin.fk(s * q)["R7"].T @ Rl7 for q, *_, Rl7 in data]
        spread = max(np.linalg.norm(o - offs[0]) for o in offs)
        if out is None or spread < out[0]:
            out = (spread, s7, offs[0])
    spread, s7, Roff = out
    s[6] = s7
    print("A7 sign", s7, "offset spread", spread)
    # gripper TCP and closing axis in link7 frame, and jaw vs driver angle
    dq = {k: v for k, v in dof.items()}
    jaw_table = []
    for th in np.linspace(0, 0.8, 17):
        q = np.zeros(model.joint_coord_count)
        for side in ("right", "left"):
            q[dq[f"{side}_driver_joint"]] = th
            q[dq[f"{side}_spring_link_joint"]] = th
            q[dq[f"{side}_follower_joint"]] = -th
        bq = fk_poses(model, q)
        R7 = rot(bq[idx["link7"], 3:7])
        p7 = bq[idx["link7"], :3]
        rp, lp = bq[gb["right_pad"], :3], bq[gb["left_pad"], :3]
        Rr, Rl = rot(bq[gb["right_pad"], 3:7]), rot(bq[gb["left_pad"], 3:7])
        # pad contact faces: pad boxes sit at (0, -0.0026, 0.0185) in each pad frame (MJCF pad_box1/2)
        cr = rp + Rr @ np.array([0, -0.0026, 0.0185])
        cl = lp + Rl @ np.array([0, -0.0026, 0.0185])
        jaw = np.linalg.norm(cr - cl) - 2 * 0.004
        mid = R7.T @ (0.5 * (cr + cl) - p7)
        ax = R7.T @ ((cr - cl) / np.linalg.norm(cr - cl))
        jaw_table.append((float(th), float(jaw), mid.tolist(), ax.tolist()))
    for row in jaw_table[::4]:
        print("driver %.2f jaw %.1f mm  tcp(link7) %s  close-axis %s" % (row[0], 1000 * row[1],
              np.round(row[2], 4), np.round(row[3], 3)))
    calib = dict(signs=s.tolist(), R_off=Roff.tolist(), jaw_table=jaw_table,
                 note="q_menagerie = signs * q_kin (A1..A7). R_link7 = R7_kin @ R_off. TCP/axis in link7 frame.")
    (ASSETS / "calib.json").write_text(json.dumps(calib, indent=1))
    print("wrote calib.json")


if __name__ == "__main__":
    main()
