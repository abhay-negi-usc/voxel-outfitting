"""Grasp-wrench study with contact dynamics (Newton 1.8 + MuJoCo-Warp, GPU).

Question (user, 2026-12-10): does the 2F-85 grasp hold a large panel or box when something pushes on its far
corner? The long lever turns a small corner force into a large moment on a small grasp.

Model, one world per (design, load case):
  * the gripper is held still (the iiwa in position control). Each fingertip is a rigid body on a prismatic
    joint along the closing axis, pushed closed by a constant grip force (2F-85: 20-235 N), so the jaw opens
    if the part pushes it apart harder than the grip force;
  * the part is one free rigid body with the design's mass, centre of mass and inertia (from the CAD, see
    cad/export_grasp_cases.py). Its only collision geometry is the grasp key, modelled with primitives;
  * two grasp interfaces, same key envelope (31 x 31 x 12 mm, jaw 24 mm, grip 6.5 mm above the key base):
      rev B  flat fingertip faces + a 45 deg V-rib in a V-groove + side cheeks (the previous design);
      rev C  flat faces + two Ø4 steel dowel pegs per fingertip in reamed Ø4.1 sockets, 4 mm deep (peg-lock);
  * lunar gravity in the part's plane; friction mu 0.4 (Al fingertip on Al/PETG key);
  * load: a force at a far corner of the part (where it meets the wall), normal to the wall (+/-Z) at each
    corner and tangential at the farthest corner, applied in load-unload cycles of rising amplitude
    (F_STEP, 2 F_STEP, ... F_CAP). Contact compliance recovers when the load is removed; slip does not.
Output: the part pose and jaw opening every 10 ms; grasp/analyze.py finds the first cycle that leaves a
permanent rotation or shift of the part in the fingers (slip), and the cycle where the part is lost.

Usage (gpu1):  python -m grasp.wrench --rev C --grip 100 [--keys R1 M1 ...] [--out results/C_100.npz]
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import warp as wp

import newton

MM = 1e-3
# key / fingertip geometry [mm] (cad/voxel_panels/common.py)
JAW, KDEPTH, KH, GRIP_Z = 24.0, 31.0, 12.0, 6.5
CHEEK_H, CHEEK_GAP = 3.5, 23.0
FT_T, FT_W, FT_BELOW, FT_L = 8.0, 22.0, 6.0, 20.0
RIB, GROOVE = 2.0, 2.3
PEG_D, PEG_L, PEG_Y = 4.0, 4.0, 6.5
SOCK, SOCK_DEPTH = 4.1, 4.6
# dynamics
DT = 2.5e-4
T_SETTLE = 0.4
F_STEP, N_CYC, T_CYC = 10.0, 15, 0.3       # load cycles: amplitude k * F_STEP, k = 1..N_CYC, T_CYC s each
F_CAP = F_STEP * N_CYC
T_RAMP = N_CYC * T_CYC                     # total loading time (name kept for the npz header)
UP, HOLD, DOWN = 0.3, 0.55, 0.85           # cycle phases (fractions): ramp up, hold, ramp down, rest
MU = 0.4
TIP_MASS = 0.10
G_MOON = 1.62
CHUNK = 40                               # steps per captured graph (even: state buffers swap back)


# ---------------------------------------------------------------------------------------------- geometry
def _box(x0, x1, y0, y1, z0, z1, rot_y=0.0, centre=None):
    c = centre if centre is not None else ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    return ("box", c, rot_y, ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2))


def tip_parts(rev: str) -> list:
    """Right fingertip, local frame: grip face at x = 0, body towards +x, grip point at the origin."""
    z0, z1 = -FT_BELOW, FT_L - FT_BELOW
    w = FT_W / 2
    if rev == "C":
        parts = [_box(0, FT_T, -w, w, z0, z1)]
        for y in (-PEG_Y, PEG_Y):         # cylinder along x from x = -PEG_L (tip) to x = +1 (inside the tip)
            parts.append(("cyl", (-(PEG_L - 1.0) / 2, y, 0.0), 90.0, (PEG_D / 2, (PEG_L + 1.0) / 2)))
        return parts
    g = GROOVE
    parts = [_box(g, FT_T, -w, w, z0, z1), _box(0, g, -w, w, g, z1), _box(0, g, -w, w, z0, -g)]
    L, t = math.hypot(g, g), 1.6            # flank fillers: the V-groove walls at 45 deg
    for s in (1, -1):
        n = np.array([1.0, s * 1.0]) / math.sqrt(2)
        mid = np.array([g / 2, s * g / 2]) + n * t / 2
        parts.append(("box", (mid[0], 0.0, mid[1]), -45.0 * s, (t / 2, w, L / 2)))
    return parts


def key_parts(rev: str) -> list:
    """Grasp key in the grip frame: grip faces at x = +/-12, grip point at the origin, base at z = -6.5."""
    zb, zt = -GRIP_Z, KH - GRIP_Z
    d = KDEPTH / 2
    parts = []
    for s in (1, -1):                      # cheeks
        lo, hi = sorted((s * JAW / 2, s * (JAW / 2 + CHEEK_H)))
        for sy in (1, -1):
            y0, y1 = sorted((sy * CHEEK_GAP / 2, sy * d))
            parts.append(_box(lo, hi, y0, y1, zb, zt))
    if rev == "B":
        parts.append(_box(-JAW / 2, JAW / 2, -d, d, zb, zt))
        a = RIB * math.sqrt(2) / 2         # half side of the diamond (half-diagonal = RIB)
        for s in (1, -1):
            parts.append(("box", (s * JAW / 2, 0.0, 0.0), 45.0, (a, CHEEK_GAP / 2, a)))
        return parts
    xi = JAW / 2 - SOCK_DEPTH
    parts.append(_box(-xi, xi, -d, d, zb, zt))
    h = SOCK / 2
    for s in (1, -1):
        lo, hi = sorted((s * xi, s * JAW / 2))
        parts += [_box(lo, hi, -d, d, h, zt), _box(lo, hi, -d, d, zb, -h)]
        for y0, y1 in ((-d, -PEG_Y - h), (-PEG_Y + h, PEG_Y - h), (PEG_Y + h, d)):
            parts.append(_box(lo, hi, y0, y1, -h, h))
    return parts


SOLIMP = {"mujoco:geom_solimp": (0.99, 0.999, 0.0002, 0.5, 2.0)}


def _q_rot_y(deg):
    return wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), math.radians(deg))


def _q_rot_z(deg):
    return wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), math.radians(deg))


def add_parts(b, body, parts, X, cfg, mirror=False, label=""):
    """Add primitive parts (mm, local frame) to `body` under the rigid transform X = (p [m], yaw [deg])."""
    p0, yaw = X
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    for kind, c, roty, size in parts:
        c = np.array(c, float)
        if mirror:                          # left fingertip = right fingertip turned 180 deg about Z
            c = np.array([-c[0], -c[1], c[2]])
        cw = np.array([cy * c[0] - sy * c[1], sy * c[0] + cy * c[1], c[2]]) * MM + p0
        q = _q_rot_z(yaw + (180.0 if mirror else 0.0)) * _q_rot_y(roty)
        xf = wp.transform(wp.vec3(*cw), q)
        if kind == "box":
            b.add_shape_box(body, xform=xf, hx=size[0] * MM, hy=size[1] * MM, hz=size[2] * MM, cfg=cfg, label=label,
                            custom_attributes=SOLIMP)
        else:
            b.add_shape_cylinder(body, xform=xf, radius=size[0] * MM, half_height=size[1] * MM, cfg=cfg, label=label,
                                 custom_attributes=SOLIMP)


# ---------------------------------------------------------------------------------------------- cases
def load_cases(case: dict) -> list[dict]:
    """World-frame (gripper 0 frame, mm) load points + unit directions for one design."""
    g0 = case["grasps"][0]
    c0, yaw0 = np.array(g0["center"]), g0["yaw"]
    R = np.array([[math.cos(math.radians(-yaw0)), -math.sin(math.radians(-yaw0)), 0],
                  [math.sin(math.radians(-yaw0)), math.cos(math.radians(-yaw0)), 0], [0, 0, 1]])
    to_w = lambda p: R @ (np.array(p) - c0)
    corners = [to_w(c) for c in case["corners_mm"]]
    out = []
    for i, P in enumerate(corners):
        for s in (1, -1):
            out.append(dict(P=P, d=np.array([0, 0, s * 1.0]), name=f"corner{i} {'+' if s > 0 else '-'}Z"))
    far = max(corners, key=lambda P: math.hypot(P[0], P[1]))
    r = np.array([far[0], far[1], 0.0])
    t = np.cross([0, 0, 1.0], r / (np.linalg.norm(r) + 1e-9))
    for s in (1, -1):
        out.append(dict(P=far, d=s * t, name=f"far corner {'+' if s > 0 else '-'}tangential"))
    return out, to_w, yaw0


def build(cases: dict, keys: list[str], rev: str, grip_N: float):
    b = newton.ModelBuilder(gravity=(0.0, -G_MOON, 0.0))
    newton.solvers.SolverMuJoCo.register_custom_attributes(b)
    cfg = newton.ModelBuilder.ShapeConfig(mu=MU, ke=1.0e6, kd=2.0e3, density=0.0, has_particle_collision=False,
                                          gap=0.001)          # 1 mm contact detection gap (default 0.1 m)
    # stiff contacts: solref timeconst 2 ms (ke/kd above), impedance 0.99-0.999 over 0.2 mm (MuJoCo solimp)
    meta = []
    max_arms = max(cases[k]["arms"] for k in keys)
    for k in keys:
        case = cases[k]
        lcs, to_w, yaw0 = load_cases(case)
        for lc in lcs:
            b.begin_world(label=f"{k}|{lc['name']}")
            com = to_w(case["com_mm"]) * MM
            m = case["mass_kg"]
            I = np.array(case["inertia_kgmm2"]) * MM * MM
            body = b.add_link(xform=wp.transform(wp.vec3(*com), wp.quat_identity()), mass=m,
                              inertia=wp.mat33(*np.diag(I).ravel()), lock_inertia=True, label="part")
            j = b.add_joint_free(body, label="part/free")
            b.add_articulation([j], label="part")
            tips = []
            for a in range(max_arms):            # same structure in every world: unused arms park far away
                if a < len(case["grasps"]):
                    g = case["grasps"][a]
                    gp, gyaw = to_w(g["center"]) * MM, g["yaw"] - yaw0
                else:
                    gp, gyaw = np.array([5.0 + a, 5.0, 5.0]), 0.0
                add_parts(b, body, key_parts(rev), (gp - com, gyaw), cfg, label=f"key{a}")
                # palm welded to the world (the arm holds still), both fingers on it, linked (2F-85 linkage)
                palm = b.add_link(xform=wp.transform(wp.vec3(*gp), wp.quat_identity()), mass=1.0,
                                  inertia=wp.mat33(*np.diag([1e-3] * 3).ravel()), lock_inertia=True, label=f"palm{a}")
                jpalm = b.add_joint_fixed(-1, palm, parent_xform=wp.transform(wp.vec3(*gp), wp.quat_identity()),
                                          label=f"palm{a}/fixed")
                pair = []
                for s, side in ((1, "R"), (-1, "L")):
                    ux = np.array([math.cos(math.radians(gyaw)), math.sin(math.radians(gyaw)), 0.0]) * s
                    face = gp + ux * (JAW / 2 + 0.02) * MM
                    t = b.add_link(xform=wp.transform(wp.vec3(*face), wp.quat_identity()), mass=TIP_MASS,
                                   inertia=wp.mat33(*np.diag([2e-5] * 3).ravel()), lock_inertia=True,
                                   label=f"tip{a}{side}")
                    add_parts(b, t, tip_parts(rev), (np.zeros(3), gyaw), cfg, mirror=(s < 0), label=f"tip{a}{side}")
                    jt = b.add_joint_prismatic(palm, t, parent_xform=wp.transform(wp.vec3(*(ux * (JAW / 2 + 0.02) * MM)),
                                                                                  wp.quat_identity()),
                                               axis=wp.vec3(*ux), limit_lower=-0.002, limit_upper=0.06,
                                               armature=0.01, damping=20.0, label=f"tip{a}{side}/slide")
                    pair.append(jt)
                    tips.append(jt)
                b.add_articulation([jpalm] + pair, label=f"grip{a}")
                b.set_joint_mimic(pair[1], pair[0], coeffs=(0.0, 1.0))
            b.end_world()
            meta.append(dict(key=k, case=lc["name"], P=(lc["P"] * MM - com).tolist(), d=lc["d"].tolist(),
                             arms=len(case["grasps"]), com=com.tolist(),
                             lever_mm=float(np.linalg.norm(lc["P"][:2]))))
    model = b.finalize()
    return model, meta


@wp.func
def load_level(t: float, t0: float, tc: float, fstep: float, ncyc: int) -> float:
    """Load-unload cycles: amplitude (k + 1) fstep in cycle k (up 0-UP, hold to HOLD, down to DOWN, rest)."""
    if t < t0:
        return 0.0
    k = int((t - t0) / tc)
    if k >= ncyc:
        return 0.0
    u = (t - t0) / tc - float(k)
    a = float(k + 1) * fstep
    if u < 0.3:
        return a * u / 0.3
    if u < 0.55:
        return a
    if u < 0.85:
        return a * (0.85 - u) / 0.3
    return 0.0


@wp.kernel
def apply_load(step: wp.array(dtype=int), body_q: wp.array(dtype=wp.transform), body_f: wp.array(dtype=wp.spatial_vector),
               pidx: wp.array(dtype=int), P: wp.array(dtype=wp.vec3), D: wp.array(dtype=wp.vec3),
               dt: float, t0: float, tc: float, fstep: float, ncyc: int):
    w = wp.tid()
    t = float(step[0]) * dt
    F = D[w] * load_level(t, t0, tc, fstep, ncyc)
    X = body_q[pidx[w]]
    p = wp.transform_point(X, P[w])
    c = wp.transform_get_translation(X)
    body_f[pidx[w]] = wp.spatial_vector(F, wp.cross(p - c, F))


@wp.kernel
def tick(step: wp.array(dtype=int)):
    step[0] = step[0] + 1


@wp.kernel
def record(frame: int, body_q: wp.array(dtype=wp.transform), joint_q: wp.array(dtype=float),
           pidx: wp.array(dtype=int), qidx: wp.array2d(dtype=int), hq: wp.array3d(dtype=float),
           hj: wp.array3d(dtype=float)):
    w = wp.tid()
    X = body_q[pidx[w]]
    for i in range(7):
        hq[frame, w, i] = X[i]
    for k in range(qidx.shape[1]):
        hj[frame, w, k] = joint_q[qidx[w, k]]


def run(cases, keys, rev, grip_N, out: Path):
    t_build = time.time()
    model, meta = build(cases, keys, rev, grip_N)
    nw = len(meta)
    labels = list(model.body_label)
    jlabels = list(model.joint_label)
    nb = model.body_count // nw
    pidx = np.array([w * nb + labels[w * nb: (w + 1) * nb].index(next(l for l in labels[w * nb:(w + 1) * nb] if l.endswith("part")))
                     for w in range(nw)], np.int32)
    qs, qds = model.joint_q_start.numpy(), model.joint_qd_start.numpy()
    slide = [[i for i, l in enumerate(jlabels) if l.endswith("/slide") and model.joint_world.numpy()[i] == w] for w in range(nw)]
    qidx = np.array([[qs[i] for i in s] for s in slide], np.int32)
    solver = newton.solvers.SolverMuJoCo(model, cone="elliptic", impratio=10.0, iterations=60, ls_iterations=20,
                                         nconmax=160, njmax=900)
    s0, s1, ctrl = model.state(), model.state(), model.control()
    jf = np.zeros(model.joint_dof_count, np.float32)
    for s in slide:
        for i in s:
            jf[qds[i]] = -grip_N                         # push closed (axis points outward)
    ctrl.joint_f = wp.array(jf, dtype=float)
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0)
    P = wp.array(np.array([m["P"] for m in meta], np.float32), dtype=wp.vec3)
    D = wp.array(np.array([m["d"] for m in meta], np.float32), dtype=wp.vec3)
    pid = wp.array(pidx, dtype=int)
    qid = wp.array(qidx, dtype=int)
    step = wp.zeros(1, dtype=int)
    n_frames = int((T_SETTLE + T_RAMP) / DT / CHUNK) + 1
    hq = wp.zeros((n_frames, nw, 7), dtype=float)
    hj = wp.zeros((n_frames, nw, qidx.shape[1]), dtype=float)

    def chunk(a, b_):
        for _ in range(CHUNK // 2):
            for x, y in ((a, b_), (b_, a)):
                wp.launch(apply_load, dim=nw, inputs=[step, x.body_q, x.body_f, pid, P, D, DT, T_SETTLE, T_CYC, F_STEP, N_CYC])
                solver.step(x, y, ctrl, None, DT)
                wp.launch(tick, dim=1, inputs=[step])

    chunk(s0, s1)                                        # warm-up (compiles kernels) then reset the clock
    step.zero_()
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0)
    solver = newton.solvers.SolverMuJoCo(model, cone="elliptic", impratio=10.0, iterations=60, ls_iterations=20,
                                         nconmax=160, njmax=900)
    with wp.ScopedCapture() as cap:
        chunk(s0, s1)
    print(f"[{rev} {grip_N:.0f} N] {nw} worlds, {model.shape_count} shapes, built in {time.time() - t_build:.1f} s", flush=True)
    t_sim = time.time()
    for f in range(n_frames):
        wp.launch(record, dim=nw, inputs=[f, s0.body_q, s0.joint_q, pid, qid, hq, hj])
        wp.capture_launch(cap.graph)
    wp.synchronize()
    print(f"  simulated {n_frames * CHUNK * DT:.2f} s in {time.time() - t_sim:.1f} s", flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, hq=hq.numpy(), hj=hj.numpy(), meta=json.dumps(meta), rev=rev, grip=grip_N,
                        dt_frame=CHUNK * DT, t0=T_SETTLE, tr=T_RAMP, fcap=F_CAP, fstep=F_STEP, ncyc=N_CYC,
                        tcyc=T_CYC, mu=MU)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rev", default="C")
    ap.add_argument("--grip", type=float, default=100.0)
    ap.add_argument("--keys", nargs="*")
    ap.add_argument("--arms", type=int, default=0, help="only designs carried by this many arms (0 = all)")
    ap.add_argument("--cases", default=str(Path(__file__).with_name("grasp_cases.json")))
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    wp.init()
    cases = json.loads(Path(a.cases).read_text())
    keys = a.keys or [k for k in cases if not a.arms or cases[k]["arms"] == a.arms]
    out = Path(a.out or Path(__file__).with_name("results") / f"{a.rev}_{a.grip:.0f}_{a.arms}arm.npz")
    run(cases, keys, a.rev, a.grip, out)
    print("wrote", out)


if __name__ == "__main__":
    main()
