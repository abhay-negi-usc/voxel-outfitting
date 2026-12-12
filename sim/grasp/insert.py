"""Install with contact dynamics (Newton 1.8 + MuJoCo-Warp, GPU): a Round 2 panel carried ONLY by fingertip contact
on a compliant (Cartesian-impedance) wrist, pushed onto the voxel with a base/perception pose error.

What is simulated (face frame, metres; the voxel face at Z = 0, +Z towards the robot, up = +X, lunar g):
  * the wrist: a 6-dof PD chain about the grip point with payload gravity compensation (iiwa in Cartesian
    impedance for compliant insertion:
    400 N/m laterally, 2500 N/m along the push, 150 N m/rad in tilt, 15 N m/rad in yaw), its
    target moving straight in along -Z at 30 mm/s from 50 mm out, with a push-force limit (the target never runs
    more than F_PUSH / K_LIN ahead of the hand);
  * the 2F-85 fingertips on prismatic joints, closed by a constant 100 N grip force (rev B: flat + V-groove,
    rev C: flat + two Ø4 pegs per tip; see grasp/wrench.py), the only thing holding the panel;
  * the panel: free body with the CAD mass / CoM / inertia; collision geometry = grasp key, 4 boss feet (Ø23),
    4 bore pins (Ø19.6 datum, Ø18.8 others, rounded lead-in), 4 alignment petals (tilted plates), the skin;
  * the voxel: 4 boss rings (bore Ø20, OD 25, 10 deep), the face window's frame bars, and the 8 installed
    neighbour skins (3 mm gaps).
Not simulated: the fastening mechanism (cams/dogs stay retracted), the petals' compliance, the arm's joints.

Sequence: carry in and push (force-limited) -> hold -> release, retract, move over the panel centre with the
fingers closed -> press the skin with F_PRESS (seats the far side of corner-carried RD panels) -> hold.
Cases per design: "nominal" (3/-2 mm, 1 deg yaw, 0.5 deg tilt), "large offset" (10/6 mm, 2 deg; inside the
petals' ±25 mm capture) and "corner strike" (30 mm towards a neighbour: beyond the petals' capture, so the
panel lands on the frame/neighbour and the wrist pushes on it at its force limit).
Usage (gpu1): python -m grasp.insert --rev C [--keys R1 ...] [--out dir] -> <dir>/insert_<rev>_<key>.npz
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

from .wrench import MM, MU, SOLIMP, add_parts, key_parts, tip_parts, JAW

TOP5 = ["R2-RD", "R3-RD", "R1-RD", "R3", "R1"]
PITCH, SIDE = 308.25, 302.25
BORES = [(132.32, 0.0), (0.0, 132.32), (-132.32, 0.0), (0.0, -132.32)]
PIN_R = [9.8, 9.4, 9.4, 9.4]                 # datum round pin, then relieved / diamond (modelled round)
G_MOON = 1.62
DT, CHUNK = 2.5e-4, 40
STANDOFF, SPEED, OVER = 50.0, 30.0, 6.0      # mm, mm/s, mm the target ends beyond the seated pose
T_HOLD0, T_HOLD1 = 0.5, 1.2
K_XY, K_LIN, K_TILT, K_YAW = 400.0, 2500.0, 150.0, 15.0   # wrist impedance (iiwa Cartesian impedance, compliant insertion)
import os as _os
K_XY = float(_os.environ.get("K_XY", K_XY)); K_YAW = float(_os.environ.get("K_YAW", K_YAW))
K_TILT = float(_os.environ.get("K_TILT", K_TILT))
K_ROT = K_TILT
F_PUSH = float(__import__("os").environ.get("F_PUSH", 40.0))   # push-force limit [N]
GRIP_N = 100.0
F_PRESS = 30.0                               # press on the panel centre after release [N]
STALL_MM = 8.0                               # hand still this far out at the end of the push -> stalled, keep holding
PETALS = "C"                                 # petal revision (B = first single-cone petals)
DEBUG = False
CASES = [("nominal", (3.0, -2.0), 1.0, 0.5), ("large offset", (10.0, 6.0), 2.0, 1.0), ("corner strike", (0.0, 30.0), 1.0, 0.5)]


def T(p=(0, 0, 0), R=None):
    M = np.eye(4)
    M[:3, 3] = p
    if R is not None:
        M[:3, :3] = R
    return M


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quat(R):
    """Rotation matrix -> warp quaternion (x, y, z, w)."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 1e-6:
        return wp.quat((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    r = math.sqrt(max(0.0, 1 + R[i, i] - R[j, j] - R[k, k]))
    q = [0.0, 0.0, 0.0]
    q[i] = r / 2
    q[j] = (R[j, i] + R[i, j]) / (2 * r)
    q[k] = (R[k, i] + R[i, k]) / (2 * r)
    return wp.quat(q[0], q[1], q[2], (R[k, j] - R[j, k]) / (2 * r))


def xf(M):
    return wp.transform(wp.vec3(*M[:3, 3]), quat(M[:3, :3]))


RD_LINE = 218.25                            # |x| + |y| of the RD skin's corner chamfer


def skin_boxes(cx=0.0, cy=0.0, rd=False) -> list:
    """Skin (Z 18-20) as boxes: a full square, or the RD octagon (square cut at |x|+|y| = RD_LINE) as a cross of
    two boxes plus four 45 deg boxes filling the quadrants."""
    h = SIDE / 2
    if not rd:
        return [("box", (cx, cy, 19.0), 0.0, (h, h, 1.0), 0.0)]
    w = RD_LINE - h                            # 67.1: half-width of the cross arms
    out = [("box", (cx, cy, 19.0), 0.0, (h, w, 1.0), 0.0), ("box", (cx, cy, 19.0), 0.0, (w, h, 1.0), 0.0)]
    tl, dd = (h - w) * math.sqrt(2) / 2, (RD_LINE - 2 * w) / math.sqrt(2) / 2   # tangent half-length, diagonal half-depth
    rc = (2 * w + RD_LINE) / 2 / math.sqrt(2)                                     # centre distance along the diagonal
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        a = math.atan2(sy, sx)
        out.append(("box", (cx + rc * math.cos(a), cy + rc * math.sin(a), 19.0), 0.0, (dd, tl, 1.0), math.degrees(a)))
    return out


def static_parts(rd=False) -> list:
    """Voxel boss rings, face-window frame bars and the 8 neighbour skins (face frame, mm)."""
    out = []
    for bx, by in BORES:                       # boss ring: 16 boxes, bore r 10, OD 25, Z -10..0
        for i in range(16):
            a = 2 * math.pi * i / 16
            out.append(("box", (bx + 11.25 * math.cos(a), by + 11.25 * math.sin(a), -5.0), 0.0, (1.25, 2.6, 5.0),
                        math.degrees(a)))
    for sx in (1, -1):                         # face window: diamond |x|+|y| in [152, 159], Z -5..0
        for sy in (1, -1):
            out.append(("box", (sx * 77.8, sy * 77.8, -2.5), 0.0, (2.5, 110.0, 2.5), math.degrees(math.atan2(sy, sx))))
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            if (i, j) != (0, 0):
                out += skin_boxes(i * PITCH, j * PITCH, rd)
    return out


def panel_parts(rd=False) -> list:
    """Panel collision geometry in the face frame (mm) when seated: feet, pins (capsules), petals, skin."""
    out = []
    for k, (bx, by) in enumerate(BORES):
        out.append(("cyl", (bx, by, 2.0), 0.0, (11.5, 2.0), 0.0))
        r = PIN_R[k]
        out.append(("cap", (bx, by, -4.1), 0.0, (r, 4.1), 0.0))          # full diameter Z 0..-8.2, nose to -18
    for k in range(4):                         # petals on the diagonals (rev C): straight r 102-105 to Z -24, 45 deg funnel to r 80 at -50
        a = math.radians(45.0 + 90.0 * k)
        if PETALS == "B":                      # rev B single cone: (r 103, z 3) -> (r 79, z -44)
            out.append(("box", (91.0 * math.cos(a), 91.0 * math.sin(a), -20.5), 27.0, (1.5, 25.0, 26.4), math.degrees(a)))
            continue
        out.append(("box", (103.5 * math.cos(a), 103.5 * math.sin(a), -10.5), 0.0, (1.5, 30.0, 13.5), math.degrees(a)))
        # funnel plate: outer face on the line (105, -24) -> (81, -48), run 0.6 mm past the joint so the straight
        # section's lower end sits inside it (no downward-facing ledge for the window bar to catch on)
        s0, s1 = -0.6, 24 * math.sqrt(2)
        sm = (s0 + s1) / 2
        px, pz = 105.0 - sm / math.sqrt(2), -24.0 - sm / math.sqrt(2)
        cx, cz = px - 1.5 / math.sqrt(2), pz + 1.5 / math.sqrt(2)
        out.append(("box", (cx * math.cos(a), cx * math.sin(a), cz), 45.0, (1.5, 31.0, (s1 - s0) / 2), math.degrees(a)))
    out += skin_boxes(0.0, 0.0, rd)
    return out


def add_face_parts(b, body, parts, M_body_inv, cfg, label):
    """Add face-frame parts to `body` whose world pose at build time is M_body (pass its inverse)."""
    for kind, c, roty, size, rotz in parts:
        Mw = T(np.array(c) * MM, Rz(math.radians(rotz)) @ Ry(math.radians(roty)))
        Ml = M_body_inv @ Mw
        if kind == "box":
            b.add_shape_box(body, xform=xf(Ml), hx=size[0] * MM, hy=size[1] * MM, hz=size[2] * MM, cfg=cfg, label=label,
                            custom_attributes=SOLIMP)
        elif kind == "cyl":
            b.add_shape_cylinder(body, xform=xf(Ml), radius=size[0] * MM, half_height=size[1] * MM, cfg=cfg, label=label,
                                 custom_attributes=SOLIMP)
        else:
            b.add_shape_capsule(body, xform=xf(Ml), radius=size[0] * MM, half_height=size[1] * MM, cfg=cfg, label=label,
                                custom_attributes=SOLIMP)


def build(cases: dict, keys, rev):
    b = newton.ModelBuilder(gravity=(-G_MOON, 0.0, 0.0))
    newton.solvers.SolverMuJoCo.register_custom_attributes(b)
    mk = lambda g: newton.ModelBuilder.ShapeConfig(mu=MU, ke=1.0e6, kd=2.0e3, density=0.0, has_particle_collision=False,
                                                    collision_group=g, gap=0.001)
    cfg_pay, cfg_static, cfg_tip = mk(-1), mk(2), mk(3)
    meta = []
    for key in keys:
        cs = cases[key]
        g = cs["grasps"][0]
        yaw = math.radians(g["yaw"])
        G = T(np.array(g["center"]) * MM, Rz(yaw))                       # grasp frame, seated
        com = np.array(cs["com_mm"]) * MM
        I = np.array(cs["inertia_kgmm2"]) * MM * MM
        for name, (ex, ey), dyaw, tilt in CASES:
            b.begin_world(label=f"{key}|{name}")
            rd = key.endswith("-RD")
            add_face_parts(b, -1, static_parts(rd), np.eye(4), cfg_static, "voxel")
            d = Rz(-yaw) @ np.array([ex, ey, 0.0]) * MM                  # face-frame error in the grasp frame
            q0 = [d[0], d[1], STANDOFF * MM, math.radians(tilt), 0.0, math.radians(dyaw)]
            # chain world -> px -> py -> pz -> rx -> ry -> rz -> hand, all joint frames at the seated grip point
            parent, axes = -1, [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
            jids = []
            for i, ax in enumerate(axes):
                last = i == 5
                body = b.add_link(xform=xf(G), mass=1.2 if last else 0.02,
                                  inertia=wp.mat33(*np.diag([2e-3 if last else 1e-6] * 3).ravel()), lock_inertia=True,
                                  label="hand" if last else f"l{i}")
                kw = dict(parent_xform=xf(G) if parent == -1 else wp.transform_identity(), axis=wp.vec3(*ax),
                          label=f"wrist{i}")
                j = (b.add_joint_prismatic if i < 3 else b.add_joint_revolute)(parent, body, **kw)
                jids.append(j)
                parent = body
            hand = parent
            tips = []
            for s in (1, -1):
                t = b.add_link(xform=xf(G @ T((s * (JAW / 2 + 0.02) * MM, 0, 0))), mass=0.10,
                               inertia=wp.mat33(*np.diag([2e-5] * 3).ravel()), lock_inertia=True, label="tip")
                add_parts(b, t, tip_parts(rev), (np.zeros(3), 0.0), cfg_tip, mirror=(s < 0), label="tip")
                jt = b.add_joint_prismatic(hand, t, parent_xform=wp.transform(wp.vec3(s * (JAW / 2 + 0.02) * MM, 0, 0),
                                                                                wp.quat_identity()),
                                           axis=wp.vec3(float(s), 0.0, 0.0), limit_lower=-0.002, limit_upper=0.06,
                                           armature=0.01, damping=20.0, label="tip/slide")
                tips.append(jt)
            b.set_joint_mimic(tips[1], tips[0], coeffs=(0.0, 1.0))   # 2F-85 fingers are linked: symmetric jaw
            # panel: free body at its CoM; key at the grasp; the rest in the face frame
            P = T(com)
            pan = b.add_link(xform=xf(P), mass=cs["mass_kg"], inertia=wp.mat33(*np.diag(I).ravel()), lock_inertia=True,
                             label="panel")
            jp = b.add_joint_free(pan, label="panel/free")
            Pinv = np.linalg.inv(P)
            Gl = Pinv @ G
            add_parts(b, pan, key_parts(rev), (Gl[:3, 3], math.degrees(math.atan2(Gl[1, 0], Gl[0, 0]))), cfg_pay, label="key")
            add_face_parts(b, pan, panel_parts(rd), Pinv, cfg_pay, "panel")
            b.add_articulation(jids + tips, label="wrist")
            b.add_articulation([jp], label="panel")
            b.end_world()
            meta.append(dict(key=key, case=name, q0=q0, G=G.tolist(), com=com.tolist(), mass=cs["mass_kg"]))
    for d0 in range(len(b.joint_target_ke)):
        b.joint_target_ke[d0] = 0.0
    return b, meta


def run(cases, keys, rev, out: Path):
    t0w = time.time()
    b, meta = build(cases, keys, rev)
    # PD gains on the wrist chain; fingertips force-driven (no target)
    labels = list(b.joint_label)
    for j, lab in enumerate(labels):
        if lab.startswith("wrist"):
            d0 = b.joint_qd_start[j]
            i = int(lab[-1])
            k = (K_XY, K_XY, K_LIN, K_TILT, K_TILT, K_YAW)[i]
            b.joint_target_ke[d0] = k
            b.joint_target_kd[d0] = 2 * math.sqrt(k * (2.4 if i < 3 else 0.02))
            b.joint_target_mode[d0] = int(newton.JointTargetMode.POSITION)
    model = b.finalize()
    nw = len(meta)
    jl = list(model.joint_label)
    jw = model.joint_world.numpy()
    qs, qds = model.joint_q_start.numpy(), model.joint_qd_start.numpy()
    wrist = [[qs[i] for i, l in enumerate(jl) if l.startswith("wrist") and jw[i] == w] for w in range(nw)]
    slides = [[i for i, l in enumerate(jl) if l == "tip/slide" and jw[i] == w] for w in range(nw)]
    bl = list(model.body_label)
    bw = model.body_world.numpy()
    pan = np.array([[i for i, l in enumerate(bl) if l == "panel" and bw[i] == w][0] for w in range(nw)])
    hand = np.array([[i for i, l in enumerate(bl) if l == "hand" and bw[i] == w][0] for w in range(nw)])
    tipb = np.array([[i for i, l in enumerate(bl) if l == "tip" and bw[i] == w] for w in range(nw)])
    # initial state: wrist at q0, panel moved with the hand
    q = model.joint_q.numpy()
    for w, m in enumerate(meta):
        for k, qi in enumerate(wrist[w]):
            q[qi] = m["q0"][k]
        G = np.array(m["G"])
        x, y, z, rx, ry, rz = m["q0"]
        H = G @ T((x, y, z)) @ T(R=Rx(rx)) @ T(R=Ry(ry)) @ T(R=Rz(rz))
        P = H @ np.linalg.inv(G) @ T(m["com"])
        jfree = [i for i, l in enumerate(jl) if l == "panel/free" and jw[i] == w][0]
        q[qs[jfree]:qs[jfree] + 3] = P[:3, 3]
        qq = quat(P[:3, :3])
        q[qs[jfree] + 3:qs[jfree] + 7] = [qq[0], qq[1], qq[2], qq[3]]
    model.joint_q.assign(q)
    solver = newton.solvers.SolverMuJoCo(model, cone="elliptic", impratio=10.0, iterations=80, ls_iterations=50,
                                         nconmax=400, njmax=2000)
    s0, s1, ctrl = model.state(), model.state(), model.control()
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0)
    jf = np.zeros(model.joint_dof_count, np.float32)
    for s in slides:
        for i in s:
            jf[qds[i]] = -GRIP_N
    # payload gravity compensation (as the iiwa controller does with the known tool + panel mass and CoM):
    # weight of hand + tips + links + panel on the linear axes, panel weight moment about the grip point on the
    # rotational axes, all in the grasp frame
    jidx = [[i for i, l in enumerate(jl) if l.startswith("wrist") and jw[i] == w] for w in range(nw)]
    for w, m in enumerate(meta):
        G = np.array(m["G"])
        Rg = G[:3, :3]
        M_all = 1.2 + 5 * 0.02 + 2 * 0.10 + m["mass"]
        F = Rg.T @ np.array([G_MOON * M_all, 0.0, 0.0])
        r = np.array(m["com"]) - G[:3, 3]
        tau = Rg.T @ np.cross(r, np.array([G_MOON * m["mass"], 0.0, 0.0]))
        for k, ji in enumerate(jidx[w]):
            jf[qds[ji]] += (F[k] if k < 3 else tau[k - 3])
    jf_carry = jf.copy()
    jf_free = jf.copy()                         # after release: compensate the hand only, open the fingers
    for w, m in enumerate(meta):
        Rg = np.array(m["G"])[:3, :3]
        F = Rg.T @ np.array([G_MOON * (1.2 + 5 * 0.02 + 2 * 0.10), 0.0, 0.0])
        for k, ji in enumerate(jidx[w]):
            jf_free[qds[ji]] = F[k] if k < 3 else 0.0
    jf_open, jf_close = jf_free.copy(), jf_free.copy()
    for sl in slides:
        for i in sl:
            jf_open[qds[i]], jf_close[qds[i]] = +30.0, -30.0
    ctrl.joint_f = wp.array(jf, dtype=float)
    tq = q.copy()
    ctrl.joint_target_q.assign(tq)
    print(f"[insert {rev}] {nw} worlds, {model.shape_count} shapes, built {time.time() - t0w:.1f} s", flush=True)

    def chunk(a, c):
        for _ in range(CHUNK // 2):
            solver.step(a, c, ctrl, None, DT)
            solver.step(c, a, ctrl, None, DT)

    with wp.ScopedCapture() as cap:
        chunk(s0, s1)
    # timeline: insert (carry) -> release + retract -> move over the panel centre, close -> press -> hold
    t_rel = T_HOLD0 + (STANDOFF + OVER) / SPEED + T_HOLD1
    t_up, t_mv, t_dn = t_rel + 0.3, t_rel + 0.8, t_rel + 1.8
    t_end = t_dn + 1.6
    nf = int(t_end / DT / CHUNK) + 1
    HQ = np.zeros((nf, nw, 4, 7), np.float32)       # panel, hand, tip R, tip L poses
    JQ = np.zeros((nf, nw, 8), np.float32)          # wrist q (6) + tip slides (2)
    zt = np.array([m["q0"][2] for m in meta])
    # press point: panel centre in the grasp frame (x, y) and the hand height that puts the closed tips on the skin
    press = []
    for m in meta:
        G = np.array(m["G"])
        c = G[:3, :3].T @ (np.array([0.0, 0.0, 20.0 * MM]) - G[:3, 3])
        press.append((c[0], c[1], c[2] + 6.0 * MM))   # tips reach 6 mm below the grip point
    phase = "carry"
    stalled = np.zeros(nw, bool)               # did not reach the seat: hold on (a real cell backs off and retries)
    t_sim = time.time()
    for f in range(nf):
        t = f * CHUNK * DT
        bq = s0.body_q.numpy()
        jq = s0.joint_q.numpy()
        for w in range(nw):
            HQ[f, w] = bq[[pan[w], hand[w], tipb[w][0], tipb[w][1]]]
            JQ[f, w, :6] = jq[wrist[w]]
            JQ[f, w, 6:] = jq[[qs[i] for i in slides[w]]]
        if t < t_rel:
            # wrist target: straight in along the grasp frame's -Z, never more than F_PUSH/K_LIN ahead of the hand
            plan = STANDOFF * MM - max(0.0, t - T_HOLD0) * SPEED * MM
            for w in range(nw):
                zi = wrist[w][2]
                zt[w] = max(plan, -OVER * MM, jq[zi] - F_PUSH / K_LIN)
                tq[zi] = zt[w]
        else:
            new = "open" if t < t_mv else "press"
            if phase == "carry":
                stalled = np.array([jq[wrist[w][2]] > STALL_MM * MM for w in range(nw)])
            if new != phase:
                src = jf_open if new == "open" else jf_close
                jf_now = src.copy()
                for w in np.nonzero(stalled)[0]:            # stalled worlds keep the carry forces
                    for i in [qds[j] for j in jidx[w]] + [qds[j] for j in slides[w]]:
                        jf_now[i] = jf_carry[i]
                ctrl.joint_f.assign(jf_now)
                phase = new
            for w in range(nw):
                if stalled[w]:
                    continue
                xi, yi, zi = wrist[w][:3]
                if t < t_up:                       # release: fingers open, hand stays
                    pass
                elif t < t_mv:                     # retract 25 mm
                    tq[zi] = jq[zi] * 0 + max(tq[zi], 0.0) + 25.0 * MM * min(1.0, (t - t_up) / 0.4)
                elif t < t_dn:                     # move over the panel centre (tips closing), level the wrist
                    u = min(1.0, (t - t_mv) / 0.8)
                    tq[xi] = (1 - u) * tq[xi] + u * press[w][0]
                    tq[yi] = (1 - u) * tq[yi] + u * press[w][1]
                    tq[zi] = press[w][2] + 25.0 * MM
                    for ri in wrist[w][3:]:
                        tq[ri] = (1 - u) * tq[ri]
                else:                              # press: down onto the skin, force-limited
                    plan = press[w][2] + 25.0 * MM - (t - t_dn) * SPEED * MM
                    tq[zi] = max(plan, press[w][2] - 10.0 * MM, jq[zi] - F_PRESS / K_LIN)
        ctrl.joint_target_q.assign(tq)
        wp.capture_launch(cap.graph)
    wp.synchronize()
    print(f"  simulated {t_end:.2f} s in {time.time() - t_sim:.1f} s", flush=True)
    if DEBUG:                                  # contact pairs (shape labels) active at the end, per world
        import collections
        d = solver.mjw_data
        n = int(d.nacon.numpy()[0])
        g, wid, dist = d.contact.geom.numpy()[:n], d.contact.worldid.numpy()[:n], d.contact.dist.numpy()[:n]
        cpos, cfr = d.contact.pos.numpy()[:n], d.contact.frame.numpy()[:n]
        g2s = solver.mjc_geom_to_newton_shape.numpy()
        lab, sxf = list(model.shape_label), model.shape_transform.numpy()
        for w in range(nw):
            c = collections.Counter()
            for (a_, b_), ww, dd in zip(g, wid, dist):
                if ww == w and dd < 0.0005 and "voxel" in (lab[g2s[w, a_]], lab[g2s[w, b_]]):
                    sa, sb = g2s[w, a_], g2s[w, b_]
                    c[(lab[sa], tuple(np.round(sxf[sa][:3] * 1e3, 0)), lab[sb], tuple(np.round(sxf[sb][:3] * 1e3, 0)))] += 1
            print(meta[w]["case"], c.most_common(6))
            for i in range(n):
                if wid[i] == w and dist[i] < 0.0005 and "voxel" in (lab[g2s[w, g[i][0]]], lab[g2s[w, g[i][1]]]):
                    print("   contact at", np.round(cpos[i] * 1e3, 1), "normal", np.round(cfr[i][0], 2), "dist", round(float(dist[i]) * 1e3, 3))
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, HQ=HQ, JQ=JQ, meta=json.dumps(meta), rev=rev, petals=PETALS, dt_frame=CHUNK * DT, grip=GRIP_N,
                        k_xy=K_XY, k_lin=K_LIN, k_tilt=K_TILT, k_yaw=K_YAW, t_rel=t_rel,
                        stalled=stalled, t_end=t_end, f_push=F_PUSH)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rev", default="C")
    ap.add_argument("--keys", nargs="*", default=TOP5)
    ap.add_argument("--cases", default=str(Path(__file__).with_name("grasp_cases.json")))
    ap.add_argument("--out")
    ap.add_argument("--petals", default="C")
    a = ap.parse_args()
    global PETALS, DEBUG
    PETALS = a.petals
    DEBUG = bool(__import__("os").environ.get("INSERT_DEBUG"))
    wp.init()
    cases = json.loads(Path(a.cases).read_text())
    outdir = Path(a.out) if a.out else Path(__file__).with_name("results")
    for k in a.keys:                       # one model per design: MuJoCo-Warp needs identical worlds
        out = outdir / f"insert_{a.rev}_{k}.npz"
        run(cases, [k], a.rev, out)
        print("wrote", out)


if __name__ == "__main__":
    main()
