"""Install + removal animations for the Round 2 panels (R-series), rendered with animate.render_video
(same split view, amber locator, red mechanism, close-in at the lock step).
Every R panel approaches with a deliberate ~15 mm / 3° vision error that its alignment petals steer out.
Usage:  ../.venv/bin/python animate_round2.py [R1 R1-RD ...] [--preview] [--review t1,t2]"""
from __future__ import annotations

import argparse
import math

import numpy as np

import animate as A
from animate import (Setup, T, Rz, ph, lerp, gripper_mats, dog_slide, deflection, orbit, outward_yaw, T_APP0, T_APP1,
                     T_SEAT, START, START_YAW)
from voxel_panels import wall
from voxel_panels.common import KEY_JAW
from voxel_panels.r2 import designs as D
from voxel_panels.r2 import frame as F
from voxel_panels.voxel import BORES

ERR = np.array([12.0, -9.0])          # lateral error the petals take out
ERR_YAW = -3.0
Z_HOVER = 48.0                        # petal tips just above the face window
PARK = np.array([260.0, -260.0, 330.0])


def r_pose(t: float):
    """Approach to a coarse pose (vision error ERR, ERR_YAW), then descend: the petals enter the face window at
    Z ~46 and steer the error out by Z ~6, the pins take the last fraction of a millimetre."""
    if t <= T_APP1:
        u = ph(t, T_APP0, T_APP1)
        p = lerp(START, (ERR[0], ERR[1], Z_HOVER), u)
        yaw = START_YAW + (ERR_YAW - START_YAW) * u
    else:
        z = Z_HOVER * (1 - ph(t, T_APP1, T_SEAT))
        f = min(max((z - 6.0) / (46.0 - 6.0), 0.0), 1.0)
        f = f * f * (3 - 2 * f)
        p, yaw = (ERR[0] * f, ERR[1] * f, z), ERR_YAW * f
    return T(*p) @ Rz(yaw), float(p[2])


def scene(rd: bool) -> dict:
    return dict(context=wall.context(skins=False) + F.neighbour_skins(rd))


def hold(prefix: str, M_p, x, y, z, yaw, t_rel=None, t=0.0, jaw0=KEY_JAW):
    """Gripper `prefix` holding a key fixed on the panel at (x, y, z, yaw); opens and lifts away from t_rel."""
    jaw, lift = jaw0, 0.0
    if t_rel is not None:
        jaw = jaw0 + (72 - jaw0) * ph(t, t_rel, t_rel + 0.6)
        lift = 150 * ph(t, t_rel + 0.6, t_rel + 2.0)
    return gripper_mats(prefix, T(0, 0, lift) @ M_p @ T(x, y, z) @ Rz(yaw), jaw)


def visits(t: float, stops: list[dict], t0: float, dt: float, t_done: float, prefix: str = "g2", jo: float = 40.0):
    """Arm 2 visits each stop (x, y, z, yaw0, dyaw): hover, descend, close, turn by dyaw, open, rise.
    Returns (gripper mats, [progress 0..1 of each stop's turn])."""
    pos, yaw, jaw = PARK.copy(), 0.0, jo
    prev, prev_yaw = PARK.copy(), 0.0
    prog = []
    for i, s in enumerate(stops):
        ts = t0 + i * dt
        hover, grasp = np.array([s["x"], s["y"], s["z"] + 40]), np.array([s["x"], s["y"], s["z"]])
        u = ph(t, ts + 1.5, ts + 2.3)
        prog.append(u)
        y0, dy = outward_yaw(s["yaw0"], s["x"], s["y"], s["dyaw"]), s["dyaw"]
        if ts <= t < ts + dt:
            if t < ts + 0.8:
                pos, yaw = orbit(prev, prev_yaw, hover, y0, ph(t, ts, ts + 0.8))
            elif t < ts + 1.2:
                pos, yaw = lerp(hover, grasp, ph(t, ts + 0.8, ts + 1.2)), y0
            elif t < ts + 1.5:
                pos, yaw, jaw = grasp, y0, jo - (jo - KEY_JAW) * ph(t, ts + 1.2, ts + 1.5)
            elif t < ts + 2.3:
                pos, yaw, jaw = grasp, y0 + dy * u, KEY_JAW
            elif t < ts + 2.6:
                pos, yaw, jaw = grasp, y0 + dy, KEY_JAW + (jo - KEY_JAW) * ph(t, ts + 2.3, ts + 2.6)
            else:
                pos, yaw = lerp(grasp, hover, ph(t, ts + 2.6, ts + dt)), y0 + dy
        prev, prev_yaw = hover, y0 + dy
    if t >= t_done:
        pos, yaw = orbit(prev, prev_yaw, PARK, 0.0, ph(t, t_done, t_done + 0.8))
    return gripper_mats(prefix, T(*pos) @ Rz(yaw), jaw), prog


def about(x, y, th):
    return T(x, y, 0) @ Rz(th) @ T(-x, -y, 0)


def crank_shift(phase, th, r):
    a0, a1 = math.radians(phase), math.radians(phase + th)
    return T(r * (math.cos(a1) - math.cos(a0)), r * (math.sin(a1) - math.sin(a0)), 0)


def idx(name: str) -> int:
    return int(name.split()[-1]) - 1


SEC = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 36), label="Section through bore pin 1")
SEAT_CAP = "2 · Descend: the petals steer out the ~15 mm error, the pins locate (~0 N)"
APP_CAP = "1 · Coarse approach (vision only, ~15 mm / 3° off)"


# ---------------------------------------------------------------------------------------
def setup_r1(rd: bool) -> Setup:
    key = "R1-RD" if rd else "R1"
    c = D.build(key)
    tw0 = 5.0
    dx, dy = F.corner_xy(0, F.DRIVE_POCKET_S)
    hx, hy = F.corner_xy(2)
    if rd:
        dt = 3.0
        t_done = tw0 + dt
        t_rel = t_done + 0.6
        stops = [dict(x=dx, y=dy, z=F.grip_z(D.DRIVE_KEY_Z0), yaw0=90.0, dyaw=D.TWIST)]
        caps = [(0.0, "1 · Arm 1 carries the panel by a corner key (cams open)"), (T_APP0, APP_CAP), (T_APP1, SEAT_CAP),
                (tw0, "3 · Arm 2 turns the corner drive key 90°: the linkage turns all four cams"),
                (t_rel, "4 · Both arms release (turn back to remove)")]
    else:
        t_rel = tw0 + 2.0
        caps = [(0.0, "1 · Panel held by its hub key (cams open; detent + stops)"), (T_APP0, APP_CAP), (T_APP1, SEAT_CAP),
                (tw0, "3 · Twist A7 +90°: the hidden linkage turns all four cams"),
                (t_rel, "4 · Release and retract (twist back to remove)")]

    def frame(t):
        M_p, h = r_pose(t)
        M = {"panel": M_p}
        if rd:
            mg, (u,) = visits(t, stops, tw0, 3.0, tw0 + 3.0, jo=34.0)
            M.update(mg)
            M.update(hold("g1", M_p, hx, hy, F.grip_z(F.FLUSH_KEY_Z0), F.corner_yaw(2), t_rel, t))
        else:
            u = ph(t, tw0, tw0 + 1.6)
        th = D.TWIST * u
        M["hub"] = M_p @ Rz(th)
        for k in range(4):
            bx, by = BORES[k]
            M[f"cam{k}"] = M_p @ about(bx, by, th)
            M[f"rod{k}"] = M_p @ crank_shift(D.A0[k], th, D.R_CRANK)
        if rd:
            M["drv"] = M_p @ about(dx, dy, th)
            M["drod"] = M_p @ crank_shift(90.0, th, D.R_DRV)
        else:
            M.update(gripper_mats("g1", T(0, 0, 150 * ph(t, t_rel + 0.6, t_rel + 2.0)) @ M_p @
                                  T(0, 0, F.grip_z(D.STD_KEY_Z0)) @ Rz(th), KEY_JAW + (72 - KEY_JAW) * ph(t, t_rel, t_rel + 0.6)))
        return dict(M=M, h=h, u=u)

    def group(p):
        n = p.name
        if n.startswith(("Hub (crank", "Rotating grasp key")):
            return "hub"
        if n.startswith("Cam shaft"):
            return f"cam{idx(n)}"
        if n.startswith("Link rod"):
            return f"rod{idx(n)}"
        if n.startswith(("Corner drive shaft", "Corner drive key")):
            return "drv"
        if n.startswith("Drive rod"):
            return "drod"
        return "panel"

    def deform(p):
        return dog_slide(idx(p.name), lambda st: 3.0 * st["u"]) if p.name.startswith("Cam dogs") else None
    acc = ("Cam dogs", "Cam shaft", "Link rod", "Hub (crank") + (("Corner drive", "Drive rod") if rd else ())
    dur = (t_rel + 3.4) if rd else (t_rel + 3.6)
    A.REV[key] = ([(tw0 + 2.3, "6 · Arm 2 turns the drive key back: cams pull the dogs in"), (T_SEAT + 0.05, f"7 · {A._L0}")]
                  if rd else [(tw0 + 1.6, "6 · Twist A7 −90°: the cams pull the dogs in"), (T_SEAT + 0.05, f"7 · {A._L0}")])
    return Setup(key, c.title, c.states["insert"], dur, frame, dict(SEC, accent=acc), group=group, deform=deform,
                 grippers=("g1", "g2") if rd else ("g1",), caps=caps, scene=scene(rd),
                 note=("Two arms: hold a corner, twist the opposite corner; flat face" if rd else
                       "One wrist twist about the panel's centre of mass locks four bore cams"))


def setup_r2(rd: bool) -> Setup:
    key = "R2-RD" if rd else "R2"
    c = D.build(key)
    t0, dt = 5.0, 3.0
    if rd:
        dA, dB = F.corner_xy(0, F.DRIVE_POCKET_S), F.corner_xy(2, F.DRIVE_POCKET_S)
        zg = F.grip_z(D.DRIVE_KEY_Z0)
        stops = [dict(x=dA[0], y=dA[1], z=zg, yaw0=90.0, dyaw=D.TWIST),
                 dict(x=dB[0], y=dB[1], z=zg, yaw0=270.0, dyaw=D.TWIST)]
        serve = {0: 0, 1: 0, 2: 1, 3: 1}                       # cam k turns with stop serve[k]
        hx, hy, hyaw = *F.corner_xy(1), F.corner_yaw(1)
        hz = F.grip_z(F.FLUSH_KEY_Z0)
        what = "3 · Arm 2 turns two corner keys 90°: each locks two cams"
    else:
        order = [0, 2, 1, 3]
        zg = F.grip_z(D.STD_KEY_Z0)
        stops = [dict(x=BORES[k][0], y=BORES[k][1], z=zg, yaw0=math.degrees(math.atan2(BORES[k][1], BORES[k][0])) + 90,
                      dyaw=D.TWIST) for k in order]
        serve = {k: order.index(k) for k in range(4)}
        hx, hy, hyaw, hz = 0.0, 0.0, 0.0, F.grip_z(F.SKIN_TOP)
        what = "3 · Arm 2 turns each cam key 90° (datum pin first)"
    t_done = t0 + len(stops) * dt
    t_rel = t_done + 0.8
    caps = [(0.0, "1 · Arm 1 carries the panel by its fixed hold key (cams open)"), (T_APP0, APP_CAP), (T_APP1, SEAT_CAP),
            (t0, what), (t_done, "4 · Locked: both arms release and retract")]

    def frame(t):
        M_p, h = r_pose(t)
        M = {"panel": M_p}
        M.update(hold("g1", M_p, hx, hy, hz, hyaw, t_rel, t))
        mg, prog = visits(t, stops, t0, dt, t_done, jo=34.0 if rd else 40.0)
        M.update(mg)
        us = [prog[serve[k]] for k in range(4)]
        for k in range(4):
            bx, by = BORES[k]
            M[f"cam{k}"] = M_p @ about(bx, by, D.TWIST * us[k])
            if rd:
                M[f"lnk{k}"] = M_p @ crank_shift(D.PH2[k], D.TWIST * us[k], D.R_DRV)
        if rd:
            M["drvA"] = M_p @ about(*dA, D.TWIST * prog[0])
            M["drvB"] = M_p @ about(*dB, D.TWIST * prog[1])
        return dict(M=M, h=h, us=us)

    def group(p):
        n = p.name
        if n.startswith(("Cam shaft", "Cam key")):
            return f"cam{idx(n)}"
        if n.startswith("Drive link"):
            return f"lnk{idx(n)}"
        if n.startswith(("Corner drive A", "Corner drive key A")):
            return "drvA"
        if n.startswith(("Corner drive B", "Corner drive key B")):
            return "drvB"
        return "panel"

    def deform(p):
        if p.name.startswith("Cam dogs"):
            k = idx(p.name)
            return dog_slide(k, lambda st, k=k: 3.0 * st["us"][k])
        return None
    acc = ("Cam dogs", "Cam shaft") + (("Corner drive", "Drive link") if rd else ())
    A.REV[key] = [(t_done - 0.4, "6 · Arm 2 turns the keys back: the cams pull the dogs in"), (T_SEAT + 0.05, f"7 · {A._L0}")]
    return Setup(key, c.title, c.states["insert"], t_rel + 3.4, frame, dict(SEC, accent=acc), group=group, deform=deform,
                 grippers=("g1", "g2"), caps=caps, scene=scene(rd),
                 note=("Two arms: hold a corner, turn two corner keys; flat face" if rd else
                       "Two arms: hold the centre, turn a key on each bore cam"))


def setup_r3(rd: bool) -> Setup:
    key = "R3-RD" if rd else "R3"
    c = D.build(key)
    t_rel = 5.0
    if rd:
        x, y = F.corner_xy(0)
        yaw = F.corner_yaw(0)
        zg = F.grip_z(D.DRIVE_KEY_Z0)
    else:
        x, y, yaw, zg = 0.0, 0.0, 0.0, F.grip_z(F.SKIN_TOP + 1.0)
    ux, uy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    j0 = D.TAB_JAW_LOCK - 2 * D.TAB_TRAVEL
    caps = [(0.0, "1 · The grasp squeezes the tabs: cables pull all eight dogs in"), (T_APP0, APP_CAP), (T_APP1, SEAT_CAP),
            (t_rel, "3 · Open the gripper: springs push the dogs out behind the boss ends"),
            (t_rel + 2.4, "Installed: grasp again to unlock, then lift")]

    def frame(t):
        M_p, h = r_pose(t)
        jaw = j0 + (72 - j0) * ph(t, t_rel, t_rel + 0.8)
        off = min(max((jaw - j0) / 2, 0.0), D.TAB_TRAVEL)
        lift = 150 * ph(t, t_rel + 1.0, t_rel + 2.4)
        M = {"panel": M_p, "tabR": M_p @ T(off * ux, off * uy, 0), "tabL": M_p @ T(-off * ux, -off * uy, 0)}
        M.update(gripper_mats("g1", T(0, 0, lift) @ M_p @ T(x, y, zg) @ Rz(yaw), jaw))
        return dict(M=M, h=h, dog=3.0 * off / D.TAB_TRAVEL)

    def group(p):
        return {"Squeeze tab (R)": "tabR", "Squeeze tab (L)": "tabL"}.get(p.name, "panel")

    def deform(p):
        return dog_slide(idx(p.name), lambda st: st["dog"]) if p.name.startswith("Pin dogs") else None
    A.REV[key] = [(t_rel + 0.8, "6 · Close on the tabs: the cables pull the dogs in"), (T_SEAT + 0.05, f"7 · {A._L0}")]
    return Setup(key, c.title, c.states["insert"], t_rel + 4.0, frame, dict(SEC, accent=("Pin dogs", "Bowden", "Squeeze tab")),
                 group=group, deform=deform, caps=caps, scene=scene(rd),
                 note=("Squeeze tabs in a corner pocket; flat face" if rd else
                       "Grasp = lock: the tabs close symmetrically, so the panel never moves in the gripper"))


def setup_r4(rd: bool) -> Setup:
    key = "R4-RD" if rd else "R4"
    c = D.build(key)
    z0, z1 = D.DOG_Z
    hi = D.DOG_OUT[1]
    pz, pr = np.array([z0, z0 + D.BEVEL, z1]), np.array([hi - D.BEVEL, hi, hi])
    if rd:
        g1 = (*F.corner_xy(0), F.grip_z(F.FLUSH_KEY_Z0), F.corner_yaw(0))
        g2 = (*F.corner_xy(2), F.grip_z(F.FLUSH_KEY_Z0), F.corner_yaw(2))
    else:
        g1 = (0.0, 0.0, F.grip_z(F.SKIN_TOP), 0.0)
    t_rel = 5.0

    def frame(t):
        M_p, h = r_pose(t)
        M = {"panel": M_p}
        M.update(hold("g1", M_p, *g1, t_rel, t))
        if rd:
            M.update(hold("g2", M_p, *g2, t_rel, t))
        return dict(M=M, h=h, rel=0.0)

    def rm_frame(u):
        down = 150 * (1 - ph(u, 0.0, 1.4))
        jaw = 72 + (KEY_JAW - 72) * ph(u, 1.4, 2.0)
        tau = T_SEAT - (T_SEAT - T_APP0) * ph(u, 3.6, 5.8)
        M_p, h = A.panel_pose(tau)
        M = {"panel": M_p}
        M.update(gripper_mats("g1", T(0, 0, down) @ M_p @ T(g1[0], g1[1], g1[2]) @ Rz(g1[3]), jaw))
        if rd:
            M.update(gripper_mats("g2", T(*PARK) @ Rz(0), 40.0))
        return dict(M=M, h=h, rel=ph(u, 2.3, 3.1))

    def deform(p):
        if not p.name.startswith("Bevelled dogs"):
            return None
        return dog_slide(idx(p.name), lambda st: -max(deflection(st["h"], pz, pr, -10.0, 0.0, 10.0), 3.0 * st.get("rel", 0.0)))
    rm = dict(frame=rm_frame, duration=6.4,
              caps=[(0.0, "5 · Removal: grasp the contact key (fingertip contacts meet the pads)"),
                    (2.2, "6 · ~2 A for 1 s: the SMA actuator pulls the cables, dogs retract"),
                    (3.5, "7 · Lift off (~0 N on the voxel)"),
                    (5.8, "Removed: current off, dogs spring back, ready to reuse")])
    caps = [(0.0, "1 · Carried by a fixed key" + (" (two arms, diagonal corners)" if rd else "")), (T_APP0, APP_CAP),
            (T_APP1, "2 · Descend: petals steer, pins locate; the bores cam the bevelled dogs in"),
            (T_SEAT - 0.3, "3 · ~40 N push: the dogs spring out behind the boss ends"),
            (t_rel, "4 · Release (grasp + 1 s pulse to remove)")]
    return Setup(key, c.title, c.parts, t_rel + 4.0, frame, dict(SEC, accent=("Bevelled dogs", "SMA", "Bowden")),
                 deform=deform, rm=rm, grippers=("g1", "g2") if rd else ("g1",), caps=caps, scene=scene(rd),
                 note=("Push with two corner keys; release through the contact key; flat face" if rd else
                       "Push to install; a current pulse through the grasp releases it"))


R2_SETUPS = {"R1": lambda: setup_r1(False), "R1-RD": lambda: setup_r1(True), "R2": lambda: setup_r2(False),
             "R2-RD": lambda: setup_r2(True), "R3": lambda: setup_r3(False), "R3-RD": lambda: setup_r3(True),
             "R4": lambda: setup_r4(False), "R4-RD": lambda: setup_r4(True)}
A.SETUPS.update(R2_SETUPS)
for _k in R2_SETUPS:                     # register the reversed-playback captions without building yet
    pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="*")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--review", default="")
    a = ap.parse_args()
    rt = [float(x) for x in a.review.split(",") if x]
    for k in [k.upper() for k in a.keys] or list(R2_SETUPS):
        A.render_video(k, a.preview, rt)
