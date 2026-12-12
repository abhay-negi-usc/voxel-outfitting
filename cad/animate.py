"""Concept-level assembly + removal animations, one MP4 per concept (approximate, not a simulation).
Each video installs the panel, holds, then removes it: most by reversed playback (the robot undoes
its own motions, captions from REV), C20/C23 with their own removal sequence (Setup.rm).

Left viewport : 2F-85 carries the panel in, aligns, seats, locks, releases, retracts. The voxel
                faces form a vertical wall (voxel_panels.wall: up = face +X, robot in front).
Right viewport: live close-up of the fastening element. C1-C4 show a section whose snap legs,
                clip jaws and detent balls deflect by the amount the geometry demands at each
                instant, so the click is visible. C5/C6 show the view from inside the voxel.
Usage:  ../.venv/bin/python animate.py [C1 C5 ...] [--preview]
"""
from __future__ import annotations

import argparse
import importlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np
import pyvista as pv

from voxel_panels import wall
from voxel_panels.common import FT_BELOW, HANDLE_JAW, KEY_H, TAB_GRIP_Z, Z_SHEET_TOP, handle_center_z
from voxel_panels.gripper import group_mats, gripper_local, tip_lift
from voxel_panels.render import cut, to_poly
from voxel_panels.voxel import BORES, exposed_face, voxel_cell

pv.OFF_SCREEN = True
OUT = Path(__file__).resolve().parents[1] / "out" / "videos"
C_VOX = "#8c8f94"
MODS = {"C1": "c1_bore_snap", "C2": "c2_strut_clip", "C3": "c3_ball_detent",
        "C4": "c4_push_lock", "C5": "c5_twist_lock", "C6": "c6_bimanual_latch",
        "C7": "c7_squeeze_release", "C8": "c8_hook_swing", "C9": "c9_spring_steel_clips",
        "C10": "c10_lever_expansion", "C11": "c11_vhb_bond", "C12": "c12_self_latching",
        "C13": "c13_firtree_plugs", "C14": "c14_push_push", "C15": "c15_squeeze_bore_pins",
        "C16": "c16_slam_latch", "C17": "c17_integral_tabs", "C18": "c18_powered_latch",
        "C19": "c19_quarter_turn_cams", "C20": "c20_sma_release", "C21": "c21_toggle_latches",
        "C22": "c22_bladder_plugs", "C23": "c23_release_key", "C24": "c24_seam_twin_cams",
        "C25": "c25_seam_sma_dogs", "C26": "c26_corner_spider"}


# ---------------------------------------------------------------------------------------
# small math / timeline helpers
def ease(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def ph(t: float, a: float, b: float) -> float:
    return ease((t - a) / (b - a)) if b > a else float(t >= b)


def T(x=0.0, y=0.0, z=0.0) -> np.ndarray:
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M


def Rz(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    M = np.eye(4)
    M[:2, :2] = [[c, -s], [s, c]]
    return M


def Ry(deg: float) -> np.ndarray:
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    M = np.eye(4)
    M[0, 0], M[0, 2], M[2, 0], M[2, 2] = c, s_, -s_, c
    return M


def Raxis(axis, deg: float) -> np.ndarray:
    """Rotation about a unit axis through the origin (Rodrigues)."""
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    th = math.radians(deg)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    M = np.eye(4)
    M[:3, :3] = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K
    return M


def lerp(a, b, u):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return a + (b - a) * u


def outward_yaw(yaw: float, x: float, y: float, dyaw: float = 0.0) -> float:
    """yaw or yaw + 180 (the same jaw axis), whichever points the gripper's wrist camera (local +Y) away from
    the panel centre, where arm 1's gripper is, halfway through a turn of dyaw."""
    a = math.radians(yaw + dyaw / 2)
    return yaw if (-math.sin(a) * x + math.cos(a) * y) >= 0 else yaw + 180.0


def orbit(p0, yaw0: float, p1, yaw1: float, w: float, lift: float = 20.0, bulge: float = 25.0):
    """Arm-2 transit from (p0, yaw0) to (p1, yaw1) around the panel centre: polar interpolation of the
    position (so it never cuts across arm 1's gripper in the middle), yaw kept relative to the radial
    direction, plus a small lift. Returns (pos, yaw)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    r0, r1 = math.hypot(p0[0], p0[1]), math.hypot(p1[0], p1[1])
    th0, th1 = math.atan2(p0[1], p0[0]), math.atan2(p1[1], p1[0])
    dth = (th1 - th0 + math.pi) % (2 * math.pi) - math.pi
    th = th0 + dth * w
    r = r0 + (r1 - r0) * w + bulge * math.sin(math.pi * w)
    z = p0[2] + (p1[2] - p0[2]) * w + lift * math.sin(math.pi * w)
    rel0 = yaw0 - math.degrees(th0)
    rel1 = yaw1 - math.degrees(th1)
    rel1 = rel0 + ((rel1 - rel0 + 180.0) % 360.0 - 180.0)
    return np.array([r * math.cos(th), r * math.sin(th), z]), math.degrees(th) + rel0 + (rel1 - rel0) * w


def caption(t: float, caps: list[tuple[float, str]]) -> str:
    out = caps[0][1]
    for t0, s in caps:
        if t >= t0:
            out = s
    return out


def deflection(h: float, prof_z, prof_r, lo: float, hi: float, limit: float) -> float:
    """How far a compliant feature must yield: the largest radial excess of its profile
    over `limit` within the voxel feature's world Z range [lo, hi], with the panel at h."""
    zs = np.linspace(lo - h, hi - h, 80)
    r = np.interp(zs, prof_z, prof_r, left=np.nan, right=np.nan)
    r = r[~np.isnan(r)]
    return max(0.0, float(r.max()) - limit) if r.size else 0.0


# ---------------------------------------------------------------------------------------
# panel motion shared by all concepts
START, START_YAW = np.array([70.0, -60.0, 175.0]), -10.0
T_APP0, T_APP1, T_SEAT = 0.6, 2.6, 4.4


def panel_pose(t: float) -> tuple[np.ndarray, float]:
    if t <= T_APP1:
        u = ph(t, T_APP0, T_APP1)
        p, yaw = lerp(START, (0, 0, 30), u), START_YAW * (1 - u)
    else:
        p, yaw = lerp((0, 0, 30), (0, 0, 0), ph(t, T_APP1, T_SEAT)), 0.0
    return T(*p) @ Rz(yaw), float(p[2])


def arc_comp(jaw: float, jaw0: float = 44.0, clear: float = 22.0) -> np.ndarray:
    """Wrist offset that keeps the 2F-85 fingertips at a constant height while the jaw opens from jaw0: the tips ride an
    arc, so while the fingertip pegs are still in the squeeze-tab sockets (tabs follow for 2 x TRAVEL, then the pegs pull
    out: `clear` mm of extra jaw) the arm lowers the wrist by the arc lift; after that the tips rise normally."""
    return T(0, 0, -(tip_lift(min(jaw, jaw0 + clear)) - tip_lift(jaw0)))


def gripper_mats(prefix: str, M: np.ndarray, jaw: float) -> dict:
    """Poses of every part group of gripper `prefix` (housing, fingers, four-bar knuckles) with the
    grip-point frame at M and the jaw at `jaw`."""
    return {prefix if k == "body" else prefix + k: M @ G for k, G in group_mats(jaw).items()}


# ---------------------------------------------------------------------------------------
# deformations (applied to mesh points in the seated-panel frame)
def snap_profile(R, y_barb, ret_deg, lead_deg=30.0, tip_r=6.5, z_catch=-10.3):
    rb = R + 0.3 + y_barb
    z1 = z_catch - (rb - R) / math.tan(math.radians(ret_deg))
    z2 = z1 - 0.8
    zt = z2 - (rb - tip_r) / math.tan(math.radians(lead_deg))
    return np.array([zt, z2, z1, z_catch, 0.0]), np.array([tip_r, rb, rb, R, R])


def leg_squeeze(k: int, pz, pr, L: float = 11.3) -> Callable:
    bx, by = BORES[k]
    a = math.atan2(by, bx)
    c, s = math.cos(a), math.sin(a)

    def fn(P, st):
        d = deflection(st["h"], pz, pr, -10.0, 0.0, 10.0)
        if d <= 0:
            return P
        dx, dy, z = P[:, 0] - bx, P[:, 1] - by, P[:, 2]
        xl, yl = dx * c + dy * s, -dx * s + dy * c
        m = (z < 0) & (np.abs(xl) < 12) & (np.abs(yl) < 12)
        f = np.where(-z <= L, (z / L) ** 2, 1 + 2 * (-z - L) / L)
        disp = -np.sign(yl) * d * f * m
        Q = P.copy()
        Q[:, 0] += disp * -s
        Q[:, 1] += disp * c
        return Q
    return fn


def ball_retract(k: int, side: float, pz, pr) -> Callable:
    bx, by = BORES[k]
    a = math.atan2(by, bx)
    tvec = np.array([-math.sin(a), math.cos(a), 0.0])

    def fn(P, st):
        d = deflection(st["h"], pz, pr, -10.0, 0.0, 10.0)
        return P if d <= 0 else P - side * d * tvec
    return fn


def jaw_open(k: int, xc: float, z_root: float, pz, pp, clear: float) -> Callable:
    a = math.radians(90 * k)
    c, s = math.cos(a), math.sin(a)

    def fn(P, st):
        d = deflection(st["h"], pz, pp, -5.0, 0.0, clear)
        if d <= 0:
            return P
        xl, z = P[:, 0] * c + P[:, 1] * s, P[:, 2]
        rel = xl - xc
        g = np.clip((z_root - z) / (z_root + 6.0), 0, 1.4) ** 2
        m = (z < z_root) & (np.abs(rel) > 2.4)
        dx = np.sign(rel) * d * g * m
        Q = P.copy()
        Q[:, 0] += dx * c
        Q[:, 1] += dx * s
        return Q
    return fn


# ---------------------------------------------------------------------------------------
@dataclass
class Setup:
    key: str
    title: str
    parts: list
    duration: float
    frame: Callable                      # t -> dict(M=..., h=..., cap=...)
    right: dict
    group: Callable = lambda p: "panel"
    deform: Callable = lambda p: None
    grippers: tuple = ("g1",)
    caps: list = field(default_factory=list)
    note: str = ""
    rm: dict | None = None               # removal: {"frame": u -> st, "duration": s, "caps": [...]}
    # optional scene overrides (boxes, multi-voxel): solids (voxel shapes, left + sections),
    # cam [(pos), (focal), (up)], bounds (left), plan_solids / plan_bounds / plan_cam (right plan view)
    scene: dict = field(default_factory=dict)


def std_release(t, M_p, hc, t_rel, yaw=0.0, jaw0=HANDLE_JAW):
    """Gripper 1 holds the handle, then opens and lifts away from t_rel."""
    jaw = jaw0 + (72 - jaw0) * ph(t, t_rel, t_rel + 0.6)
    lift = 150 * ph(t, t_rel + 0.6, t_rel + 2.0)
    M_g = T(0, 0, lift) @ M_p @ T(0, 0, hc) @ Rz(yaw)
    return gripper_mats("g1", M_g, jaw)


def setup_passive(key: str) -> Setup:
    """C1-C3: push to seat, the compliant element clicks, release."""
    mod = importlib.import_module(f"voxel_panels.concepts.{MODS[key]}")
    c = mod.build()
    hc = handle_center_z()
    caps = [(0.0, "1 · Panel held by its handle; D415 has the face pose"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Push along the face normal (impedance control)"),
            (T_SEAT + 0.05, "3 · Click: retention elements spring into place"),
            (5.0, "4 · Release the handle and retract"),
            (7.0, "Installed")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h)

    if key == "C1":
        pz, pr = snap_profile(9.7, 0.8, mod.RETURN_DEG)
        deform = lambda p: leg_squeeze(int(p.name.split()[-1]) - 1, pz, pr) if p.name.startswith("Snap foot") else None
        right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 34),
                     label="Section through a snap pin", accent=("Snap foot",))
        note = "Approx.: ~60 N to push on, ~100 N to pull off (45° return face)"
    elif key == "C2":
        y_lip = mod.CLEAR + mod.OVERLAP
        zc = -5.3
        z1 = zc - y_lip / math.tan(math.radians(mod.RETURN))
        z2 = z1 - 0.5
        z3 = z2 - (y_lip + 0.3) / math.tan(math.radians(mod.LEAD))
        pz, pp = np.array([z3, z2, z1, zc, mod.Z_ROOT]), np.array([-0.3, y_lip, y_lip, 0.0, 0.0])
        deform = lambda p: (jaw_open(int(p.name.split()[-1]) - 1, mod.XC, mod.Z_ROOT, pz, pp, mod.CLEAR)
                            if p.name.startswith("Strut clip") else None)
        right = dict(kind="section", axis="Y", focus=(mod.XC, mod.YC), half=20, z=(-14, 18),
                     label="Section through a strut clip", accent=("Strut clip",))
        note = "Approx.: ~40 N to push on, ~75 N to pull off"
    else:  # C3
        zb, rb = mod.Z_BALL, mod.BALL_R
        rc = mod.NOSE_R + mod.BALL_PROTRUDE - rb
        pz = np.linspace(zb - rb, zb + rb, 21)
        pr = rc + np.sqrt(np.clip(rb**2 - (pz - zb) ** 2, 0, None))

        def deform(p):
            if not p.name.startswith("M5 ball"):
                return None
            j = int(p.name.split()[-1]) - 1
            k = j // 2
            bx, by = BORES[k]
            a = math.atan2(by, bx)
            cc = p.shape.center()
            side = math.copysign(1.0, -(cc.X - bx) * math.sin(a) + (cc.Y - by) * math.cos(a))
            return ball_retract(k, side, pz, pr)
        right = dict(kind="section", axis="X", focus=BORES[0], half=17, z=(-20, 10),
                     label="Section through a detent pin", accent=("M5 ball",))
        note = "Approx.: ~60–100 N in and out (catalogue spring plungers)"
    return Setup(key, c.title, c.parts, 9.0, frame, right, deform=deform, caps=caps, note=note)


C4_LIFT = 0.0          # fingertips land on the plunger head


def setup_c4() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c4_push_lock")
    c = mod.build()
    parts = c.states["insert"]
    hc = handle_center_z()
    pz, pr = snap_profile(9.7, mod.Y_BARB, 45.0)
    head_top = Z_SHEET_TOP + mod.COLLAR_H + 12.0 + mod.TRAVEL
    park = np.array([260.0, -250.0, 320.0])
    t0, dt = 4.8, 2.4
    t_done = t0 + 4 * dt
    caps = [(0.0, "1 · Arm 1 carries the panel with the plungers up (open)"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Place: soft collets snap in (~15 N)"),
            (t0, "3 · Arm 2 pushes each plunger 18 mm to lock (~10 N each)"),
            (t_done, "4 · Locked: both arms release and retract"),
            (t_done + 2.6, "Installed: reverse to remove (pull plungers, then the panel)")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, t_done + 0.8))
        pos, yaw, jaw = park.copy(), 0.0, 10.0
        prev, prev_yaw = park.copy(), 0.0
        for k in range(4):
            ts = t0 + k * dt
            bx, by = BORES[k]
            yk = math.degrees(math.atan2(by, bx)) - 90.0          # jaw tangential, wrist camera facing out
            push = ph(t, ts + 1.2, ts + 1.8)
            M[f"pl{k}"] = M_p @ T(0, 0, -mod.TRAVEL * push)
            hover = np.array([bx, by, head_top - mod.TRAVEL * (t > ts + 1.8) + FT_BELOW + C4_LIFT + 35])
            contact = np.array([bx, by, head_top + FT_BELOW + C4_LIFT])
            if ts <= t < ts + dt:
                yaw = yk
                if t < ts + 0.8:
                    pos, yaw = orbit(prev, prev_yaw, (bx, by, contact[2] + 35), yk, ph(t, ts, ts + 0.8))
                elif t < ts + 1.2:
                    pos = lerp((bx, by, contact[2] + 35), contact, ph(t, ts + 0.8, ts + 1.2))
                elif t < ts + 1.8:
                    pos = contact - (0, 0, mod.TRAVEL * push)
                else:
                    pos = lerp(contact - (0, 0, mod.TRAVEL), hover, ph(t, ts + 1.8, ts + dt))
            prev, prev_yaw = np.array([bx, by, contact[2] - mod.TRAVEL + 35]), yk
        if t >= t_done:
            pos, yaw = orbit(prev, prev_yaw, park, 0.0, ph(t, t_done, t_done + 0.8))
        M.update(gripper_mats("g2", T(*pos) @ Rz(yaw), jaw))
        return dict(M=M, h=h)

    group = lambda p: f"pl{int(p.name.split()[-1]) - 1}" if p.name.startswith("Lock plunger") else "panel"
    deform = lambda p: leg_squeeze(int(p.name.split()[-1]) - 1, pz, pr) if p.name.startswith("Collet foot") else None
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 48),
                 label="Section through plunger 1 (pushed first)", accent=("Collet foot", "Lock plunger"))
    return Setup("C4", c.title, parts, t_done + 4.4, frame, right, group=group, deform=deform,
                 grippers=("g1", "g2"), caps=caps,
                 note="Approx.: ~15 N to place; locked retention well over 300 N (est.)")


def setup_c5() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c5_twist_lock")
    c = mod.build()
    parts = c.states["insert"]
    hc = handle_center_z(Z_SHEET_TOP + mod.WASHER_T)
    tw0, tw1, t_rel = 5.0, 6.6, 7.0
    rotor = ("Twist spider", "Wedge pads", "Shaft", "Rotating grasp handle")
    caps = [(0.0, "1 · Panel held by its rotating handle"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Seat: noses locate, arms drop through the face window"),
            (tw0, f"3 · Twist joint A7 {mod.DTHETA_B:+.0f}°: delta tips swing under the corner struts"),
            (t_rel, "4 · Release and retract (twist back to remove)"),
            (t_rel + 2.2, "Installed: ~20 N to seat, ~150 N retention (frame-bar limited)")]

    def frame(t):
        M_p, h = panel_pose(t)
        ang = mod.DTHETA_B * ph(t, tw0, tw1)
        M = {"panel": M_p, "rotor": M_p @ Rz(ang)}
        M.update(std_release(t, M_p, hc, t_rel, yaw=ang))
        return dict(M=M, h=h)

    group = lambda p: "rotor" if p.name.startswith(rotor) else "panel"
    right = dict(kind="plan", label="View from inside the voxel", accent=("Twist spider", "Wedge pads"))
    return Setup("C5", c.title, parts, t_rel + 3.6, frame, right, group=group, caps=caps,
                 note="Single grasp, single wrist turn")


C6_OPEN = 34.0         # arm 2's open jaw at the knobs: key + 10 mm (fingertip pegs clear the key)


def setup_c6() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c6_bimanual_latch")
    c = mod.build()
    parts = c.states["insert"]
    hc = handle_center_z()
    t0, dt = 4.8, 3.0
    WAIT = 2.6                    # arm 2 waits after the first knob while arm 1 lets go and leaves
    t_done = t0 + 4 * dt + WAIT
    park = np.array([250.0, -250.0, 320.0])
    zg = handle_center_z(Z_SHEET_TOP + 3.5)
    lat = [(mod.P_LATCH[0] * math.cos(math.pi / 2 * k) - mod.P_LATCH[1] * math.sin(math.pi / 2 * k),
            mod.P_LATCH[0] * math.sin(math.pi / 2 * k) + mod.P_LATCH[1] * math.cos(math.pi / 2 * k))
           for k in range(4)]
    # knob 3 first (on the side away from arm 1's camera, across arm 1's fingers): with the peg-lock fingertips arm 2
    # opens 10 mm past the key, and at the x-axis knobs its fingers would then reach arm 1's, so arm 1 lets go as soon as
    # one latch and the locating feet hold the panel; arm 2 then turns the other three
    order = [3, 0, 1, 2]
    t_g1 = t0 + 2.6               # arm 1 releases once arm 2 has let go of the first knob
    park1 = np.array([-300.0, -250.0, 330.0])     # far corner, clear of arm 2's remaining visits and retreat
    caps = [(0.0, "1 · Arm 1 carries the panel; latches open"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Arm 1 seats the panel and keeps holding it (~10 N)"),
            (t0, "3 · Arm 2 turns the first knob 90°: its cam swings under the strut"),
            (t_g1, "4 · One latch + the locating feet hold it: arm 1 lets go, arm 2 turns the other three"),
            (t_done, "5 · Clamped: arm 2 retracts"),
            (t_done + 2.6, "Installed: reverse the knob turns to remove")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        g1 = std_release(t, M_p, hc, t_g1)
        away = ph(t, t_g1 + 2.0, t_g1 + 2.9)
        if away > 0:
            g1 = gripper_mats("g1", T(*lerp((0, 0, hc + 150 + M_p[2, 3]), park1, away)), 72.0)
        M.update(g1)
        pos, yaw, jaw = park.copy(), 0.0, C6_OPEN
        prev, prev_yaw = park.copy(), 0.0
        for i_, k in enumerate(order):
            ts = t0 + i_ * dt + (WAIT if i_ else 0.0)
            lx, ly = lat[k]
            u = ph(t, ts + 1.5, ts + 2.2)
            M[f"lt{k}"] = M_p @ T(lx, ly, 0) @ Rz(90 * u) @ T(0, 0, 1.0 * u) @ T(-lx, -ly, 0)
            y_open, hover, grasp = 90.0 * k - 90.0, np.array([lx, ly, zg + 40]), np.array([lx, ly, zg])  # key at -90 when open
            y_open = outward_yaw(y_open, lx, ly, 90.0)
            if ts <= t < ts + dt:
                if t < ts + 0.8:
                    pos, yaw = orbit(prev, prev_yaw, hover, y_open, ph(t, ts, ts + 0.8))
                elif t < ts + 1.2:
                    pos, yaw = lerp(hover, grasp, ph(t, ts + 0.8, ts + 1.2)), y_open
                elif t < ts + 1.5:
                    pos, yaw, jaw = grasp, y_open, C6_OPEN - (C6_OPEN - HANDLE_JAW) * ph(t, ts + 1.2, ts + 1.5)
                elif t < ts + 2.2:
                    pos, yaw, jaw = grasp + (0, 0, u), y_open + 90 * u, HANDLE_JAW
                elif t < ts + 2.5:
                    pos, yaw, jaw = grasp + (0, 0, 1), y_open + 90, HANDLE_JAW + (C6_OPEN - HANDLE_JAW) * ph(t, ts + 2.2, ts + 2.5)
                else:
                    pos, yaw = lerp(grasp, hover, ph(t, ts + 2.5, ts + dt)), y_open + 90
            prev, prev_yaw = hover, y_open + 90
        if t >= t_done:
            pos, yaw = orbit(prev, prev_yaw, park, 0.0, ph(t, t_done, t_done + 0.8))
        M.update(gripper_mats("g2", T(*pos) @ Rz(yaw), jaw))
        return dict(M=M, h=h)

    def group(p):
        for pre in ("Wing knob", "Cam arm"):
            if p.name.startswith(pre):
                return f"lt{int(p.name.split()[-1]) - 1}"
        return "panel"
    right = dict(kind="plan", label="View from inside the voxel", accent=("Cam arm",))
    return Setup("C6", c.title, parts, t_done + 4.4, frame, right, group=group,
                 grippers=("g1", "g2"), caps=caps, note="Two arms; COTS quarter-turn latches")


def setup_c7() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c7_squeeze_release")
    c = mod.build()
    hc = TAB_GRIP_Z
    t_rel = 5.0
    caps = [(0.0, "1 · The grasp squeezes the tabs: latches pulled in"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Seat the panel (~0 N, nothing touches the frame)"),
            (t_rel, "3 · Open the gripper: springs drive the latches under the bars"),
            (t_rel + 2.4, "Installed: grasp again to unlock, then lift")]

    def frame(t):
        M_p, h = panel_pose(t)
        jaw = 44 + 28 * ph(t, t_rel, t_rel + 0.8)
        off = min(max((jaw - 44) / 2, 0.0), mod.TRAVEL)
        lift = 150 * ph(t, t_rel + 1.0, t_rel + 2.4)
        M = {"panel": M_p, "latchR": M_p @ T(off), "latchL": M_p @ T(-off)}
        M.update(gripper_mats("g1", T(0, 0, lift) @ M_p @ T(0, 0, hc) @ arc_comp(jaw), jaw))
        return dict(M=M, h=h, off=off)

    def group(p):
        if p.name.endswith("(R)") and not p.name.startswith("Compression"):
            return "latchR"
        if p.name.endswith("(L)") and not p.name.startswith("Compression"):
            return "latchL"
        return "panel"

    def deform(p):
        if not p.name.startswith("Compression springs"):
            return None
        sgn = 1.0 if p.name.endswith("(R)") else -1.0
        b = mod.BASE_HALF

        def fn(P, st):
            k = (4.0 + st.get("off", 0.0)) / 4.0
            Q = P.copy()
            Q[:, 0] = sgn * (b + (sgn * P[:, 0] - b) * k)
            return Q
        return fn
    right = dict(kind="plan", label="View from inside the voxel", accent=("Latch cross-head",))
    return Setup("C7", c.title, c.states["insert"], t_rel + 4.0, frame, right, group=group,
                 deform=deform, caps=caps, note="Install = grasp, place, release")


def setup_c8() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c8_hook_swing")
    c = mod.build()
    hc = handle_center_z()
    hx, hz = mod.HINGE
    S, TL = mod.SLIDE, mod.TILT
    keys = [(0.0, (S + 60, -50, 170, TL)), (0.6, (S + 60, -50, 170, TL)), (2.6, (S, 0, 30, TL)),
            (3.6, (S, 0, 0, TL)), (3.8, (S, 0, 0, TL)), (4.6, (0, 0, 0, TL)), (4.8, (0, 0, 0, TL)),
            (6.0, (0, 0, 0, 0.0))]
    t_rel = 6.6
    pz, pr = snap_profile(9.7, 0.8, 45.0)
    caps = [(0.0, "1 · Approach tilted 6°, bottom (hook) edge nearest the wall"),
            (2.6, "2 · Move in: the hooks enter the face window"),
            (3.8, "3 · Slide 9 mm down: the hooks drop behind the bottom strut"),
            (4.8, "4 · Swing the top in: the snap pin clicks"),
            (t_rel, "5 · Release and retract")]

    def pose_at(t):
        for (t0, a), (t1, b) in zip(keys, keys[1:]):
            if t <= t1:
                return lerp(a, b, ph(t, t0, t1))
        return np.asarray(keys[-1][1], float)

    def frame(t):
        dx, dy, dz, tl = pose_at(t)
        M_p = T(dx, dy, dz) @ T(hx, 0, hz) @ Ry(-tl) @ T(-hx, 0, -hz)
        h = float((M_p @ np.array([BORES[0][0], 0, 0, 1]))[2])
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, t_rel))
        return dict(M=M, h=h)
    deform = lambda p: leg_squeeze(0, pz, pr) if p.name.startswith("Snap foot") else None
    right = dict(kind="section", axis="Y", focus=(-112.0, mod.HOOK_Y), half=24, z=(-18, 26),
                 label="Section through a hook", accent=("Hook bracket",))
    return Setup("C8", c.title, c.parts, t_rel + 3.4, frame, right, deform=deform, caps=caps,
                 note="Hang on the bottom strut, swing the top in")


def setup_c9() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c9_spring_steel_clips")
    c = mod.build()
    hc = handle_center_z()
    sites = mod.clip_sites()
    pz = np.array([mod.D[1], mod.C[1], mod.B[1], mod.A[1]])
    pn = np.array([mod.D[0], mod.C[0], mod.B[0], mod.A[0]]) + 0.4
    caps = [(0.0, "1 · Panel held by its handle; D415 has the face pose"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Push: steel bows flex past the diamond bars"),
            (T_SEAT + 0.05, "3 · Click: bows spring out under the bars"),
            (5.0, "4 · Release the handle and retract"), (7.0, "Installed (pull straight off to remove)")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h)

    def deform(p):
        if not p.name.startswith("Spring-steel bow"):
            return None
        x, y, ang = sites[int(p.name.split()[-1]) - 1]
        n = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang)), 0.0])

        def fn(P, st):
            d = deflection(st["h"], pz, pn, -5.0, 0.0, 0.0)
            if d <= 0:
                return P
            f = np.clip((-2.0 - P[:, 2]) / 5.0, 0, 1)
            return P - np.outer(d * f, n)
        return fn
    xr, yr = (sites[0][0] + sites[0][1]) / math.sqrt(2), (sites[0][1] - sites[0][0]) / math.sqrt(2)
    right = dict(kind="section", axis="Y", focus=(xr - 2, yr), half=18, z=(-18, 10), rot=-45.0,
                 label="Section through a steel bow clip", accent=("Spring-steel bow",))
    return Setup("C9", c.title, c.parts, 9.0, frame, right, deform=deform, caps=caps,
                 note="Approx.: ~40 N to push on, ~65 N to pull off")


C10_LIFT = 12.0


def setup_c10() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c10_lever_expansion")
    c = mod.build()
    hc = handle_center_z()
    t0, dt = 4.8, 2.4
    t_done = t0 + 4 * dt
    park = np.array([260.0, -250.0, 320.0])
    L, PZ = mod.LEVER_L, mod.PIVOT_Z
    gz = np.array([-16.0, -14.6, -12.6, -10.0, -0.5])
    gv = np.array([0.0, 0.134, 0.186, 0.031, 0.031])
    caps = [(0.0, "1 · Panel carried with levers up (plugs loose)"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Place: loose rubber plugs drop into the bores (~0 N)"),
            (t0, "3 · Arm 2 folds each lever: sleeves squash and bulge"),
            (t_done, "4 · Locked: both arms release and retract")]

    def lever_u(t, k):
        ts = t0 + k * dt
        return ph(t, ts + 1.0, ts + 1.8)

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, t_done + 0.8))
        bulge = []
        pos, prev, yaw, prev_yaw = park.copy(), park.copy(), 0.0, 0.0
        for k in range(4):
            bx, by = BORES[k]
            a = math.atan2(by, bx)
            rad, tan = np.array([math.cos(a), math.sin(a), 0]), np.array([-math.sin(a), math.cos(a), 0])
            u = lever_u(t, k)
            bulge.append(u)
            M[f"lv{k}"] = M_p @ T(bx, by, PZ) @ Raxis(rad, -90 * u) @ T(-bx, -by, -PZ)
            tip = lambda uu: np.array([bx, by, PZ]) + tan * L * math.sin(math.radians(90 * uu)) \
                + np.array([0, 0, L * math.cos(math.radians(90 * uu))]) + np.array([0, 0, 3 + FT_BELOW + C10_LIFT])
            ts = t0 + k * dt
            yk = math.degrees(a)                     # fingers across the lever, wrist camera tangential
            if ts <= t < ts + dt:
                yaw = yk
                if t < ts + 0.6:
                    pos, yaw = orbit(prev, prev_yaw, tip(0) + (0, 0, 30), yk, ph(t, ts, ts + 0.6))
                elif t < ts + 1.0:
                    pos = lerp(tip(0) + (0, 0, 30), tip(0), ph(t, ts + 0.6, ts + 1.0))
                elif t < ts + 1.8:
                    pos = tip(u)
                else:
                    pos = lerp(tip(1), tip(1) + (0, 0, 40), ph(t, ts + 1.8, ts + dt))
            prev, prev_yaw = tip(1) + (0, 0, 40), yk
        if t >= t_done:
            pos, yaw = orbit(prev, prev_yaw, park, 0.0, ph(t, t_done, t_done + 0.8))
        M.update(gripper_mats("g2", T(*pos) @ Rz(yaw), 10.0))
        return dict(M=M, h=h, bulge=bulge)

    def group(p):
        if p.name.startswith("Cam lever"):
            return f"lv{int(p.name.split()[-1]) - 1}"
        return "panel"

    def deform(p):
        if not p.name.startswith("Expansion sleeve"):
            return None
        k = int(p.name.split()[-1]) - 1
        bx, by = BORES[k]

        def fn(P, st):
            b = st.get("bulge", [0, 0, 0, 0])[k]
            if b <= 0:
                return P
            g = 1 + b * np.interp(P[:, 2], gz, gv, left=0.0, right=0.031)
            Q = P.copy()
            Q[:, 0] = bx + (P[:, 0] - bx) * g
            Q[:, 1] = by + (P[:, 1] - by) * g
            return Q
        return fn
    right = dict(kind="section", axis="X", focus=BORES[0], half=36, z=(-22, 52),
                 label="Section through plug 1 (folded first)", accent=("Expansion sleeve",))
    return Setup("C10", c.title, c.states["insert"], t_done + 4.0, frame, right, group=group,
                 deform=deform, grippers=("g1", "g2"), caps=caps,
                 note="Approx.: ~0 N to place; ~150–250 N held")


def setup_c11() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c11_vhb_bond")
    c = mod.build()
    hc = handle_center_z()
    t_rel = 8.0
    caps = [(0.0, "1 · Liners already peeled at the depot"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Press: pilot noses locate, VHB pads touch down"),
            (T_SEAT + 0.05, "3 · Hold ~150 N for a few seconds so the tape wets out"),
            (t_rel, "4 · Release and retract (bond builds over hours; not removable)")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, t_rel))
        return dict(M=M, h=h)
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-20, 26),
                 label="Section through a bonded foot", accent=("VHB pad",))
    return Setup("C11", c.title, c.parts, t_rel + 3.0, frame, right, caps=caps,
                 note="Push and hold; permanent")


def setup_c12() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c12_self_latching")
    from voxel_panels.concepts import c5_twist_lock as c5
    c = mod.build()
    knob = next(p for p in c.states["insert"] if p.name.startswith("Reset knob"))
    hc = handle_center_z(knob.shape.bounding_box().min.Z)         # grip the reset key at its peg sockets
    t_rel = 5.6
    rotor = ("Twist spider", "Wedge pads", "Shaft", "Reset knob")
    caps = [(0.0, "1 · Spring pre-wound; catch holds the arms"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Seat: the trigger pin lands on the corner strut"),
            (T_SEAT + 0.05, "3 · Click: the spring fires, arms snap 13° under the corner struts"),
            (t_rel, "4 · Release (turn the reset knob back 13° to remove)")]

    def frame(t):
        M_p, h = panel_pose(t)
        trig = min(max(mod.TRIG_STROKE - h, 0.0), mod.TRIG_STROKE)
        fired = ph(t, T_SEAT + 0.05, T_SEAT + 0.3)
        M = {"panel": M_p, "rotor": M_p @ Rz(c5.DTHETA_B * fired), "trig": M_p @ T(0, 0, trig),
             "pawl": M_p @ T(0, 0, 1.5 * fired)}
        M.update(std_release(t, M_p, hc, t_rel, yaw=c5.DTHETA_B * fired))      # the wrist follows the knob (A7 compliant)
        return dict(M=M, h=h)

    def group(p):
        if p.name.startswith(rotor):
            return "rotor"
        if p.name.startswith("Trigger pin"):
            return "trig"
        if p.name.startswith("Catch link"):
            return "pawl"
        return "panel"
    right = dict(kind="plan", label="View from inside the voxel", accent=("Twist spider", "Wedge pads"))
    return Setup("C12", c.title, c.states["insert"], t_rel + 3.6, frame, right, group=group,
                 caps=caps, note="Install = one push; removal = reset twist")


PUSH_CAPS = lambda what, click, done: [
    (0.0, "1 · Panel held by its handle; D415 has the face pose"),
    (T_APP0, "1 · Approach and align to the face normal"),
    (T_APP1, f"2 · Push: {what}"),
    (T_SEAT + 0.05, f"3 · {click}"),
    (5.0, "4 · Release the handle and retract"), (7.0, done)]


def setup_c13() -> Setup:
    c = importlib.import_module("voxel_panels.concepts.c13_firtree_plugs").build()
    hc = handle_center_z()

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h)

    def deform(p):
        if not p.name.startswith("Fir-tree plug"):
            return None
        bx, by = BORES[int(p.name.split()[-1]) - 1]

        def fn(P, st):
            dx, dy = P[:, 0] - bx, P[:, 1] - by
            r = np.hypot(dx, dy)
            zw = P[:, 2] + st["h"]
            m = (zw > -10.2) & (zw < 0.3) & (r > 9.95)
            if not m.any():
                return P
            k = np.where(m, 9.95 / np.maximum(r, 1e-6), 1.0)
            Q = P.copy()
            Q[:, 0], Q[:, 1] = bx + dx * k, by + dy * k
            return Q
        return fn
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 26),
                 label="Section through a TPU plug", accent=("Fir-tree plug",))
    return Setup("C13", c.title, c.parts, 9.0, frame, right, deform=deform,
                 caps=PUSH_CAPS("ribs fold through the bores", "Ribs spring back behind the boss ends",
                                "Installed (pull straight off to remove)"),
                 note="Approx.: ~60–80 N in, ~100–150 N out")


def setup_c14() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c14_push_push")
    c = mod.build()
    from voxel_panels.concepts._central import HOUSING_TOP
    hc = handle_center_z(HOUSING_TOP)
    tp0, tp1, t_rel = 5.0, 5.8, 6.6
    caps = [(0.0, "1 · Carry by the handle (plunger up, bolts in)"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Seat the panel (~10 N)"),
            (tp0, "3 · Push the handle 10 mm: the cone drives 4 bolts out"),
            (t_rel, "4 · Release: the cam holds it locked (push again to release)")]

    def frame(t):
        M_p, h = panel_pose(t)
        travel = mod.PLUNGER_TRAVEL * ph(t, tp0, tp1)
        off = min(max(travel - (mod.PLUNGER_TRAVEL - mod.BOLT_TRAVEL), 0.0), mod.BOLT_TRAVEL)
        M = {"panel": M_p, "plunger": M_p @ T(0, 0, -travel)}
        for k in range(4):
            a = math.radians(90 * k)
            M[f"b{k}"] = M_p @ T(off * math.cos(a), off * math.sin(a), 0)
        M.update(std_release(t, M_p @ T(0, 0, -travel), hc + mod.PLUNGER_TRAVEL, t_rel))
        return dict(M=M, h=h)

    def group(p):
        if p.name.startswith(("Plunger + cone", "Grasp handle (on plunger)")):
            return "plunger"
        if p.name.startswith("Latch bolt"):
            return f"b{int(p.name.split()[-1]) - 1}"
        return "panel"
    right = dict(kind="section", axis="Y", focus=(64.0, 0.0), half=98, z=(-24, 60), col=0.45, flip=True,
                 label="Section: centre cone > latch bolt > under the strut", accent=("Latch bolt", "Plunger + cone"))
    return Setup("C14", c.title, c.states["insert"], t_rel + 3.0, frame, right, group=group, caps=caps,
                 note="Push to lock, push again to release")


def setup_c15() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c15_squeeze_bore_pins")
    c7 = importlib.import_module("voxel_panels.concepts.c7_squeeze_release")
    c = mod.build()
    hc = TAB_GRIP_Z
    t_rel = 5.0
    caps = [(0.0, "1 · The grasp squeezes the tabs: cables retract the dogs"),
            (T_APP0, "1 · Approach; pins self-locate in the bores"),
            (T_APP1, "2 · Seat the panel (~0 N)"),
            (t_rel, "3 · Open the gripper: dogs spring out behind the boss ends"),
            (t_rel + 2.4, "Installed: grasp again to unlock, then lift")]

    def frame(t):
        M_p, h = panel_pose(t)
        jaw = 44 + 28 * ph(t, t_rel, t_rel + 0.8)
        off = min(max((jaw - 44) / 2, 0.0), c7.TRAVEL)
        lift = 150 * ph(t, t_rel + 1.0, t_rel + 2.4)
        M = {"panel": M_p, "latchR": M_p @ T(off), "latchL": M_p @ T(-off)}
        M.update(gripper_mats("g1", T(0, 0, lift) @ M_p @ T(0, 0, hc) @ arc_comp(jaw), jaw))
        return dict(M=M, h=h, off=off, dog=3.0 * off / c7.TRAVEL)

    def group(p):
        if p.name == "Squeeze tab (R)":
            return "latchR"
        if p.name == "Squeeze tab (L)":
            return "latchL"
        return "panel"

    def deform(p):
        if p.name.startswith("Compression springs"):
            sgn = 1.0 if p.name.endswith("(R)") else -1.0

            def fs(P, st):
                k = (4.0 + st.get("off", 0.0)) / 4.0
                Q = P.copy()
                Q[:, 0] = sgn * (c7.BASE_HALF + (sgn * P[:, 0] - c7.BASE_HALF) * k)
                return Q
            return fs
        if p.name.startswith("Pin dogs"):
            bx, by = BORES[int(p.name.split()[-1]) - 1]
            a = math.atan2(by, bx)
            tv = np.array([-math.sin(a), math.cos(a), 0.0])

            def fd(P, st):
                yl = (P[:, 0] - bx) * tv[0] + (P[:, 1] - by) * tv[1]
                return P + np.outer(np.sign(yl) * st.get("dog", 0.0), tv)
            return fd
        return None
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-22, 26),
                 label="Section through a dog pin", accent=("Pin dogs",))
    return Setup("C15", c.title, c.states["insert"], t_rel + 4.0, frame, right, group=group,
                 deform=deform, caps=caps, note="Install = grasp, place, release")


def setup_c16() -> Setup:
    c = importlib.import_module("voxel_panels.concepts.c16_slam_latch").build()
    from voxel_panels.concepts._central import HOUSING_TOP
    hc = handle_center_z(HOUSING_TOP)
    pz, px = np.array([-9.6, -5.6]), np.array([115.0, 119.0])

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h)

    def deform(p):
        if not p.name.startswith("Slam bolt"):
            return None
        a = math.radians(90 * (int(p.name.split()[-1]) - 1))
        u = np.array([math.cos(a), math.sin(a), 0.0])

        def fn(P, st):
            d = deflection(st["h"], pz, px, -5.0, 0.0, 115.5)
            return P if d <= 0 else P - d * u
        return fn
    right = dict(kind="section", axis="Y", focus=(64.0, 0.0), half=98, z=(-24, 60), col=0.45, flip=True,
                 label="Section: handle plunger > cable > slam bolt > under the strut", accent=("Slam bolt",))
    return Setup("C16", c.title, c.parts, 9.0, frame, right, deform=deform,
                 caps=PUSH_CAPS("struts cam the bevelled bolts in", "Bolts slam out under the struts",
                                "Installed (pull the handle to release, then lift)"),
                 note="Push to latch; pull the handle to release")


def setup_c17() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c17_integral_tabs")
    c9 = importlib.import_module("voxel_panels.concepts.c9_spring_steel_clips")
    c = mod.build()
    hc = handle_center_z()
    sites = c9.clip_sites()
    pz = np.array([c9.D[1], c9.C[1], c9.B[1], mod.A_ROOT[1]])
    pn = np.array([c9.D[0], c9.C[0], c9.B[0], mod.A_ROOT[0]]) + 0.4

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h)

    def deform(p):
        if not p.name.startswith("Integral snap tab"):
            return None
        x, y, ang = sites[int(p.name.split()[-1]) - 1]
        n = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang)), 0.0])

        def fn(P, st):
            d = deflection(st["h"], pz, pn, -5.0, 0.0, 0.0)
            if d <= 0:
                return P
            f = np.clip((-2.0 - P[:, 2]) / 5.0, 0, 1)
            return P - np.outer(d * f, n)
        return fn
    x0, y0 = sites[0][:2]
    xr, yr = (x0 + y0) / math.sqrt(2), (y0 - x0) / math.sqrt(2)
    right = dict(kind="section", axis="Y", focus=(xr - 2, yr), half=18, z=(-18, 10), rot=-45.0,
                 label="Section through an integral tongue", accent=("Integral snap tab",))
    return Setup("C17", c.title, c.parts, 9.0, frame, right, deform=deform,
                 caps=PUSH_CAPS("skin tongues flex past the diamond bars", "Tongues spring out under the bars",
                                "Installed (pull straight off to remove)"),
                 note="One-part panel: the snaps are formed from the skin")


def setup_c18() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c18_powered_latch")
    from voxel_panels.concepts import c5_twist_lock as c5
    c = mod.build()
    hc = handle_center_z()
    ts0, ts1, t_rel = T_SEAT + 0.4, T_SEAT + 1.2, 6.2
    rotor = ("Twist spider", "Wedge pads", "Ring gear", "Stub shaft")
    caps = [(0.0, "1 · Panel held by its fixed handle"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Seat the panel: the seat switch closes"),
            (ts0, "3 · On-board servo turns the arms 15°; BLE: locked"),
            (t_rel, "4 · Release and retract (BLE 'unlock' to remove)")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p, "rotor": M_p @ Rz(c5.DTHETA * ph(t, ts0, ts1))}
        M.update(std_release(t, M_p, hc, t_rel))
        return dict(M=M, h=h)
    group = lambda p: "rotor" if p.name.startswith(rotor) else "panel"
    right = dict(kind="plan", label="View from inside the voxel",
                 accent=("Twist spider", "Micro servo", "2 × 18650", "Controller board"))
    return Setup("C18", c.title, c.states["insert"], t_rel + 3.4, frame, right, group=group, caps=caps,
                 note="Place and let go; the panel locks itself")


def join_scene(site: str, plan_half: float = 175.0) -> dict:
    """Scene for a panel registered on a seam or corner: its voxels, the offset wall around it, plan view."""
    from voxel_panels.voxel import site_faces, site_voxels
    return dict(solids=site_voxels(site), context=wall.context(site=site), plan_solids=site_faces(site),
                plan_bounds=(-plan_half, plan_half, -plan_half, plan_half, -12, 10))


def slide_at(bx: float, by: float, tvec, amount: Callable) -> Callable:
    """Two dogs at (bx, by) slide along +/-tvec, outward by amount(st) mm."""
    tvec = np.asarray(tvec, float)

    def fn(P, st):
        d = amount(st)
        if abs(d) < 1e-6:
            return P
        yl = (P[:, 0] - bx) * tvec[0] + (P[:, 1] - by) * tvec[1]
        return P + np.outer(np.sign(yl) * d, tvec)
    return fn


def setup_c24() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c24_seam_twin_cams")
    from voxel_panels.voxel import SEAM_BORES
    c = mod.build()
    hc = handle_center_z(mod.Z_HANDLE)
    tw0, tw1, t_rel = 5.0, 6.6, 7.0
    caps = [(0.0, "1 · Panel centred on a seam between two voxels"),
            (T_APP0, "1 · Approach; both pins self-locate in the seam bosses"),
            (T_APP1, "2 · Seat the panel (~0 N)"),
            (tw0, "3 · Twist A7 +90°: gears turn both cams, dogs go out"),
            (t_rel, "4 · Release: the panel now clamps the seam")]

    def frame(t):
        M_p, h = panel_pose(t)
        th = mod.TWIST * ph(t, tw0, tw1)
        M = {"panel": M_p, "hub": M_p @ Rz(th)}
        for k, (bx, by) in enumerate(SEAM_BORES):
            M[f"cam{k}"] = M_p @ T(bx, by, 0) @ Rz(-th) @ T(-bx, -by, 0)
        M.update(std_release(t, M_p, hc, t_rel, yaw=th))
        return dict(M=M, h=h, u=th / mod.TWIST)

    def group(p):
        if p.name.startswith(("Drive gear", "Rotating grasp handle")):
            return "hub"
        if p.name.startswith("Cam + driven gear"):
            return f"cam{int(p.name.split()[-1]) - 1}"
        return "panel"

    def deform(p):
        if not p.name.startswith("Cam dogs"):
            return None
        bx, by = SEAM_BORES[int(p.name.split()[-1]) - 1]
        return slide_at(bx, by, (0, 1, 0), lambda st: 3.0 * st["u"])
    right = dict(kind="section", axis="Y", focus=(0.0, 0.0), half=46, z=(-28, 44),
                 label="Section through both seam pins (two voxels)", accent=("Cam dogs", "Cam + driven gear"))
    return Setup("C24", c.title, c.states["insert"], t_rel + 3.6, frame, right, group=group, deform=deform,
                 caps=caps, note="Panel on a seam: one twist locks both voxels' bosses", scene=join_scene("seam"))


def setup_c25() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c25_seam_sma_dogs")
    c15 = importlib.import_module("voxel_panels.concepts.c15_squeeze_bore_pins")
    c20 = importlib.import_module("voxel_panels.concepts.c20_sma_release")
    from voxel_panels.voxel import SEAM_BORES
    c = mod.build()
    hc = handle_center_z()
    z0, z1 = c15.DOG_Z
    hi = c15.DOG_OUT[1]
    pz, pr = np.array([z0, z0 + c20.BEVEL, z1]), np.array([hi - c20.BEVEL, hi, hi])

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, rel=0.0)

    def rm_frame(u):
        down = 150 * (1 - ph(u, 0.0, 1.4))
        jaw = 72 + (HANDLE_JAW - 72) * ph(u, 1.4, 2.0)
        tau = T_SEAT - (T_SEAT - T_APP0) * ph(u, 3.6, 5.8)
        M_p, h = panel_pose(tau)
        M = {"panel": M_p}
        M.update(gripper_mats("g1", T(0, 0, down) @ M_p @ T(0, 0, hc), jaw))
        return dict(M=M, h=h, rel=ph(u, 2.3, 3.1))

    def deform(p):
        if not p.name.startswith("Bevelled dogs"):
            return None
        bx, by = SEAM_BORES[int(p.name.split()[-1]) - 1]
        return slide_at(bx, by, (0, 1, 0),
                        lambda st: -max(deflection(st["h"], pz, pr, -10.0, 0.0, 10.0), 3.0 * st.get("rel", 0.0)))
    right = dict(kind="section", axis="X", focus=SEAM_BORES[1], half=30, z=(-24, 34),
                 label="Section through the upper seam pin", accent=("Bevelled dogs",))
    rm = dict(frame=rm_frame, duration=6.4,
              caps=[(0.0, "5 · Removal: grasp the handle (fingertip contacts meet the pads)"),
                    (2.2, "6 · ~2 A for 1 s: the SMA actuator pulls both dog pairs in"),
                    (3.5, "7 · Lift off (~0 N on the voxels)"),
                    (5.8, "Removed: current off, dogs spring back, ready to reuse")])
    return Setup("C25", c.title, c.parts, 9.0, frame, right, deform=deform, rm=rm,
                 caps=PUSH_CAPS("the seam bores cam the dogs in", "Dogs spring out behind both seam bosses",
                                "Installed on the seam (grasp + 1 s pulse to release)"),
                 note="Panel on a seam: push on, release through the grasp", scene=join_scene("seam"))


def setup_c26() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c26_corner_spider")
    from voxel_panels.concepts import c5_twist_lock as c5
    c = mod.build()
    parts = c.states["insert"]
    hc = handle_center_z(Z_SHEET_TOP + c5.WASHER_T)
    tw0, tw1, t_rel = 5.0, 6.4, 6.8
    rotor = ("Corner spider", "Wedge pads", "Shaft", "Rotating grasp handle")
    caps = [(0.0, "1 · Panel centred on a corner where four voxels meet"),
            (T_APP0, "1 · Approach; the wedges centre it on the four diamond bars"),
            (T_APP1, "2 · Seat: the arms drop into the corner window along the seams"),
            (tw0, "3 · Twist A7 −21°: each arm swings under a different voxel's bar"),
            (t_rel, "4 · Release: one panel now ties four voxels together")]

    def frame(t):
        M_p, h = panel_pose(t)
        ang = mod.TWIST * ph(t, tw0, tw1)
        M = {"panel": M_p, "rotor": M_p @ Rz(ang)}
        M.update(std_release(t, M_p, hc, t_rel, yaw=ang))
        return dict(M=M, h=h)

    group = lambda p: "rotor" if p.name.startswith(rotor) else "panel"
    right = dict(kind="plan", label="View from inside: four voxels around the corner",
                 accent=("Corner spider", "Wedge pads"))
    return Setup("C26", c.title, parts, t_rel + 3.6, frame, right, group=group, caps=caps,
                 note="Panel on a 4-voxel corner: one twist, four voxels", scene=join_scene("corner"))


def dog_slide(k: int, amount: Callable) -> Callable:
    """The two dogs in bore k slide tangentially (local +/-Y), outward by amount(st) mm."""
    bx, by = BORES[k]
    a = math.atan2(by, bx)
    tvec = np.array([-math.sin(a), math.cos(a), 0.0])

    def fn(P, st):
        d = amount(st)
        if abs(d) < 1e-6:
            return P
        yl = (P[:, 0] - bx) * tvec[0] + (P[:, 1] - by) * tvec[1]
        return P + np.outer(np.sign(yl) * d, tvec)
    return fn


def setup_c19() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c19_quarter_turn_cams")
    c = mod.build()
    hc = handle_center_z(mod.Z_HANDLE)
    tw0, tw1, t_rel = 5.0, 6.6, 7.0
    caps = [(0.0, "1 · Panel held by its rotating handle (cams open)"),
            (T_APP0, "1 · Approach; the four cam pins self-locate"),
            (T_APP1, "2 · Seat the panel (~0 N)"),
            (tw0, "3 · Twist A7 +90°: the linkage turns all four cams"),
            (t_rel, "4 · Release and retract (twist back to remove)")]

    def frame(t):
        M_p, h = panel_pose(t)
        th = mod.TWIST * ph(t, tw0, tw1)
        M = {"panel": M_p, "hub": M_p @ Rz(th)}
        for k in range(4):
            bx, by = BORES[k]
            M[f"cam{k}"] = M_p @ T(bx, by, 0) @ Rz(th) @ T(-bx, -by, 0)
            a0, a1 = math.radians(mod.A0[k]), math.radians(mod.A0[k] + th)
            M[f"rod{k}"] = M_p @ T(mod.R_CRANK * (math.cos(a1) - math.cos(a0)),
                                   mod.R_CRANK * (math.sin(a1) - math.sin(a0)), 0)
        M.update(std_release(t, M_p, hc, t_rel, yaw=th))
        return dict(M=M, h=h, u=th / mod.TWIST)

    def group(p):
        if p.name.startswith(("Rotating hub", "Rotating grasp handle")):
            return "hub"
        if p.name.startswith("Cam shaft"):
            return f"cam{int(p.name.split()[-1]) - 1}"
        if p.name.startswith("Link rod"):
            return f"rod{int(p.name.split()[-1]) - 1}"
        return "panel"

    def deform(p):
        if not p.name.startswith("Cam dogs"):
            return None
        return dog_slide(int(p.name.split()[-1]) - 1, lambda st: 3.0 * st["u"])
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 40),
                 label="Section through cam pin 1", accent=("Cam dogs", "Cam shaft"))
    return Setup("C19", c.title, c.states["insert"], t_rel + 3.6, frame, right, group=group, deform=deform,
                 caps=caps, note="One wrist twist locks four bore cams; twist back to remove")


def setup_c20() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c20_sma_release")
    c15 = importlib.import_module("voxel_panels.concepts.c15_squeeze_bore_pins")
    c = mod.build()
    hc = handle_center_z()
    z0, z1 = c15.DOG_Z
    hi = c15.DOG_OUT[1]
    pz, pr = np.array([z0, z0 + mod.BEVEL, z1]), np.array([hi - mod.BEVEL, hi, hi])

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, rel=0.0)

    def rm_frame(u):
        down = 150 * (1 - ph(u, 0.0, 1.4))
        jaw = 72 + (HANDLE_JAW - 72) * ph(u, 1.4, 2.0)
        tau = T_SEAT - (T_SEAT - T_APP0) * ph(u, 3.6, 5.8)
        M_p, h = panel_pose(tau)
        M = {"panel": M_p}
        M.update(gripper_mats("g1", T(0, 0, down) @ M_p @ T(0, 0, hc), jaw))
        return dict(M=M, h=h, rel=ph(u, 2.3, 3.1))

    def deform(p):
        if not p.name.startswith("Bevelled dogs"):
            return None
        return dog_slide(int(p.name.split()[-1]) - 1,
                         lambda st: -max(deflection(st["h"], pz, pr, -10.0, 0.0, 10.0), 3.0 * st.get("rel", 0.0)))
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 34),
                 label="Section through a dog pin", accent=("Bevelled dogs",))
    rm = dict(frame=rm_frame, duration=6.4,
              caps=[(0.0, "5 · Removal: grasp the handle (fingertip contacts meet the pads)"),
                    (2.2, "6 · ~2 A for 1 s: the SMA actuator pulls the cables, dogs retract"),
                    (3.5, "7 · Lift off (~0 N on the voxel)"),
                    (5.8, "Removed: current off, dogs spring back, ready to reuse")])
    return Setup("C20", c.title, c.parts, 9.0, frame, right, deform=deform, rm=rm,
                 caps=PUSH_CAPS("the bores cam the bevelled dogs in", "Dogs spring out behind the boss ends",
                                "Installed (grasp + 1 s pulse to release)"),
                 note="Push to install; a current pulse through the grasp releases it")


C21_YAW, C21_LIFT, C21_OUT = -90.0, 12.0, 5.0


def setup_c21() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c21_toggle_latches")
    c = mod.build()
    hc = handle_center_z()
    t0, dt = 4.8, 2.4
    t_done = t0 + 4 * dt
    park = np.array([260.0, -250.0, 320.0])
    PL, PH = np.array(mod.P_LEVER), np.array(mod.P_HOOK)
    knob = np.array([122.0 + C21_OUT, 0.0, mod.P_LEVER[2] + 2.0 + KEY_H, 1.0])   # press the knob's outer half
    caps = [(0.0, "1 · Arm 1 carries the panel; levers up, hooks swung in"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Seat: the pilot noses locate it (~10 N)"),
            (t0, "3 · Arm 2 presses each lever flat: the hook swings under the strut"),
            (t_done, "4 · Locked and preloaded: both arms release and retract"),
            (t_done + 2.6, "Installed: lift the levers to remove")]

    def about(p, deg):
        return T(*p) @ Ry(deg) @ T(*(-p))

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, t_done + 0.8))
        pos, prev, yaw, prev_yaw = park.copy(), park.copy(), 0.0, 0.0
        for k in range(4):
            ts = t0 + k * dt
            press = ph(t, ts + 1.2, ts + 1.8)
            R = Rz(90 * k)
            M[f"lev{k}"] = M_p @ R @ about(PL, -mod.LEVER_OPEN * press) @ Rz(-90 * k)
            M[f"hook{k}"] = M_p @ R @ about(PH, -mod.HOOK_OPEN * press) @ Rz(-90 * k)
            tip = lambda pr: (R @ about(PL, mod.LEVER_OPEN * (1 - pr)) @ knob)[:3] + (0, 0, FT_BELOW + C21_LIFT)
            hover0, hover1 = tip(0.0) + (0, 0, 35), tip(1.0) + (0, 0, 35)
            yk = 90.0 * k + C21_YAW                  # wrist camera tangential, clear of arm 1
            if ts <= t < ts + dt:
                yaw = yk
                if t < ts + 0.8:
                    pos, yaw = orbit(prev, prev_yaw, hover0, yk, ph(t, ts, ts + 0.8))
                elif t < ts + 1.2:
                    pos = lerp(hover0, tip(0.0), ph(t, ts + 0.8, ts + 1.2))
                elif t < ts + 1.8:
                    pos = tip(press)
                else:
                    pos = lerp(tip(1.0), hover1, ph(t, ts + 1.8, ts + dt))
            prev, prev_yaw = hover1, yk
        if t >= t_done:
            pos, yaw = orbit(prev, prev_yaw, park, 0.0, ph(t, t_done, t_done + 0.8))
        M.update(gripper_mats("g2", T(*pos) @ Rz(yaw), 10.0))
        return dict(M=M, h=h)

    def group(p):
        if p.name.startswith("Toggle lever"):
            return f"lev{int(p.name.split()[-1]) - 1}"
        if p.name.startswith("Draw hook"):
            return f"hook{int(p.name.split()[-1]) - 1}"
        return "panel"
    right = dict(kind="section", axis="Y", focus=(100.0, 0.0), half=34, z=(-14, 50), flip=True,
                 label="Section through latch 1 (pressed first)", accent=("Draw hook", "Toggle lever"))
    return Setup("C21", c.title, c.states["insert"], t_done + 4.4, frame, right, group=group,
                 grippers=("g1", "g2"), caps=caps, note="Over-centre: positive, preloaded, no springs to wear")


def setup_c22() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c22_bladder_plugs")
    c = mod.build()
    hc = handle_center_z()
    ti0, ti1, t_rel = 5.0, 7.0, 7.6
    zi = np.array([-18.6, -17.6, -15.6, -13.2, -11.6, -10.6])
    ri = np.array([4.0, 9.0, 13.0, 14.6, 14.4, 9.6])
    zd, rd = np.array([-18.6, -17.0, -10.6]), np.array([7.0, 9.0, 9.0])
    caps = [(0.0, "1 · Grasp: the fingertip nozzle seals on the valve"),
            (T_APP0, "1 · Approach and align to the face normal"),
            (T_APP1, "2 · Place: deflated bladders drop through the bores (~0 N)"),
            (ti0, "3 · Inflate to ~2 bar: bladders bulge behind the boss ends"),
            (t_rel, "4 · Release: the check valve holds the air")]

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, t_rel))
        return dict(M=M, h=h, inf=ph(t, ti0, ti1))

    def deform(p):
        if not p.name.startswith("Bladder"):
            return None
        bx, by = BORES[int(p.name.split()[-1]) - 1]
        a = math.atan2(by, bx)
        c_, s_ = math.cos(a), math.sin(a)

        def fn(P, st):
            u = st.get("inf", 0.0)
            if u <= 0:
                return P
            dx, dy, z = P[:, 0] - bx, P[:, 1] - by, P[:, 2]
            xl, yl = dx * c_ + dy * s_, -dx * s_ + dy * c_
            f = 1 + u * (np.interp(z, zi, ri) / np.maximum(np.interp(z, zd, rd), 1e-3) - 1)
            xl, yl = np.minimum(xl * f, mod.X_OUT), yl * f
            Q = P.copy()
            Q[:, 0], Q[:, 1] = bx + xl * c_ - yl * s_, by + xl * s_ + yl * c_
            return Q
        return fn
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-26, 30),
                 label="Section through a bladder", accent=("Bladder",))
    return Setup("C22", c.title, c.states["insert"], t_rel + 3.4, frame, right, deform=deform, caps=caps,
                 note="Air in through the grasp to lock; vent to release")


def setup_c23() -> Setup:
    mod = importlib.import_module("voxel_panels.concepts.c23_release_key")
    c9 = importlib.import_module("voxel_panels.concepts.c9_spring_steel_clips")
    c17 = importlib.import_module("voxel_panels.concepts.c17_integral_tabs")
    c = mod.build()
    parts = c.parts + mod.key_parts()
    hc, hk = handle_center_z(), handle_center_z(mod.Z_KEY_HANDLE)
    sites = c9.clip_sites()
    pz = np.array([c9.D[1], c9.C[1], c9.B[1], c17.A_ROOT[1]])
    pn = np.array([c9.D[0], c9.C[0], c9.B[0], c17.A_ROOT[0]]) + 0.4
    rack = np.array([-420.0, 320.0, 200.0])
    retract = np.array([0.0, 0.0, 150 + hc])

    def frame(t):
        M_p, h = panel_pose(t)
        M = {"panel": M_p, "key": T(0, 0, 4000)}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, key=0.0)

    def rm_frame(u):
        if u < 1.0:                                    # empty gripper goes to the tool rack
            g = lerp(retract, rack + (0, 0, hk), ph(u, 0.0, 1.0))
            M_k = T(*rack)
            jaw = 72.0
        else:
            jaw = HANDLE_JAW
            above = np.array([0.0, 0.0, 200.0])
            kp = lerp(rack, above, ph(u, 1.3, 2.5))
            dz = kp[2] * (1 - ph(u, 2.5, 3.9)) if u >= 2.5 else kp[2]
            kp = np.array([kp[0], kp[1], dz])
            M_k = T(*kp)
        lever = float(np.clip((7.0 - (M_k[2, 3] if u >= 2.5 else 99)) / 7.0, 0, 1))
        tau = T_SEAT - (T_SEAT - T_APP0) * ph(u, 4.3, 6.4)
        M_p, h = panel_pose(tau)
        if u >= 4.3:
            M_k = M_p
        Mg = M_k @ T(0, 0, hk) if u >= 1.0 else T(*g)    # holding: the gripper turns with the key
        M = {"panel": M_p, "key": M_k}
        M.update(gripper_mats("g1", Mg, jaw))
        return dict(M=M, h=0.0, key=lever)

    def group(p):
        return "key" if p.name.startswith("Release key") else "panel"

    def deform(p):
        if not p.name.startswith("Integral snap tab"):
            return None
        x, y, ang = sites[int(p.name.split()[-1]) - 1]
        n = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang)), 0.0])
        tang = np.array([-n[1], n[0], 0.0])
        root = np.array([x, y, 0.0]) + n * c17.A_ROOT[0] + np.array([0.0, 0.0, c17.A_ROOT[1]])

        def fn(P, st):
            Q = P
            d = deflection(st["h"], pz, pn, -5.0, 0.0, 0.0)
            if d > 0:
                f = np.clip((-2.0 - P[:, 2]) / 5.0, 0, 1)
                Q = P - np.outer(d * f, n)
            if st.get("key", 0.0) > 0:
                R3 = Raxis(tang, mod.RELEASE_DEG * st["key"])[:3, :3]
                Q = (Q - root) @ R3.T + root
            return Q
        return fn
    x0, y0 = sites[0][:2]
    xr, yr = (x0 + y0) / math.sqrt(2), (y0 - x0) / math.sqrt(2)
    right = dict(kind="section", axis="Y", focus=(xr - 2, yr), half=18, z=(-18, 24), rot=-45.0,
                 label="Section through a tongue + key blade", accent=("Integral snap tab", "Release key: blades"),
                 zoom_rm="7 ·")
    rm = dict(frame=rm_frame, duration=7.0,
              caps=[(0.0, "5 · Removal: fetch the release key from the tool rack"),
                    (1.3, "6 · Carry the key over the panel"),
                    (2.5, "7 · Press the key on (~30 N): blades lever the tongues off the bars"),
                    (4.3, "8 · Lift: the panel comes away inside the key (~0 N on the voxel)"),
                    (6.4, "Removed: strip the key off in the rack; panel ready to reuse")])
    return Setup("C23", c.title, parts, 9.0, frame, right, group=group, deform=deform, rm=rm,
                 caps=PUSH_CAPS("skin tongues flex past the diamond bars", "Tongues spring out under the bars",
                                "Installed (remove with the release key)"),
                 note="One-part snap panel; one shared key makes removal zero-force")


# removal by reversed playback: the robot undoes its own motions. Captions are anchored at
# install times and shown while the reversed playback passes them (latest anchor first).
HOLD = 0.8
_L0 = "Lift off (~0 N on the voxel)"
REV = {
    "C1": [(T_SEAT + 0.05, "6 · Pull straight off: ~100 N through the bosses, barbs flex out")],
    "C2": [(T_SEAT + 0.05, "6 · Pull straight off: ~75 N through the corner struts")],
    "C3": [(T_SEAT + 0.05, "6 · Pull straight off: ~60–100 N, balls ride back over the bore edge")],
    "C4": [(14.4, "6 · Arm 2 pulls each plunger up 18 mm: collets unlock"),
           (T_SEAT + 0.05, "7 · Lift off (~15 N while the collets flex)")],
    "C5": [(6.6, "6 · Twist A7 +13°: the arms swing back into the window"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C6": [(19.4, "7 · Arm 2 turns three knobs back 90°, arm 1 regrasps, then the last one: cams swing clear"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C7": [(5.8, "6 · Close on the tabs: the latches retract"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C8": [(6.0, "6 · Swing the top out: ~25 N pulls the snap pin"),
           (4.6, "7 · Raise 9 mm: the hooks leave the bottom strut"), (3.6, "8 · Move away from the wall")],
    "C9": [(T_SEAT + 0.05, "6 · Pull straight off: ~65 N, bows cam back over the diamond bars")],
    "C10": [(14.4, "6 · Arm 2 flips each cam lever back: the sleeves relax"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C12": [(T_SEAT + 0.3, "6 · Turn the reset knob back 13°: arms swing back, spring re-cocked"),
            (T_SEAT, f"7 · {_L0}")],
    "C13": [(T_SEAT + 0.05, "6 · Pull straight off: ~120 N, the TPU ribs fold back through the bores")],
    "C14": [(5.8, "6 · Push the handle again: the cam releases, bolts retract"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C15": [(5.8, "6 · Close on the tabs: cables retract the eight dogs"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C16": [(T_SEAT + 0.05, "6 · Pull the handle: cables retract the bolts, then the panel lifts")],
    "C17": [(T_SEAT + 0.05, "6 · Pull straight off: ~60 N, tongues cam back over the bars")],
    "C18": [(5.6, "6 · BLE 'unlock': the servo turns the arms back 15°"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C19": [(6.6, "6 · Twist A7 −90°: the cams pull the dogs in"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C21": [(14.4, "6 · Arm 2 lifts each lever: the hooks swing clear"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C22": [(7.0, "6 · Vent through the fingertip nozzle: bladders collapse"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C24": [(6.6, "6 · Twist A7 −90°: both cams pull their dogs in"), (T_SEAT + 0.05, f"7 · {_L0}")],
    "C26": [(6.4, "6 · Twist A7 +21°: the arms swing back to the seams"), (T_SEAT + 0.05, f"7 · {_L0}")],
}


def rev_caption(tau: float, caps: list[tuple[float, str]]) -> str:
    out = caps[0][1]
    for t0, s_ in caps:
        if tau <= t0:
            out = s_
    return out


def timeline(s: Setup, key: str):
    """-> (total duration, fn t -> (state, caption, phase)) covering install, hold, removal."""
    D = s.duration
    if s.rm is not None:
        R = s.rm["duration"]

        def at(t):
            if t <= D + HOLD:
                tt = min(t, D)
                return s.frame(tt), caption(tt, s.caps), "INSTALL"
            u = t - D - HOLD
            return s.rm["frame"](u), caption(u, s.rm["caps"]), "REMOVAL"
        return D + HOLD + R, at
    if key in REV:
        caps = ([(1e9, "5 · Removal: the robot returns and grasps the handle")] + REV[key] +
                [(T_APP0 + 0.4, "Removed: the panel is ready to reuse")])

        def at(t):
            if t <= D + HOLD:
                tt = min(t, D)
                return s.frame(tt), caption(tt, s.caps), "INSTALL"
            tau = max(D - (t - D - HOLD), 0.0)
            return s.frame(tau), rev_caption(tau, caps), "REMOVAL"
        return 2 * D + HOLD, at
    return D, lambda t: (s.frame(t), caption(t, s.caps), "INSTALL")


SETUPS = {"C1": lambda: setup_passive("C1"), "C2": lambda: setup_passive("C2"),
          "C3": lambda: setup_passive("C3"), "C4": setup_c4, "C5": setup_c5, "C6": setup_c6,
          "C7": setup_c7, "C8": setup_c8, "C9": setup_c9, "C10": setup_c10, "C11": setup_c11,
          "C12": setup_c12, "C13": setup_c13, "C14": setup_c14, "C15": setup_c15,
          "C16": setup_c16, "C17": setup_c17, "C18": setup_c18, "C19": setup_c19, "C20": setup_c20,
          "C21": setup_c21, "C22": setup_c22, "C23": setup_c23, "C24": setup_c24, "C25": setup_c25,
          "C26": setup_c26}


# ---------------------------------------------------------------------------------------
@dataclass
class Item:
    actor: object
    group: str
    mesh: pv.PolyData | None = None
    base: np.ndarray | None = None
    fn: Callable | None = None
    rot: float = 0.0                      # right-viewport section rotation about Z (deg)
    ghost: bool = False                   # left view: fades out while the camera closes on the mechanism
    op: float = 1.0
    floor: float | None = None            # opacity fraction at the closest point (None: the scene's ghost_op)


def add(p, items, shape_or_mesh, color, group, fn=None, edges=True, opacity=1.0, rot=0.0, ghost=False):
    m = shape_or_mesh if isinstance(shape_or_mesh, pv.PolyData) else to_poly(shape_or_mesh)
    if m is None:
        return
    m = m.copy()
    a = p.add_mesh(m, color=color, opacity=opacity, ambient=0.22, diffuse=0.85, specular=0.15)
    items.append(Item(a, group, m, m.points.copy() if fn else None, fn, rot, ghost, opacity))
    if edges:
        e = m.extract_feature_edges(feature_angle=35, boundary_edges=True, non_manifold_edges=False,
                                    manifold_edges=False)
        if e.n_points:
            ea = p.add_mesh(e, color="#1a1a1a", line_width=1.0, opacity=0.5 * opacity)
            items.append(Item(ea, group, e, e.points.copy() if fn else None, fn, rot, ghost, 0.5 * opacity))


# ---- locating the close-up in the overview -------------------------------------------------------
C_LOC = "#f0a202"            # amber: the close-up's plane / window, in both viewports
C_LOC_TXT = "#a86a00"
C_MECH = "#e3120b"           # mechanism parts (the close-up's accent), red in both viewports
GHOST_OP = 0.18              # opacity of panel / box / grippers when the camera is closest


def zoom_windows(s: Setup, key: str, D_total: float) -> list[tuple[float, float, float, float]]:
    """Overview close-in windows (ramp-in start, close, hold end, ramp-out end), global time.
    One at the lock step of the install ('3 ·' caption), mirrored for reversed removal, or at the
    removal's release step ('6 ·', or right['zoom_rm']) for a custom removal."""
    def window(caps, tag, D):
        ts = [t for t, c in caps if c.startswith(tag)]
        if not ts:
            return None
        t3 = ts[0]
        later = [t for t, c in caps if t > t3 and not c.startswith(tag)]
        t_next = later[0] if later else D
        hold = min(max(t_next + 0.5, t3 + 1.6), t3 + 3.2, D - 1.0)
        return (max(t3 - 1.9, 0.0), max(t3 - 0.7, 0.3), hold, min(hold + 1.1, D))
    D = s.duration
    out = []
    w = window(s.caps, "3 ·", D)
    if w is None:
        w = (0.35 * D, 0.45 * D, 0.6 * D, 0.7 * D)
    out.append(w)
    if s.rm is not None:
        wr = window(s.rm["caps"], s.right.get("zoom_rm", "6 ·"), s.rm["duration"])
        if wr:
            out.append(tuple(D + HOLD + x for x in wr))
    elif key in REV:
        m = 2 * D + HOLD
        out.append(tuple(m - x for x in reversed(w)))
    return out


def zoom_u(t: float, wins) -> float:
    u = 0.0
    for a0, a1, b0, b1 in wins:
        if a0 <= t <= b1:
            u = max(u, ease(min((t - a0) / max(a1 - a0, 1e-6), 1.0)) * (1 - ease(max((t - b0) / max(b1 - b0, 1e-6), 0.0))))
    return u


def locator(r: dict, scene: dict):
    """-> (outline / plane meshes, label point, close-in focus, close-in view height) in face coords."""
    if r["kind"] == "section":
        x0, y0 = r["focus"]
        h, (z0, z1) = r["half"], r["z"]
        if r["axis"] == "X":
            P = np.array([[x0, y0 - h, z0], [x0, y0 + h, z0], [x0, y0 + h, z1], [x0, y0 - h, z1]], float)
            top = np.array([x0, y0 + h, z1])
        else:
            P = np.array([[x0 - h, y0, z0], [x0 + h, y0, z0], [x0 + h, y0, z1], [x0 - h, y0, z1]], float)
            top = np.array([x0 + h, y0, z1])
        R3 = Rz(-r.get("rot", 0.0))[:3, :3]
        P, top = P @ R3.T, R3 @ top + 0.12 * max(2 * h, z1 - z0, 120) * np.asarray(wall.UP)
        F = P.mean(axis=0)
        ext = max(2 * h, z1 - z0)
        plane = pv.PolyData(P, np.array([4, 0, 1, 2, 3]))
        return plane, top, F, max(3.6 * ext, 300.0)
    b = scene.get("plan_bounds", (-165, 165, -165, 165, -12, 10))
    z = b[4] - 2
    P = np.array([[b[0], b[2], z], [b[1], b[2], z], [b[1], b[3], z], [b[0], b[3], z]], float)
    plane = pv.PolyData(P, np.array([4, 0, 1, 2, 3]))
    return plane, np.array([b[1], 0.5 * (b[2] + b[3]), z]), np.array([0.5 * (b[0] + b[1]), 0.5 * (b[2] + b[3]), -6.0]), \
        1.5 * max(b[1] - b[0], b[3] - b[2])


def render_video(key: str, preview: bool = False, review_times=()):
    s = SETUPS[key]()
    fps = 12 if preview else 30
    W, Hh = (1280, 720) if preview else (1600, 900)
    OUT.mkdir(parents=True, exist_ok=True)
    cw = s.right.get("col", 0.4)
    p = pv.Plotter(shape=(1, 2), window_size=(W, Hh), off_screen=True, col_weights=[1 - cw, cw],
                   border=True, border_color="#d0d6da", lighting="light_kit")
    items_l, items_r = [], []
    g = gripper_local()

    # ---- left: overview
    p.subplot(0, 0)
    p.set_background("white")
    vox_solids = s.scene.get("solids") or voxel_cell().solids()
    is_mech = lambda part: part.name.startswith(s.right.get("accent", ("\0",)))
    for sld in vox_solids:
        add(p, items_l, sld, C_VOX, "static")
    for shp, col in s.scene.get("context", wall.context() if "solids" not in s.scene else []):
        add(p, items_l, shp, col, "static", ghost=True)   # the rest of the wall: voxels + installed panels
    n_l = len(items_l)
    for part in s.parts:
        mech = is_mech(part)
        add(p, items_l, part.shape, C_MECH if mech else part.color, s.group(part), s.deform(part), ghost=not mech)
        if part.name.startswith("Payload bay"):              # clear volume: vanishes in the close-in
            for it in items_l[n_l:]:
                it.floor = 0.0
        n_l = len(items_l)
    for name in s.grippers:
        for k in g:
            grp = name if k == "body" else name + k
            for shp, col in g[k]:
                add(p, items_l, shp, col, grp, edges=False, ghost=True)
    loc_plane, loc_top, loc_F, loc_h = locator(s.right, s.scene)
    loc_tag = "A-A" if s.right["kind"] == "section" else "View A"
    fill_op = 0.30 if s.right["kind"] == "section" else 0.06
    loc_fill = p.add_mesh(loc_plane, color=C_LOC, opacity=fill_op, lighting=False)
    p.add_mesh(loc_plane.extract_feature_edges(boundary_edges=True, feature_edges=False, manifold_edges=False),
               color=C_LOC, line_width=4, lighting=False)
    p.add_point_labels(np.array([loc_top]), [f" {loc_tag}: close-up at right "], always_visible=True,
                       font_size=13, text_color="white", shape_color=C_LOC, shape_opacity=0.95,
                       point_color=C_LOC, point_size=12, render_points_as_spheres=True, margin=4, bold=True)
    p.enable_depth_peeling(number_of_peels=6)
    cam_spec = s.scene.get("cam", wall.VIDEO_CAM)
    p.camera_position = cam_spec
    p.reset_camera(bounds=s.scene.get("bounds", (-210, 210, -210, 210, -120, 330)))
    p.camera.zoom(s.scene.get("zoom", 1.05))
    cam0 = np.array(p.camera.position) - np.array(p.camera.focal_point)
    foc = np.array(p.camera.focal_point)
    d0 = float(np.linalg.norm(cam0))
    d1 = min(loc_h / (2 * math.tan(math.radians(p.camera.view_angle) / 2)), 0.8 * d0)
    dir0 = cam0 / d0
    dirc = dir0 + np.array([0.0, 0.0, 0.9])                           # close-in: swing toward face-on
    dirc /= np.linalg.norm(dirc)
    z_top = max(pt.shape.bounding_box().max.Z for pt in s.parts)       # keep the close-in camera outside
    d1 = max(d1, (z_top + 60 - loc_F[2]) / dirc[2])                # the panel / box (face +Z = robot side)
    d1 = min(d1, 0.8 * d0)
    def label(text, pos, size, color):
        a = p.add_text(text, position=pos, viewport=True, font_size=size, color=color)
        tp = a.GetTextProperty()
        tp.SetBackgroundColor(1, 1, 1)
        tp.SetBackgroundOpacity(0.85)
        return a
    label(s.title, (0.02, 0.93), 15, "#121212")
    phase = label("INSTALL", (0.80, 0.93), 12, "#e3120b")
    cap = label(" ", (0.02, 0.88), 11, "#2e6f8e")
    if s.note:
        label(s.note, (0.02, 0.84), 9, "#4b5560")

    # ---- right: close-up
    p.subplot(0, 1)
    p.set_background("white")
    r = s.right
    accent = lambda part: "#e3120b" if part.name.startswith(r.get("accent", ("\0",))) else part.color
    if r["kind"] == "section":
        x0, y0 = r["focus"]
        rot = r.get("rot", 0.0)
        from build123d import Rot as _Rot
        RR = _Rot(0, 0, rot)
        if r["axis"] == "X":
            box = ((x0 - 20, y0, 40), (40, 2 * r["half"], 260))
            bounds = (x0 - 1, x0, y0 - r["half"], y0 + r["half"], *r["z"])
            view = (1, 0, 0)
        else:                                        # wall: X is vertical, so no flip is needed
            box = ((x0, y0 - 20, 40), (2 * r["half"], 40, 260))
            bounds = (x0 - r["half"], x0 + r["half"], y0 - 1, y0, *r["z"])
            view = (0, 1, 0)
        for sld in vox_solids:
            cs = cut(RR * sld, box)
            if cs is not None:
                add(p, items_r, cs, C_VOX, "static")
        for part in s.parts:
            cs = cut(RR * part.shape, box)
            if cs is not None:
                add(p, items_r, cs, accent(part), s.group(part), s.deform(part), rot=rot)
        c = [(bounds[0] + bounds[1]) / 2, (bounds[2] + bounds[3]) / 2, (bounds[4] + bounds[5]) / 2]
        p.camera_position = [tuple(np.array(c) + 800 * np.array(view)), tuple(c), wall.section_up(r["axis"])]
        p.enable_parallel_projection()
        p.reset_camera(bounds=bounds)
    else:
        for sld in s.scene.get("plan_solids") or [exposed_face()]:
            add(p, items_r, sld, C_VOX, "static")
        for part in s.parts:
            add(p, items_r, part.shape, accent(part), s.group(part), s.deform(part))
        p.camera_position = s.scene.get("plan_cam", [(0, 0, -900), (0, 0, 0), wall.UP])
        p.enable_parallel_projection()
        p.reset_camera(bounds=s.scene.get("plan_bounds", (-165, 165, -165, 165, -12, 10)))
    p.add_text(r["label"], position=(0.03, 0.93), viewport=True, font_size=11, color="#121212")
    lt = p.add_text(f" {loc_tag} " + ("(amber plane in the overview) " if r["kind"] == "section"
                                      else "(amber outline in the overview) "),
                    position=(0.03, 0.885), viewport=True, font_size=10, color="white")
    lt.GetTextProperty().SetBackgroundColor(*pv.Color(C_LOC).float_rgb)
    lt.GetTextProperty().SetBackgroundOpacity(1.0)
    lt.GetTextProperty().SetBold(True)
    p.add_text("red = fastening mechanism", position=(0.03, 0.85), viewport=True, font_size=9, color=C_MECH)
    p.add_text("Concept-level animation · approximate geometry\nsimplified 2F-85 / iiwa / D415 models",
               position=(0.03, 0.02), viewport=True, font_size=8, color="#6b7680")
    p.enable_anti_aliasing("msaa", multi_samples=8)

    path = OUT / f"{key}_assembly.mp4"
    p.open_movie(str(path), framerate=fps, quality=7)
    total, at = timeline(s, key)
    wins = zoom_windows(s, key, total)
    n = int(round(total * fps))
    ghosts = [it for it in items_l if it.ghost]
    g_op = s.scene.get("ghost_op", GHOST_OP)
    review = {int(round(tt * fps)): tt for tt in review_times}
    for i in range(n + 1):
        t = i / fps
        st, text, ph_name = at(t)
        mats = st["M"]
        for it in items_l + items_r:
            M = mats.get(it.group, np.eye(4))
            if it.rot:
                Rr = Rz(it.rot)
                M = Rr @ M @ Rz(-it.rot)
            if it.fn is not None:
                if it.rot:
                    R3 = Rz(it.rot)[:3, :3]
                    it.mesh.points[:] = it.fn(it.base @ R3, st) @ R3.T
                else:
                    it.mesh.points[:] = it.fn(it.base, st)
                it.mesh.Modified()
            it.actor.user_matrix = M
        cap.SetInput(text)
        phase.SetInput(ph_name)
        u = zoom_u(t, wins)
        for it in ghosts:
            fl = g_op if it.floor is None else it.floor
            it.actor.prop.opacity = it.op * (1 - u * (1 - fl))
            it.actor.SetVisibility(it.actor.prop.opacity > 0.01)
        loc_fill.prop.opacity = fill_op * (1 - 0.75 * u)
        rot = Raxis(cam_spec[2], -6 + 12 * t / total)[:3, :3]      # slow orbit about world vertical
        f_t = lerp(foc, loc_F, u)
        cam = p.renderers[0].camera
        cam.focal_point = tuple(f_t)
        d_t = dir0 + (dirc - dir0) * u
        cam.position = tuple(f_t + rot @ (d_t / np.linalg.norm(d_t) * (d0 + (d1 - d0) * u)))
        p.renderers[0].reset_camera_clipping_range()
        p.write_frame()
        if i in review:
            p.screenshot(str(OUT / f"_review_{key}_{review[i]:04.1f}.png"))
    p.close()
    print(f"[{key}] {path.name}: {n + 1} frames, {total:.1f} s (install + removal)")
    return path


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="*")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--review", default="", help="comma-separated times to dump PNGs")
    a = ap.parse_args()
    rt = [float(x) for x in a.review.split(",") if x]
    for k in [k.upper() for k in a.keys] or list(SETUPS):
        render_video(k, a.preview, rt)
