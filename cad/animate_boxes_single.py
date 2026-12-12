"""Install + removal animations for the single-voxel box study (B-series), rendered with the
panel study's animate.render_video (same split view, captions and INSTALL/REMOVAL badge).
The wall convention applies (voxel_panels.wall: up = face +X, robot in front). Every box keeps
its interior as one clear payload bay: grasp features stand out from the front face, locks live
in the back layer and are driven by belts/cables/SMA wires routed outside the bay.
Usage:  ../.venv/bin/python animate_boxes_single.py [B1 ...] [--preview] [--review t1,t2]"""
from __future__ import annotations

import argparse
import importlib
import math
import subprocess

import numpy as np

import animate as A
from animate import Setup, T, Rz, Ry, ph, lerp, gripper_mats, std_release, dog_slide, T_APP0, T_APP1, T_SEAT
from voxel_panels import wall
from voxel_panels.common import HANDLE_JAW, TAB_GRIP_Z, handle_center_z
from voxel_boxes.single.common import DOUBLER_T
from voxel_panels.voxel import BORES, voxel_cell

START, START_YAW = np.array([60.0, -50.0, 120.0]), -8.0      # comes in from the front (+Z), a little high
_F = np.array([0.0, 0.0, 190.0])
_D = np.array(wall.EXPLODED) / np.linalg.norm(wall.EXPLODED)   # side-on, so the cantilever and the motion read
SCENE = dict(cam=[tuple(_F + 2600 * _D), tuple(_F), wall.UP], bounds=(-300, 300, -300, 300, -160, 660), zoom=1.0, ghost_op=0.1,
             plan_cam=[(0, 0, -900), (0, 0, 0), wall.UP])


def box_pose(t: float):
    if t <= T_APP1:
        u = ph(t, T_APP0, T_APP1)
        p, yaw = lerp(START, (0, 0, 30), u), START_YAW * (1 - u)
    else:
        p, yaw = lerp((0, 0, 30), (0, 0, 0), ph(t, T_APP1, T_SEAT)), 0.0
    return T(*p) @ Rz(yaw), float(p[2])


def mod(name):
    return importlib.import_module(f"voxel_boxes.single.{name}")


def _scene(m=None):
    if m is not None and hasattr(m, "solids"):                 # seam/corner boxes: only the voxels they engage
        from voxel_boxes.single.common import voxels_in_box_frame
        dx, dy = m.build().info["registration"]["dx"], m.build().info["registration"]["dy"]
        cols = (0, 1) if dy else (0,)
        return dict(SCENE, solids=voxels_in_box_frame(dx, dy, rows=(0, 1), cols=cols), context=[])
    return dict(SCENE, solids=voxel_cell().solids(), context=wall.context())


def sma_removal(hc, box_pose_fn=box_pose, extra=None):
    """Grasp the front handle, 1 s pulse (st['rel'] 0 -> 1), pull the box off and carry it away."""
    def rm_frame(u):
        down = 150 * (1 - ph(u, 0.0, 1.4))
        jaw = 72 + (HANDLE_JAW - 72) * ph(u, 1.4, 2.0)
        tau = T_SEAT - (T_SEAT - T_APP0) * ph(u, 3.6, 5.8)
        M_p, h = box_pose_fn(tau)
        M = {"panel": M_p}
        if extra:
            M.update(extra)
        M.update(gripper_mats("g1", T(0, 0, down) @ M_p @ T(0, 0, hc), jaw))
        return dict(M=M, h=h, rel=ph(u, 2.3, 3.1))
    return rm_frame


def sma_caps(what="the dogs retract", lift="Pull the box off (~0 N on the voxel)"):
    return [(0.0, "5 · Removal: grasp the front handle (fingertip contacts meet the pads)"),
            (2.2, f"6 · ~2 A for 1 s: the SMA wires shorten, {what}"),
            (3.5, f"7 · {lift}"),
            (5.8, "Removed: current off, dogs spring back, ready to reuse")]


# ---------------------------------------------------------------------------------------
def setup_b1() -> Setup:
    m = mod("b1_bore_cams")
    c19 = importlib.import_module("voxel_panels.concepts.c19_quarter_turn_cams")
    c = m.build()
    hc = handle_center_z(m.Z_HANDLE)
    tw0, tw1, t_rel = 5.0, 6.6, 7.0
    caps = [(0.0, "1 · Box carried by its front handle (cams open)"),
            (T_APP0, "1 · Approach the wall; the four cam pins self-locate"),
            (T_APP1, "2 · Seat the box (~5 N)"),
            (tw0, "3 · Twist A7 +90°: belt > corner tube > linkage throw the dogs"),
            (t_rel, "4 · Release and retract (twist back to remove)")]

    def frame(t):
        M_p, h = box_pose(t)
        th = c19.TWIST * ph(t, tw0, tw1)
        a0, a1 = math.radians(m.A_LINK), math.radians(m.A_LINK + th)
        M = {"panel": M_p, "hub": M_p @ Rz(th),
             "corner": M_p @ T(m.CX, m.CY, 0) @ Rz(th) @ T(-m.CX, -m.CY, 0),
             "link5": M_p @ T(c19.R_CRANK * (math.cos(a1) - math.cos(a0)), c19.R_CRANK * (math.sin(a1) - math.sin(a0)), 0)}
        for k in range(4):
            bx, by = BORES[k]
            M[f"cam{k}"] = M_p @ T(bx, by, 0) @ Rz(th) @ T(-bx, -by, 0)
            b0, b1 = math.radians(c19.A0[k]), math.radians(c19.A0[k] + th)
            M[f"rod{k}"] = M_p @ T(c19.R_CRANK * (math.cos(b1) - math.cos(b0)),
                                   c19.R_CRANK * (math.sin(b1) - math.sin(b0)), 0)
        M.update(std_release(t, M_p, hc, t_rel, yaw=th))
        return dict(M=M, h=h, u=th / c19.TWIST)

    def group(p):
        if p.name.startswith(("Rotating hub", "Rotating grasp handle", "Front pulley", "Hub pin (fifth")):
            return "hub"
        if p.name.startswith(("Corner torque tube", "Corner pulley")):
            return "corner"
        if p.name.startswith("Fifth link"):
            return "link5"
        if p.name.startswith("Cam shaft"):
            return f"cam{int(p.name.split()[-1]) - 1}"
        if p.name.startswith("Link rod"):
            return f"rod{int(p.name.split()[-1]) - 1}"
        return "panel"

    def deform(p):
        if p.name.startswith("Cam dogs"):
            return dog_slide(int(p.name.split()[-1]) - 1, lambda st: 3.0 * st["u"])
        return None
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 45),
                 label="Section through cam pin 1 (back layer)", accent=("Cam dogs", "Cam shaft"))
    A.REV["B1"] = [(tw1, "6 · Twist A7 −90°: the cams pull the dogs in"),
                   (T_SEAT + 0.05, "7 · Pull the box off (~0 N on the voxel)")]
    return Setup("B1", c.title, c.states["insert"], t_rel + 3.6, frame, right, group=group, deform=deform,
                 caps=caps, note="Front twist reaches the back layer by belt + corner tube", scene=_scene())


def setup_b2() -> Setup:
    m = mod("b2_squeeze_pins")
    c7 = importlib.import_module("voxel_panels.concepts.c7_squeeze_release")
    from voxel_boxes.single.common import BOX_TOP
    c = m.build()
    hc = TAB_GRIP_Z + m.DZ + DOUBLER_T               # rev B: tab unit on the 3 mm lid bracket
    t_rel = 5.0
    caps = [(0.0, "1 · The carrying grasp squeezes the front tabs: dogs retracted"),
            (T_APP0, "1 · Approach the wall; the pins self-locate in the bores"),
            (T_APP1, "2 · Seat the box (~0 N)"),
            (t_rel, "3 · Open the gripper: dogs spring out behind the boss ends"),
            (t_rel + 2.4, "4 · Installed: grasp the tabs again to unlock")]

    def frame(t):
        M_p, h = box_pose(t)
        jaw = 44 + 28 * ph(t, t_rel, t_rel + 0.8)
        off = min(max((jaw - 44) / 2, 0.0), c7.TRAVEL)
        lift = 150 * ph(t, t_rel + 1.0, t_rel + 2.4)
        M = {"panel": M_p, "latchR": M_p @ T(off), "latchL": M_p @ T(-off)}
        M.update(gripper_mats("g1", T(0, 0, lift) @ M_p @ T(0, 0, hc) @ A.arc_comp(jaw), jaw))
        return dict(M=M, h=h, off=off, u=off / c7.TRAVEL)

    def group(p):
        return {"Squeeze tab (R)": "latchR", "Squeeze tab (L)": "latchL"}.get(p.name, "panel")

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
            return dog_slide(int(p.name.split()[-1]) - 1, lambda st: 3.0 * st["u"])
        return None
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 40),
                 label="Section through a dog pin (box floor)", accent=("Pin dogs",))
    A.REV["B2"] = [(5.8, "6 · Squeeze the front tabs: the cable retracts the eight dogs"),
                   (T_SEAT + 0.05, "7 · Pull the box off (~0 N on the voxel)")]
    return Setup("B2", c.title, c.states["insert"], t_rel + 4.0, frame, right, group=group, deform=deform,
                 caps=caps, note="Tabs on the front; cable down a 6 mm wall channel", scene=_scene())


def _c20_profile():
    c15 = importlib.import_module("voxel_panels.concepts.c15_squeeze_bore_pins")
    c20 = importlib.import_module("voxel_panels.concepts.c20_sma_release")
    z0, z1 = c15.DOG_Z
    hi = c15.DOG_OUT[1]
    return np.array([z0, z0 + c20.BEVEL, z1]), np.array([hi - c20.BEVEL, hi, hi])


def setup_b3() -> Setup:
    m = mod("b3_sma_dogs")
    from voxel_boxes.single.common import BOX_TOP
    c = m.build()
    hc = handle_center_z(m.TOP + DOUBLER_T)          # rev B: key on the 3 mm lid bracket
    pz, pr = _c20_profile()

    def frame(t):
        M_p, h = box_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, rel=0.0)

    def deform(p):
        if not p.name.startswith("Bevelled dogs"):
            return None
        return dog_slide(int(p.name.split()[-1]) - 1,
                         lambda st: -max(A.deflection(st["h"], pz, pr, -10.0, 0.0, 10.0), 3.0 * st.get("rel", 0.0)))
    right = dict(kind="section", axis="X", focus=BORES[0], half=30, z=(-24, 40),
                 label="Section through a dog pin (box floor)", accent=("Bevelled dogs",))
    caps = A.PUSH_CAPS("the bores cam the bevelled dogs in", "Dogs spring out behind the boss ends",
                       "Installed (grasp + 1 s pulse to release)")
    caps[0] = (0.0, "1 · Box held by its front handle; D415 has the face pose")
    return Setup("B3", c.title, c.parts, 9.0, frame, right, deform=deform,
                 rm=dict(frame=sma_removal(hc), duration=6.4, caps=sma_caps()), caps=caps,
                 note="Push on; SMA wires in a wall channel release it", scene=_scene())


def setup_b4() -> Setup:
    m = mod("b4_hook_swing_cam")
    c7 = importlib.import_module("voxel_panels.concepts.c7_squeeze_release")
    from voxel_boxes.single.common import BOX_TOP
    c = m.build()
    hc = TAB_GRIP_Z + m.DZ + DOUBLER_T               # rev B: tab unit on the 3 mm lid bracket
    hx, hz = m.HINGE
    S, TL = m.SLIDE, m.TILT
    keys = [(0.0, (S + 60, -50, 110, TL)), (0.6, (S + 60, -50, 110, TL)), (2.6, (S, 0, 30, TL)),
            (3.6, (S, 0, 0, TL)), (3.8, (S, 0, 0, TL)), (4.6, (0, 0, 0, TL)), (4.8, (0, 0, 0, TL)),
            (6.0, (0, 0, 0, 0.0))]
    t_rel = 6.4
    caps = [(0.0, "1 · Squeeze-carry (top dogs in); approach tilted 6°, 9 mm high"),
            (2.6, "2 · Move in, drop 9 mm: hooks and hanger pin seat at the bottom"),
            (4.8, "3 · Swing the top in about the bottom edge; the top pin enters"),
            (t_rel, "4 · Open the gripper: the top dogs lock; retract")]

    def pose_at(t):
        for (t0, a), (t1, b) in zip(keys, keys[1:]):
            if t <= t1:
                return lerp(a, b, ph(t, t0, t1))
        return np.asarray(keys[-1][1], float)

    def frame(t):
        dx, dy, dz, tl = pose_at(t)
        M_p = T(dx, dy, dz) @ T(hx, 0, hz) @ Ry(-tl) @ T(-hx, 0, -hz)
        jaw = 44 + 28 * ph(t, t_rel, t_rel + 0.8)
        off = min(max((jaw - 44) / 2, 0.0), c7.TRAVEL)
        lift = 150 * ph(t, t_rel + 1.0, t_rel + 2.4)
        M = {"panel": M_p, "latchR": M_p @ T(off), "latchL": M_p @ T(-off)}
        M.update(gripper_mats("g1", T(0, 0, lift) @ M_p @ T(0, 0, hc) @ A.arc_comp(jaw), jaw))
        return dict(M=M, h=float(dz), off=off, u=off / c7.TRAVEL)

    def group(p):
        return {"Squeeze tab (R)": "latchR", "Squeeze tab (L)": "latchL"}.get(p.name, "panel")

    def deform(p):
        if p.name.startswith("Compression springs"):
            sgn = 1.0 if p.name.endswith("(R)") else -1.0

            def fs(P, st):
                k = (4.0 + st.get("off", 0.0)) / 4.0
                Q = P.copy()
                Q[:, 0] = sgn * (c7.BASE_HALF + (sgn * P[:, 0] - c7.BASE_HALF) * k)
                return Q
            return fs
        if p.name.startswith("Top pin dogs"):
            return dog_slide(0, lambda st: 3.0 * st["u"])
        return None
    right = dict(kind="section", axis="Y", focus=(0.0, 0.0), half=165, z=(-30, 150), col=0.45,
                 label="Vertical section: hooks + hanger, top dog pin",
                 accent=("Hanger pin", "Top pin dogs", "Top dog pin", "Bottom hook"))
    A.REV["B4"] = [(t_rel + 0.8, "6 · Squeeze the tabs: the top dogs retract"),
                   (6.0, "7 · Swing the top out 6° about the bottom edge"),
                   (4.6, "8 · Lift 9 mm off the hooks and the hanger pin"),
                   (3.6, "9 · Pull away from the wall")]
    return Setup("B4", c.title, c.states["insert"], t_rel + 3.6, frame, right, group=group, deform=deform,
                 caps=caps, note="Hang it like a cabinet; the grasp is the top lock", scene=_scene())


def setup_b5() -> Setup:
    m = mod("b5_adapter_coupling")
    from voxel_boxes.single.common import BOX_TOP
    c = m.build()
    hc = handle_center_z(m.TOP + DOUBLER_T)          # rev B: key on the 3 mm lid bracket
    pz, pr = np.array([9.5, 11.5, 12.5]), np.array([20.5, 22.5, 22.5])

    def frame(t):
        M_p, h = box_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, rel=0.0)

    def group(p):
        return "adapter" if p.name.startswith("Adapter:") else "panel"

    def deform(p):
        if not p.name.startswith("Spigot dogs"):
            return None

        def fn(P, st):
            d = max(A.deflection(st["h"], pz, pr, m.GROOVE[1], 20.0, 20.0), 3.1 * st.get("rel", 0.0))
            if d <= 0:
                return P
            Q = P.copy()
            Q[:, 1] -= np.sign(P[:, 1]) * d
            return Q
        return fn
    caps = [(0.0, "1 · Adapter already on the wall (pushed on once, C20)"),
            (T_APP0, "1 · Carry the box by its front handle; approach the adapter"),
            (T_APP1, "2 · Dock: dowels and spigot engage; the ring cams the dogs in"),
            (T_SEAT + 0.05, "3 · Click: the spigot dogs snap behind the ring lip"),
            (5.0, "4 · Release and retract")]
    right = dict(kind="section", axis="Y", focus=(66.0, 0.0), half=96, z=(-24, 70), col=0.45,
                 label="Vertical section: coupling, adapter dog pin (top)", accent=("Spigot dogs",))
    return Setup("B5", c.title, c.states["insert"], 9.0, frame, right, group=group, deform=deform,
                 rm=dict(frame=sma_removal(hc), duration=6.4,
                         caps=sma_caps("the spigot dogs retract", "Pull the box off; the adapter stays")),
                 caps=caps, note="Adapter once; boxes push on and pulse off", scene=_scene())


def setup_b6() -> Setup:
    m = mod("b6_seam_pins")
    from voxel_boxes.single.common import BOX_TOP
    c = m.build()
    hc = handle_center_z(m.TOP + DOUBLER_T)          # rev B: key on the 3 mm lid bracket
    pz, pr = _c20_profile()

    def frame(t):
        M_p, h = box_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, rel=0.0)

    def deform(p):
        if not p.name.startswith("Seam dogs"):
            return None

        def fn(P, st):
            d = max(A.deflection(st["h"], pz, pr, -10.0, 0.0, 10.0), 3.0 * st.get("rel", 0.0))
            if d <= 0:
                return P
            Q = P.copy()
            Q[:, 1] -= np.sign(P[:, 1]) * d
            return Q
        return fn
    right = dict(kind="section", axis="Y", focus=(0.0, 0.0), half=60, z=(-24, 40),
                 label="Vertical section through both seam pins", accent=("Seam dogs",))
    caps = A.PUSH_CAPS("both seam bores cam the dogs in", "Dogs click behind both seam bosses (2 voxels)",
                       "Installed across the seam (grasp + 1 s pulse to release)")
    caps[0] = (0.0, "1 · Seam-centred box: half a pitch up, over the joint of two voxels")
    return Setup("B6", c.title, c.parts, 9.0, frame, right, deform=deform,
                 rm=dict(frame=sma_removal(hc), duration=6.4, caps=sma_caps()), caps=caps,
                 note="One box ties two voxels together across their seam", scene=_scene(m))


def setup_b7() -> Setup:
    m = mod("b7_corner_dpins")
    from voxel_boxes.single.common import BOX_TOP
    c = m.build()
    hc = handle_center_z(m.TOP + DOUBLER_T)          # rev B: key on the 3 mm lid bracket
    pz, pr = np.array([m.DOG_Z[0], m.DOG_Z[0] + 2.0, m.DOG_Z[1]]), np.array([10.2, 12.2, 12.2])
    normals = {f"D-pin dog {i+1}": np.array([n[0], n[1], 0.0]) for i, (cc, n) in enumerate(m.DPINS)}

    def frame(t):
        M_p, h = box_pose(t)
        M = {"panel": M_p}
        M.update(std_release(t, M_p, hc, 5.0))
        return dict(M=M, h=h, rel=0.0)

    def deform(p):
        if p.name not in normals:
            return None
        n = normals[p.name]

        def fn(P, st):
            d = max(A.deflection(st["h"], pz, pr, -10.0, 0.0, 10.0), 2.6 * st.get("rel", 0.0))
            return P if d <= 0 else P - np.outer(np.full(len(P), d), n)
        return fn
    right = dict(kind="section", axis="Y", focus=(130.0, m.S), half=40, z=(-24, 30),
                 label="Section: D-pin in a shared boss", accent=("D-pin dog", "D-pin"))
    caps = A.PUSH_CAPS("four shared bores cam the D-pin dogs in", "Four dogs click behind four bosses (4 voxels)",
                       "Installed on a 4-voxel corner (grasp + 1 s pulse to release)")
    caps[0] = (0.0, "1 · Corner-centred box: half a pitch up and along, over four voxels")
    return Setup("B7", c.title, c.parts, 9.0, frame, right, deform=deform,
                 rm=dict(frame=sma_removal(hc), duration=6.4, caps=sma_caps()), caps=caps,
                 note="Pinwheel: one shared boss per voxel; ties four voxels together", scene=_scene(m))


SETUPS = {"B1": setup_b1, "B2": setup_b2, "B3": setup_b3, "B4": setup_b4, "B5": setup_b5, "B6": setup_b6,
          "B7": setup_b7}
A.SETUPS.update(SETUPS)


def poster(key: str, t: float):
    import imageio_ffmpeg
    v = A.OUT / f"{key}_assembly.mp4"
    (A.OUT / "posters").mkdir(parents=True, exist_ok=True)
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-ss", f"{t}", "-i", str(v),
                    "-frames:v", "1", "-q:v", "3", str(A.OUT / "posters" / f"{key}_poster.jpg")], check=True)


POSTER_T = {"B1": 7.4, "B2": 7.0, "B3": 6.5, "B4": 7.6, "B5": 6.0, "B6": 6.5, "B7": 6.5}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="*")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--review", default="")
    a = ap.parse_args()
    rt = [float(x) for x in a.review.split(",") if x]
    for k in [k.upper() for k in a.keys] or list(SETUPS):
        A.render_video(k, a.preview, rt)
        if not a.preview:
            poster(k, POSTER_T[k])
