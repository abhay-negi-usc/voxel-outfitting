"""Install + removal animations for the multi-voxel 2 x 3 boxes (3 voxels wide x 2 high) on the voxel wall.

Reuses animate.py's renderer: each Setup gets scene overrides (the six or nine voxels behind the box, a
wall camera with up = wall.UP) and is registered in animate.SETUPS; removal is a custom sequence
(Setup.rm) or reversed playback (animate.REV). Both arms carry (one handle over each column). The
payload bay is drawn as a pale green block, visible in the section close-ups.
Output: out/videos/M*_assembly.mp4 + posters.
Usage:  ../.venv/bin/python animate_boxes_multi.py [M1 ...] [--preview] [--review t1,t2]"""
from __future__ import annotations

import argparse
import math
import re
import subprocess

import numpy as np

import animate as A
from animate import Rz, T, gripper_mats, lerp, ph
from voxel_panels import wall
from voxel_panels.common import HANDLE_JAW, Part
from voxel_panels.voxel import BORES
from voxel_boxes.multi import common as cm

T_APP0, T_APP1, T_SEAT = A.T_APP0, A.T_APP1, A.T_SEAT
START = np.array([70.0, -70.0, 300.0])
FOC = np.array([cm.XC, 0.0, 150.0])
CAM_DIR = np.array([600.0, -1400.0, 1250.0])
DOG_THROW = cm.DOG_OUT[0] - cm.DOG_IN[0]


def scene(lay):
    return dict(solids=list(cm.vox_solids(None, lay)), cam=[tuple(FOC + 1.9 * CAM_DIR), tuple(FOC), wall.UP],
                bounds=(-190, 500, -500, 500, -120, 600), zoom=0.95, ghost_op=0.08)


def bay_part(c) -> Part:
    bay, _ = cm.payload_bay(c.bay_spec)
    return Part("Payload bay (clear volume)", bay, "-", "cots", cm.C_BAY)


def box_pose(t: float) -> tuple[np.ndarray, float]:
    if t <= T_APP1:
        u = ph(t, T_APP0, T_APP1)
        p, yaw = lerp(START, (0, 0, 40), u), -4.0 * (1 - u)
    else:
        p, yaw = lerp((0, 0, 40), (0, 0, 0), ph(t, T_APP1, T_SEAT)), 0.0
    return T(*p) @ T(cm.XC, 0, 0) @ Rz(yaw) @ T(-cm.XC, 0, 0), float(p[2])


def two_grippers(M_b, jaw, lift=0.0, dz=(0.0, 0.0), hz=None, down=0.0):
    hz = cm.handle_z() if hz is None else hz
    out = {}
    for name, (x, y), e in zip(("g1", "g2"), cm.HANDLES, dz):
        out.update(gripper_mats(name, T(0, 0, lift + down) @ M_b @ T(x, y, hz + e), jaw))
    return out


def release(t, t_rel):
    return HANDLE_JAW + (72 - HANDLE_JAW) * ph(t, t_rel, t_rel + 0.6), 150 * ph(t, t_rel + 0.6, t_rel + 2.0)


def vk(name: str):
    m = re.search(r"r(\d)c([+-]\d)-(\d)", name)
    return (int(m.group(1)), int(m.group(2))), int(m.group(3)) - 1


def dog_slide(v, k, lay, amount):
    bx, by = cm.bore(v, k, lay)
    a = math.atan2(BORES[k][1], BORES[k][0])
    rhat = np.array([math.cos(a), math.sin(a), 0.0])
    that = np.array([-math.sin(a), math.cos(a), 0.0])

    def fn(P, st):
        d = amount(st)
        if abs(d) < 1e-6:
            return P
        xl = (P[:, 0] - bx) * rhat[0] + (P[:, 1] - by) * rhat[1]
        return P + np.outer(np.sign(xl) * d, that)
    return fn


def push_profile():
    z0, z1 = cm.PUSH_Z0, cm.DOG_Z[1]
    lo, hi = cm.DOG_OUT
    b = min(hi - lo, z1 - z0 - 0.8)
    return np.array([z0, z0 + b, z1]), np.array([hi - b, hi, hi])


PZ, PR = push_profile()


def push_dog_deform(lay, name="Push-in dogs"):
    def deform(p):
        if not p.name.startswith(name):
            return None
        v, k = vk(p.name)
        return dog_slide(v, k, lay, lambda st: -max(A.deflection(st["h"], PZ, PR, -10.0, 0.0, 10.0),
                                                    DOG_THROW * st.get("rel", 0.0)))
    return deform


def right(label, focus, accent, axis="Y", half=32, z=(-26, 44)):
    return dict(kind="section", axis=axis, focus=focus, half=half, z=z, col=0.42, label=label, accent=accent)


def lift_off_frame(hz=None, dz=(0.0, 0.0), extra=None, pulse=(2.3, 3.1), lift=(3.6, 5.8)):
    """Removal: both arms come back and grasp, a release happens, the box is pulled off and carried away."""
    def rm_frame(u):
        down = 150 * (1 - ph(u, 0.0, 1.4))
        jaw = 72 + (HANDLE_JAW - 72) * ph(u, 1.4, 2.0)
        rel = ph(u, *pulse)
        tau = T_SEAT - (T_SEAT - T_APP0) * ph(u, *lift)
        M_b, h = box_pose(tau)
        M = {"panel": M_b, "adapter": np.eye(4)}
        if extra:
            M.update(extra(M_b, rel))
        M.update(two_grippers(M_b, jaw, dz=dz, hz=hz, down=down))
        return dict(M=M, h=h, rel=rel)
    return rm_frame


# ---------------------------------------------------------------------------------------
def setup_sma(key, modname, note, rlabel):
    """M1 / M3: push-in dogs, SMA release through the grasp."""
    m = __import__(f"voxel_boxes.multi.{modname}", fromlist=["build"])
    c = m.build()
    lay = cm.DEFAULT
    t_rel = 5.2
    caps = [(0.0, "1 · Both arms carry the box (one handle over each outer column)"),
            (T_APP0, "1 · Approach the wall; the D415 reads the three lid tags"),
            (T_APP1, "2 · Push: the datum pins find the bottom-centre voxel, every dog cams in"),
            (T_SEAT + 0.05, "3 · 22 clicks: dogs behind the boss ends; payload bay untouched"),
            (t_rel, "4 · Release and retract")]

    def frame(t):
        M_b, h = box_pose(t)
        jaw, lift = release(t, t_rel)
        M = {"panel": M_b}
        M.update(two_grippers(M_b, jaw, lift=lift))
        return dict(M=M, h=h, rel=0.0)
    rm = dict(frame=lift_off_frame(), duration=6.4,
              caps=[(0.0, "5 · Removal: both arms grasp (fingertip contacts meet the pads)"),
                    (2.2, "6 · ~2 A for 1 s: the SMA actuators pull every dog in"),
                    (3.5, "7 · Lift off the wall (~0 N on the voxels)"),
                    (5.8, "Removed: current off, dogs spring back, ready to reuse")])
    return A.Setup(key, c.title, c.parts + [bay_part(c)], t_rel + 3.4, frame,
                   right(rlabel, cm.bore((1, 2), 1), ("Push-in dogs",)), deform=push_dog_deform(lay),
                   grippers=("g1", "g2"), caps=caps, rm=rm, scene=scene(lay), note=note), t_rel - 0.3


def setup_m1():
    return setup_sma("M1", "m1_backplate_modules", "Six identical back-plate modules; payload bay clear",
                     "Vertical section: floating dog pin, top-right voxel")


def setup_m3():
    return setup_sma("M3", "m3_kinematic_sma", "Ball + vee in one voxel, compliant pads elsewhere",
                     "Vertical section: floating dog pin, top-right voxel")


def setup_pull(key, modname, lay, note, rlabel, focus, axis="Y", half=32, z=(-26, 44), hook=False):
    """M2 / M6: push-in dogs, one pull on the +Y handle (Bowden cable in a wall channel) releases."""
    m = __import__(f"voxel_boxes.multi.{modname}", fromlist=["build"])
    c = m.build()
    t_rel = 5.2
    lift_mm = getattr(m, "LIFT", 2.5)
    caps = [(0.0, "1 · Both arms carry the box (+Y handle on the release plunger)"),
            (T_APP0, "1 · Approach the wall; the D415 reads the three lid tags"),
            (T_APP1, "2 · Push: the datum pins locate it, dogs cam in" + (", the hook toe cams up" if hook else "")),
            (T_SEAT + 0.05, "3 · Click: " + ("hook behind the bottom boss, " if hook else "") + "dogs locked"),
            (t_rel, "4 · Release: the box hangs on its datum boss")]

    def hook_off(h, rel):
        return lift_mm if (rel > 0 or 0.0 < h < 14.0) else 0.0

    def frame(t):
        M_b, h = box_pose(t)
        jaw, lift = release(t, t_rel)
        M = {"panel": M_b, "h2": M_b, "hook": M_b @ T(hook_off(h, 0.0), 0, 0)}
        M.update(two_grippers(M_b, jaw, lift=lift))
        return dict(M=M, h=h, rel=0.0)

    def extra(M_b, rel):
        return {"h2": M_b @ T(0, 0, 4.0 * rel), "hook": M_b @ T(lift_mm * rel, 0, 0)}
    rm_frame = lift_off_frame(extra=extra, pulse=(2.2, 3.0), lift=(3.4, 5.6))

    def rm_wrapped(u):
        st = rm_frame(u)
        for k in [k for k in st["M"] if k.startswith("g2")]:
            st["M"][k] = st["M"][k] @ T(0, 0, 4.0 * st["rel"])
        return st

    def group(p):
        if p.name.startswith("Grasp handle 2"):
            return "h2"
        if p.name.startswith("Sprung saddle hook"):
            return "hook"
        return "panel"
    rm = dict(frame=rm_wrapped, duration=6.2,
              caps=[(0.0, "5 · Removal: both arms return and grasp the handles"),
                    (2.2, "6 · Pull the +Y handle (>150 N): one cable retracts " + ("the hook and " if hook else "") + "all dogs"),
                    (3.4, "7 · Pull straight off the wall (~0 N on the voxels)"),
                    (5.6, "Removed: release the handle, dogs spring back, ready to reuse")])
    title = {"M6": "M6 · Seam-registered box"}.get(key, c.title)
    return A.Setup(key, title, c.parts + [bay_part(c)], t_rel + 3.4, frame,
                   right(rlabel, focus, ("Push-in dogs", "Sprung saddle hook", "Seam clamp"), axis=axis, half=half, z=z),
                   group=group, deform=push_dog_deform(lay), grippers=("g1", "g2"), caps=caps, rm=rm, scene=scene(lay),
                   note=note), t_rel - 0.3


def setup_m2():
    bx, by = cm.bore(cm.DATUM_V, 2)
    return setup_pull("M2", "m2_hang_on", cm.DEFAULT, "Weight hangs on the bottom-centre boss; everything else floats",
                      "Section: sprung saddle hook (datum boss)", (bx + 6.0, by), half=24, z=(-24, 26), hook=True)


def setup_m6():
    P = cm.P
    return setup_pull("M6", "m6_seam_clamps", cm.SEAM, "Half a pitch up: clamps across both horizontal seams",
                      "Section: seam clamp, lower seam", (0.0, P), half=40,
                      z=(-26, 30))


def setup_m4():
    from voxel_boxes.multi import m4_adapter_couplings as m
    c = m.build()
    t_rel = 5.2
    throw = 18.4 - 15.6
    caps = [(0.0, "0 · Adapter panels (C20) already on all six faces; both arms carry the box"),
            (T_APP0, "1 · Approach: one coupling stud over each receptacle"),
            (T_APP1, "2 · Push: the keyed datum stud enters the bottom-centre receptacle, the others float"),
            (T_SEAT + 0.05, "3 · Six clicks: spring balls snap into the stud grooves"),
            (t_rel, "4 · Release and retract (adapters stay on the wall)")]

    def frame(t):
        M_b, h = box_pose(t)
        jaw, lift = release(t, t_rel)
        M = {"panel": M_b, "adapter": np.eye(4)}
        M.update(two_grippers(M_b, jaw, lift=lift))
        return dict(M=M, h=h, rel=0.0)

    def group(p):
        return "adapter" if p.name.startswith("Adapter") else "panel"

    def deform(p):
        if "coupling balls" not in p.name:
            return None
        v = re.search(r"r(\d)c([+-]\d)", p.name)
        v = (int(v.group(1)), int(v.group(2)))
        x0, y0 = cm.centre(v)

        def fn(P, st):
            out = st.get("rel", 0.0) or (1.0 if 0.0 < st["h"] < 22.0 else 0.0)
            if out <= 0:
                return P
            d = P[:, :2] - (x0, y0)
            n = d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-6)
            Q = P.copy()
            Q[:, :2] += n * throw * out
            return Q
        return fn
    rm = dict(frame=lift_off_frame(), duration=6.4,
              caps=[(0.0, "5 · Removal: both arms grasp (contacts → pogo pins → adapter SMAs)"),
                    (2.2, "6 · 1 s pulse: every adapter opens its ball sleeve"),
                    (3.5, "7 · Lift the box off; the adapters stay on the wall"),
                    (5.8, "Removed: box ready to reuse")])
    return A.Setup("M4", "M4 · Adapters + self-latching couplings", c.parts + [bay_part(c)], t_rel + 3.4, frame,
                   right("Vertical section: floating coupling, top-right voxel", cm.centre((1, 2)),
                         ("Adapter r2c+1: coupling balls", "Coupling stud"), half=60, z=(-24, 64)),
                   group=group, deform=deform, grippers=("g1", "g2"), caps=caps, rm=rm, scene=scene(cm.DEFAULT),
                   note="Two-stage: adapters on every face, one keyed coupling, five floating"), t_rel - 0.3


def setup_m5():
    from voxel_boxes.multi import m5_two_arm_squeeze as m
    from voxel_panels.concepts import c7_squeeze_release as c7
    c = m.build()
    lay = cm.DEFAULT
    from voxel_panels.common import TAB_GRIP_Z, Z_SHEET_TOP
    hz = cm.Z_TOP - Z_SHEET_TOP + TAB_GRIP_Z
    t_rel = 5.0
    caps = [(0.0, "1 · Both arms squeeze their lid tabs: all dogs retract (~10 kg per arm)"),
            (T_APP0, "1 · Approach the wall; the D415 reads the three lid tags"),
            (T_APP1, "2 · Seat: round + diamond pins in the bottom-centre voxel locate it"),
            (t_rel, "3 · Both grippers open: springs drive 22 dogs behind the bosses"),
            (t_rel + 2.4, "Installed: grasp again to unlock, then lift")]

    def frame(t):
        M_b, h = box_pose(t)
        jaw = 44 + 28 * ph(t, t_rel, t_rel + 0.8)
        off = min(max((jaw - 44) / 2, 0.0), c7.TRAVEL)
        lift = 150 * ph(t, t_rel + 1.0, t_rel + 2.4)
        M = {"panel": M_b, "latchR": M_b, "latchL": M_b}
        for (x, y), nm in zip(cm.HANDLES, ("-Y", "+Y")):
            M[f"R{nm}"] = M_b @ T(off, 0, 0)
            M[f"L{nm}"] = M_b @ T(-off, 0, 0)
        for name, (x, y) in zip(("g1", "g2"), cm.HANDLES):
            M.update(gripper_mats(name, T(0, 0, lift) @ M_b @ T(x, y, hz) @ A.arc_comp(jaw), jaw))
        return dict(M=M, h=h, u=off / c7.TRAVEL)

    def group(p):
        m_ = re.search(r"\((R|L)\) \[([+-]Y) handle\]", p.name)
        if m_ and p.name.startswith(("Squeeze tab", "Compression springs")):
            return f"{m_.group(1)}{m_.group(2)}"
        return "panel"

    def deform(p):
        if not p.name.startswith("Spring dogs"):
            return None
        v, k = vk(p.name)
        return dog_slide(v, k, lay, lambda st: DOG_THROW * st["u"])
    A.REV["M5"] = [(t_rel + 0.8, "6 · Both arms close on their tabs: cables retract all 22 dogs"),
                   (T_SEAT + 0.05, "7 · Lift off the wall (~0 N on the voxels)")]
    return A.Setup("M5", c.title, c.states["insert"] + [bay_part(c)], t_rel + 4.0, frame,
                   right("Vertical section: floating dog pin, top-right voxel", cm.bore((1, 2), 1), ("Spring dogs",)),
                   group=group, deform=deform, grippers=("g1", "g2"), caps=caps, scene=scene(lay),
                   note="Grasp-only program for both arms; payload bay clear"), t_rel - 0.3


SETUPS = {"M1": setup_m1, "M2": setup_m2, "M3": setup_m3, "M4": setup_m4, "M5": setup_m5, "M6": setup_m6}


def poster(key: str, t: float):
    import imageio_ffmpeg
    v = A.OUT / f"{key}_assembly.mp4"
    (A.OUT / "posters").mkdir(parents=True, exist_ok=True)
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-ss", f"{t:.2f}", "-i", str(v),
                    "-frames:v", "1", "-q:v", "3", str(A.OUT / "posters" / f"{key}_poster.jpg")], check=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="*")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--review", default="")
    a = ap.parse_args()
    rt = [float(x) for x in a.review.split(",") if x]
    for key in [k.upper() for k in a.keys] or list(SETUPS):
        built = {}

        def make(key=key):
            s, tp = SETUPS[key]()
            built["tp"] = tp
            return s
        A.SETUPS[key] = make
        A.render_video(key, a.preview, rt)
        if not a.preview:
            poster(key, built["tp"])
