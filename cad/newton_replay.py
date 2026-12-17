"""Render the Newton contact-dynamics runs (sim/grasp) as video clips, with the real CAD geometry.

  wrench  <key>  : side by side, rev B (V-rib) and rev C (peg-lock) grasp of the same design under the same
                   corner load cycles (the case where rev B lets go first); load arrow, force, part rotation.
  insert  <key>  : rev C install with contact dynamics (large-offset case): carried by fingertip contact only on a
                   compliant wrist, petals steer, pins enter the bores, release, press the centre, seated.
Poses come from the simulation histories (grasp/results/*.npz); geometry from the CAD builders.
Usage: ../.venv/bin/python newton_replay.py wrench R1 [--res DIR] [--bare] ;  ... insert R2-RD
Output: out/sim/grasp/<kind>_<key>.mp4  (--bare: no text at all -> <kind>_<key>_bare.mp4, for slides)
"""
from __future__ import annotations

import argparse
import importlib
import json
import math
from pathlib import Path

import numpy as np
import pyvista as pv

from voxel_panels import wall
from voxel_panels.common import KEY_JAW
from voxel_panels.gripper import gripper_local, group_mats
from voxel_panels.render import to_poly
from voxel_panels.voxel import voxel_cell

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "sim" / "grasp" / "results"
OUT = ROOT / "out" / "sim" / "grasp"
C_VOX = "#8c8f94"
FPS = 30


def build(key: str):
    if key.startswith("R"):
        from voxel_panels.r2 import designs as D
        return D.build(key)
    pre = {"C": "voxel_panels.concepts", "B": "voxel_boxes.single", "M": "voxel_boxes.multi"}[key[0]]
    import build_all, build_boxes_single, build_boxes_multi
    mods = {"C": build_all.MODULES, "B": build_boxes_single.MODULES, "M": build_boxes_multi.MODULES}[key[0]]
    m = next(m for m in mods if m.split("_")[0][1:] == key[1:])
    return importlib.import_module(f"{pre}.{m}").build()


def quat_M(x, scale=1e3):
    p, (qx, qy, qz, qw) = np.asarray(x[:3]) * scale, x[3:7]
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
    M[:3, 3] = p
    return M


def T(p):
    M = np.eye(4)
    M[:3, 3] = p
    return M


def Rz(deg):
    a = math.radians(deg)
    M = np.eye(4)
    M[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return M


class Scene:
    def __init__(self, p):
        self.p, self.items = p, []

    def add(self, shape, color, group, opacity=1.0, edges=True):
        m = shape if isinstance(shape, pv.PolyData) else to_poly(shape)
        if m is None:
            return
        a = self.p.add_mesh(m, color=color, opacity=opacity, ambient=0.22, diffuse=0.85, specular=0.15)
        self.items.append((a, group))
        if edges:
            e = m.extract_feature_edges(feature_angle=35, boundary_edges=True, non_manifold_edges=False, manifold_edges=False)
            if e.n_points:
                self.items.append((self.p.add_mesh(e, color="#1a1a1a", line_width=1.0, opacity=0.45 * opacity), group))

    def gripper(self, prefix, body_op=1.0):
        for k, lst in gripper_local().items():
            for shp, col in lst:
                self.add(shp, col, prefix + k, opacity=body_op if k == "body" else 1.0, edges=False)

    def pose(self, mats):
        for a, g in self.items:
            if g in mats:
                a.user_matrix = mats[g]


def grip_mats(prefix, M, jaw):
    return {prefix + k: M @ G for k, G in group_mats(jaw).items()}


BARE = False                     # --bare: no text in the frame (captions live on the slide instead)


class _NoText:
    def SetInput(self, _):
        pass


def label(p, text, pos, size, color="#121212", bg=0.85):
    if BARE:
        return _NoText()
    a = p.add_text(text, position=pos, viewport=True, font_size=size, color=color)
    tp = a.GetTextProperty()
    tp.SetBackgroundColor(1, 1, 1)
    tp.SetBackgroundOpacity(bg)
    return a


# ------------------------------------------------------------------------------------------------- wrench
def load_level(t, t0, tc, fstep, ncyc):
    if t < t0:
        return 0.0
    k = int((t - t0) / tc)
    if k >= ncyc:
        return 0.0
    u = (t - t0) / tc - k
    a = (k + 1) * fstep
    return a * u / 0.3 if u < 0.3 else a if u < 0.55 else a * (0.85 - u) / 0.3 if u < 0.85 else 0.0


def find_world(path: Path, key: str, case: str | None):
    z = np.load(path, allow_pickle=True)
    meta = json.loads(str(z["meta"]))
    ws = [i for i, m in enumerate(meta) if m["key"] == key and (case is None or m["case"] == case)]
    return (z, meta, ws) if ws else (None, None, [])


def wrench(key: str, res: Path, case: str | None = None, grip: int = 100):
    summ = json.loads((res / "summary.json").read_text()) if (res / "summary.json").exists() else None
    files = {rev: sorted(res.glob(f"{rev}_{grip}_*.npz")) for rev in ("B", "C")}
    runs = {}
    for rev in ("B", "C"):
        for f in files[rev]:
            z, meta, ws = find_world(f, key, None)
            if ws:
                runs[rev] = (z, meta, ws)
                break
    if case is None and summ:                    # the case where rev B lets go first
        rows = [r for r in summ["rows"] if r["key"] == key and r["rev"] == "B" and r["grip_N"] == grip and r["F_slip_N"]]
        lost = [r for r in rows if r["F_lost_N"]]
        if lost:                                 # the case where rev B loses the part first, else first slip
            case = min(lost, key=lambda r: (r["F_lost_N"], r["F_slip_N"]))["case"]
        else:
            case = min(rows, key=lambda r: r["F_slip_N"])["case"] if rows else "corner0 +Z"
    case = case or "corner0 +Z"
    cases = json.loads((ROOT / "out" / "sim" / "grasp_cases.json").read_text())[key]
    c = build(key)
    g0 = cases["grasps"][0]
    c0, yaw0 = np.array(g0["center"]), g0["yaw"]
    F0 = Rz(-yaw0) @ T(-c0)                                       # face frame -> gripper-0 frame (mm)
    W, H = 1920, 1080
    p = pv.Plotter(shape=(1, 2), window_size=(W, H), off_screen=True, border=True, border_color="#d0d6da",
                   lighting="light_kit")
    scenes, info, arrows, texts = {}, {}, {}, {}
    for col, rev in enumerate(("B", "C")):
        z, meta, ws = runs[rev]
        w = next(i for i in ws if meta[i]["case"] == case)
        p.subplot(0, col)
        p.set_background("white")
        sc = Scene(p)
        for part in c.parts:
            sc.add(part.shape, part.color, "panel", opacity=0.6)
        for a in range(cases["arms"]):
            sc.gripper(f"g{a}", body_op=0.35)
        com_w = np.array(meta[w]["com"]) * 1e3
        info[rev] = dict(z=z, w=w, com=com_w, P=np.array(meta[w]["P"]) * 1e3, d=np.array(meta[w]["d"]))
        arrows[rev] = p.add_mesh(pv.Arrow((0, 0, 0), (1, 0, 0), tip_length=0.25, tip_radius=0.10, shaft_radius=0.04),
                                 color="#e3120b", lighting=False)
        lab = {"B": "Rev B grasp: flat pads + V-rib (friction-limited)", "C": "Rev C grasp: 2 × Ø4 pegs per fingertip (form-closed)"}[rev]
        label(p, lab, (0.02, 0.94), 14)
        texts[rev] = label(p, " ", (0.02, 0.86), 12, "#2e6f8e")
        scenes[rev] = sc
        lo, hi = np.array(cases["bbox_mm"][0]), np.array(cases["bbox_mm"][1])
        corners = np.array([[x, y, zz, 1] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for zz in (lo[2], hi[2])])
        cw = np.vstack([(F0 @ corners.T).T[:, :3], [[-70, -70, -20], [70, 70, 160]]])   # part + gripper
        lo_, hi_ = cw.min(0), cw.max(0)
        ctr = (lo_ + hi_) / 2
        rad = np.linalg.norm(hi_ - lo_) / 2
        dv = np.array([0.55, -1.0, 0.85]); dv /= np.linalg.norm(dv)
        p.camera_position = [tuple(ctr + 2.3 * rad * dv), tuple(ctr), (0, 0, 1)]
        p.camera.view_angle = 30.0
        p.reset_camera_clipping_range()
    p.link_views()
    p.enable_depth_peeling(number_of_peels=4)
    label(p, f"{key}: same corner load cycles on both grasps (Newton + MuJoCo-Warp contact dynamics, lunar g, grip 100 N)",
          (0.01, 0.015), 10, "#4b5560")
    z = info["C"]["z"]
    hq_n = min(info[r]["z"]["hq"].shape[0] for r in info)
    dtf, t0, tc, fstep, ncyc = (float(z["dt_frame"]), float(z["t0"]), float(z["tcyc"]), float(z["fstep"]), int(z["ncyc"]))
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"wrench_{key}{'_bare' if BARE else ''}.mp4"
    p.open_movie(str(path), framerate=FPS, quality=7)
    from_q = lambda q0, q1: math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(q0, q1))))))
    i0 = int(round(t0 / dtf)) - 1
    status = {r: "" for r in info}
    for f in range(hq_n):
        t = f * dtf
        F = load_level(t, t0, tc, fstep, ncyc)
        for rev, I in info.items():
            zz, w = I["z"], I["w"]
            X = quat_M(zz["hq"][f, w])
            Mp = X @ T(-I["com"]) @ F0
            mats = {"panel": Mp}
            hj = zz["hj"][f, w]
            for a in range(cases["arms"]):
                jaw = KEY_JAW + (hj[2 * a] + hj[2 * a + 1]) * 1e3
                if a == 0:
                    Mg = np.eye(4)
                else:
                    g = cases["grasps"][a]
                    Mg = F0 @ T(g["center"]) @ Rz(g["yaw"])
                mats.update(grip_mats(f"g{a}", Mg, jaw))
            scenes[rev].pose(mats)
            Pw = (X @ np.append(I["P"], 1.0))[:3]
            L = 60 + 1.6 * F
            d = I["d"] / np.linalg.norm(I["d"])
            A = np.eye(4)
            ax = d
            up = np.array([0, 0, 1.0]) if abs(ax[2]) < 0.9 else np.array([1.0, 0, 0])
            yv = np.cross(up, ax); yv /= np.linalg.norm(yv)
            zv = np.cross(ax, yv)
            A[:3, :3] = np.column_stack([ax * L, yv * L, zv * L])
            A[:3, 3] = Pw - ax * L                                  # the arrow pushes on the corner
            arrows[rev].user_matrix = A
            arrows[rev].SetVisibility(F > 0.5)
            rot = from_q(zz["hq"][i0, w, 3:7], zz["hq"][f, w, 3:7]) if f > i0 else 0.0
            if not status[rev] and rot > 20:
                status[rev] = f"  LOST at {F:.0f} N"
            texts[rev].SetInput(f" corner force {F:5.1f} N   part turned {rot:5.1f}°{status[rev]} ")
        p.write_frame()
    p.close()
    print("wrote", path, hq_n, "frames")
    return path


# ------------------------------------------------------------------------------------------------- insert
def insert(key: str, res: Path, case: str = "large offset", rev: str = "C"):
    z = np.load(res / f"insert_{rev}_{key}.npz", allow_pickle=True)
    meta = json.loads(str(z["meta"]))
    w = next(i for i, m in enumerate(meta) if m["case"] == case)
    c = build(key)
    from voxel_panels.r2 import frame as F
    rd = key.endswith("-RD")
    W, H = 1920, 1080
    p = pv.Plotter(window_size=(W, H), off_screen=True, lighting="light_kit")
    p.set_background("white")
    sc = Scene(p)
    for sld in voxel_cell().solids():
        sc.add(sld, C_VOX, "static")
    for shp, col in F.neighbour_skins(rd):
        sc.add(shp, col, "static", opacity=0.3, edges=False)
    for part in c.parts:
        sc.add(part.shape, part.color, "panel")
    sc.gripper("g", body_op=0.45)
    com = np.array(meta[w]["com"]) * 1e3
    label(p, f"{key} install with contact dynamics: carried only by fingertip contact (rev C peg-lock), compliant wrist, "
             f"start error {case}", (0.01, 0.95), 13)
    cap = label(p, " ", (0.01, 0.905), 12, "#2e6f8e")
    label(p, "Newton + MuJoCo-Warp · lunar g · wrist impedance 400 N/m lateral, 2500 N/m push, 150/15 N·m/rad tilt/yaw · "
             "push ≤ 40 N, press 30 N", (0.01, 0.015), 9, "#4b5560")
    p.camera_position = [(-260, -560, 760), (0, 0, 0), wall.UP]
    p.camera.zoom(1.05)
    p.enable_depth_peeling(number_of_peels=4)
    HQ, JQ = z["HQ"], z["JQ"]
    dtf = float(z["dt_frame"])
    t_rel = float(z["t_rel"])
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"insert_{key}{'_bare' if BARE else ''}.mp4"
    p.open_movie(str(path), framerate=FPS, quality=7)
    n = HQ.shape[0]
    for f in range(n):
        t = f * dtf
        X = quat_M(HQ[f, w, 0])
        Hm = quat_M(HQ[f, w, 1])
        jaw = KEY_JAW + (JQ[f, w, 6] + JQ[f, w, 7]) * 1e3
        mats = {"panel": X @ T(-com)}
        mats.update(grip_mats("g", Hm, jaw))
        sc.pose(mats)
        if t < t_rel:
            msg = "carry in: petals steer, pins enter the bores (grasp held by contact only)"
        elif t < t_rel + 0.8:
            msg = "release and retract"
        elif t < t_rel + 1.8:
            msg = "move over the panel centre, fingers closed"
        else:
            msg = "press the centre (30 N): the far side seats"
        from voxel_panels.voxel import BORES
        fz = [(X @ T(-com) @ np.array([bx, by, 0.0, 1.0]))[2] for bx, by in BORES]
        cap.SetInput(f" t = {t:4.2f} s   {msg}   feet above the bosses: " + " ".join(f"{v:4.1f}" for v in fz) + " mm ")
        p.write_frame()
    p.close()
    print("wrote", path, n, "frames")
    return path


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=["wrench", "insert"])
    ap.add_argument("keys", nargs="+")
    ap.add_argument("--res", default=str(RES))
    ap.add_argument("--case")
    ap.add_argument("--bare", action="store_true", help="no text in the frame")
    a = ap.parse_args()
    BARE = a.bare
    for k in a.keys:
        if a.kind == "wrench":
            wrench(k, Path(a.res), a.case)
        else:
            insert(k, Path(a.res), a.case or "large offset")
