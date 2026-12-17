"""Finish the lunar top-5 demo videos: the design name is the only text in the scene, and while the mechanism
actuates a labelled cutaway inset shows how it works (an X-ray view of the panel with the skin made transparent,
and a section through a bore pin), driven frame by frame by the mechanism state the Newton run logged.

    cd sim && .venv/bin/python -m lunar.run top5:R1 --clean      # -> out/sim/top5_R1_raw.mp4 + top5_R1_mech.json
    cd cad && ../.venv/bin/python lunar_mech_overlay.py R1         # -> out/sim/top5_R1.mp4 (+ poster jpg)
    ../.venv/bin/python lunar_mech_overlay.py R1 --still 0,0.5,1   # inset PNGs only, at these lock fractions
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import pyvista as pv
from PIL import Image, ImageDraw, ImageFilter, ImageFont

import animate as A
import animate_round2 as R2
from animate import C_MECH, C_VOX, T, Rz, add
from voxel_panels.r2 import designs as D
from voxel_panels.r2 import frame as F
from voxel_panels.render import cut
from voxel_panels.voxel import BORES, voxel_cell

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "out" / "sim"
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
INK, MUTED, RULE, CARD = (29, 35, 41), (96, 106, 116), (201, 209, 216), (246, 248, 250)
RED, AMBER, GREEN = (227, 18, 11), (240, 162, 2), (30, 140, 70)
C_INPUT = "#f47230"                 # the part the robot moves (key / tabs): orange; the mechanism it drives: red

# inset geometry at 1080p (scaled with the frame height)
IW, IH = 1040, 660
HEAD, FOOT = 58, 54
PANE_SPLIT = 0.58                   # left pane (X-ray) share of the width
FADE = 0.45                         # inset fade in/out [s]
PRE, POST = 1.6, 2.4                # inset shown this long before / after the mechanism moves [s]


# ------------------------------------------------------------------ per-design description
def _r1(rd):
    keys = [("Corner drive key\n(arm 2 turns it 90°)", "Corner drive key", None),
            ("Drive rod\nto the hub", "Drive rod", None), ("Hold key\n(arm 1)", "Corner hold key", None)] if rd else \
           [("Hub key\n(wrist turns it 90°)", "Rotating grasp key", None)]
    return dict(
        progress=lambda f: abs(f.get("drvA" if rd else "rotor", {}).get("deg", 0.0)) / D.TWIST,
        labels=keys + [("Hub crank disc", "Hub (crank", None), ("Link rod", "Link rod", 3),
                       ("Cam shaft", "Cam shaft + crank", 0), ("Cam dog", "Cam dogs", 1),
                       ("Voxel boss", "@voxel", None)],
        input=("Rotating grasp key", "Corner drive key", "Corner drive shaft"),
        mech=("Cam dogs", "Cam shaft", "Link rod", "Hub (crank", "Drive rod"),
        status=("Cams open", "Cams turning", "Locked: dogs behind the boss ends"),
        how=("Arm 2 turns the corner key 90°: the drive rod turns the hub, the link rods turn all four cam shafts, "
             "and each cam slides its dog out behind the voxel boss." if rd else
             "The wrist turns the hub key 90°: the link rods turn all four cam shafts, and each cam slides its dog "
             "out behind the voxel boss."))


def _r2rd():
    serve = {0: "drvA", 1: "drvA", 2: "drvB", 3: "drvB"}
    return dict(
        progress=lambda f: tuple(abs(f.get(b, {}).get("deg", 0.0)) / D.TWIST for b in ("drvA", "drvB")),
        serve=serve,
        labels=[("Corner key A\n(arm 2, 90°)", "Corner drive key A", None), ("Corner key B\n(arm 2, 90°)", "Corner drive key B", None),
                ("Hold key\n(arm 1)", "Corner hold key", None), ("Drive link", "Drive link", 0),
                ("Cam shaft", "Cam shaft + crank", 0), ("Cam dog", "Cam dogs", 1), ("Voxel boss", "@voxel", None)],
        input=("Corner drive key", "Corner drive A", "Corner drive B"),
        mech=("Cam dogs", "Cam shaft", "Drive link"),
        status=("Cams open", "Cams turning", "Locked: dogs behind the boss ends"),
        how="Arm 2 turns corner key A, then key B, 90° each; each key's links turn two cam shafts, and each cam "
            "slides its dog out behind the voxel boss.")


def _r3(rd):
    return dict(
        progress=lambda f: f.get("tabR", {}).get("mm", 0.0) / D.TAB_TRAVEL,
        labels=[("Squeeze tab\n(held in by the grasp)", "Squeeze tab (R)", None), ("Tab spring", "Tab springs", None),
                ("Bowden cable\n+ yoke", "Bowden cables + yoke", None), ("Pin dog", "Pin dogs", 1),
                ("Bore pin", "Bore pin (round datum)", None), ("Voxel boss", "@voxel", None)],
        input=("Squeeze tab",),
        mech=("Pin dogs", "Bowden", "Tab springs"),
        status=("Grasp squeezes the tabs: dogs in", "Gripper opening: dogs moving out", "Locked: dogs behind the boss ends"),
        how="While the fingers squeeze the tabs, the cables hold all eight dogs inside the pins. As the gripper opens, "
            "the springs push the tabs out and the cables let the dogs slide out behind the voxel bosses.")


def _m1():
    return dict(
        push=True,                                         # state = push depth h [mm] above the seat (logged pose)
        progress=lambda f: f.get("h_mm", 999.0),
        frac=lambda h: float(np.clip(1.0 - h / 30.0, 0.0, 1.0)),
        active=lambda f: f.get("h_mm", 999.0) < 30.0,
        labels=[("Grasp handle\n(one per arm)", "Grasp handle 1", None),
                ("Back-plate module\n(one per voxel)", "Module frame r0c+2", None),
                ("Push-in dog pin\n(22, sprung)", "Push-in dogs r1c+2", None),
                ("SMA actuator\n(removal only)", "SMA actuator (flat) r1c+0", None),
                ("Datum foot", "Datum foot (round)", None), ("Voxel boss", "@voxel", None)],
        sec_labels=[("Voxel boss", "@voxel", None), ("Push-in dog", "Push-in dogs r1c+2", None),
                    ("Floating pin", "Dog pin (floating) r1c+2", None)],
        input=("Grasp handle",),
        mech=("Push-in dogs", "Dog pin", "Float cartridge", "SMA actuator", "Bowden yoke"),
        hide=("Payload bay", "Fiducial", "Gold contact"),
        ghost={("Box body",): 0.05, ("Bay floor", "Lid ", "Wall channel", "Wire loom"): 0.10,
               ("Base plate",): 0.22, ("Module frame", "Override", "Standoff"): 0.35},
        xray=(-170.0, 480.0, -480.0, 480.0, -40.0, 60.0), xray_cam=(-0.45, -0.45, 0.75), xray_zoom=1.0,
        xray_sub="X-ray view: box shell transparent", sec_sub="Section through a dog pin",
        bbox_m=((-0.151, -0.459), (0.459, 0.459)),
        status=("Pushing on: the datum feet find the bottom-centre voxel", "Dogs camming in on the bosses",
                "Seated: 22 dogs behind the boss ends"),
        how="Both arms push the box straight on: the datum feet locate it, every dog pin's dogs cam in on the boss "
            "bores and spring out behind the boss ends. The SMA actuators only pull them in again for removal.")


SPECS = {"R1": _r1(False), "R1-RD": _r1(True), "R2-RD": _r2rd(), "R3": _r3(False), "R3-RD": _r3(True), "M1": _m1()}
R_DEFAULTS = dict(frac=None, active=lambda f: True, hide=("Fiducial",),
                  ghost={("Skin",): 0.08, ("Back frame", "Standoff", "Alignment petal", "Hub bearing", "Guide rails"): 0.16},
                  xray=(-175.0, 175.0, -175.0, 175.0, -50.0, 25.0), xray_cam=(-0.5, -0.65, 0.65), xray_zoom=1.30,
                  bbox_m=((-0.155, -0.155), (0.155, 0.155)),
                  xray_sub="X-ray view: skin and frame transparent", sec_sub="Section through a bore pin")
for _k, _v in SPECS.items():
    for _a, _b in R_DEFAULTS.items():
        _v.setdefault(_a, _b)
    if _v["frac"] is None:
        _v["frac"] = lambda p: float(np.mean(p)) if isinstance(p, tuple) else float(p)
    _v.setdefault("sec_labels", [("Voxel boss", "@voxel", None)]
                  + [(t, pf, i) for t, pf, i in _v["labels"] if pf.startswith(("Cam dogs", "Pin dogs"))]
                  + [("Bore pin", "Bore pin", None)])


def bench_setup(key):
    if key.startswith("M"):
        import animate_boxes_multi as BM
        s = BM.SETUPS[key]()
        return s[0] if isinstance(s, tuple) else s
    return A.SETUPS[key]()


def scalar(p) -> float:
    return float(np.mean(p)) if isinstance(p, tuple) else float(p)


def state(key: str, p):
    """Mechanism mats (panel frame) + deform state for lock progress p (R2-RD: (keyA, keyB); M1: push depth mm)."""
    M = {"panel": np.eye(4)}
    if key == "M1":
        h = float(np.clip(p, 0.0, 30.0))
        M["panel"] = T(0, 0, h)
        return dict(M=M, h=h, rel=0.0)
    if key in ("R1", "R1-RD"):
        u = float(np.clip(p, 0, 1))
        th = D.TWIST * u
        M["hub"] = Rz(th)
        for k in range(4):
            M[f"cam{k}"] = R2.about(*BORES[k], th)
            M[f"rod{k}"] = R2.crank_shift(D.A0[k], th, D.R_CRANK)
        if key == "R1-RD":
            dx, dy = F.corner_xy(0, F.DRIVE_POCKET_S)
            M["drv"] = R2.about(dx, dy, th)
            M["drod"] = R2.crank_shift(90.0, th, D.R_DRV)
        return dict(M=M, h=0.0, u=u)
    if key == "R2-RD":
        uA, uB = (float(np.clip(x, 0, 1)) for x in p)
        prog = {"drvA": uA, "drvB": uB}
        us = [prog[SPECS[key]["serve"][k]] for k in range(4)]
        for k in range(4):
            M[f"cam{k}"] = R2.about(*BORES[k], D.TWIST * us[k])
            M[f"lnk{k}"] = R2.crank_shift(D.PH2[k], D.TWIST * us[k], D.R_DRV)
        M["drvA"] = R2.about(*F.corner_xy(0, F.DRIVE_POCKET_S), D.TWIST * uA)
        M["drvB"] = R2.about(*F.corner_xy(2, F.DRIVE_POCKET_S), D.TWIST * uB)
        return dict(M=M, h=0.0, us=us)
    off = float(np.clip(p, 0, 1)) * D.TAB_TRAVEL                    # R3 / R3-RD
    yaw = F.corner_yaw(0) if key == "R3-RD" else 0.0
    ux, uy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    M["tabR"], M["tabL"] = T(off * ux, off * uy, 0), T(-off * ux, -off * uy, 0)
    return dict(M=M, h=0.0, dog=3.0 * off / D.TAB_TRAVEL)


# ------------------------------------------------------------------ inset renderer
class Inset:
    def __init__(self, key: str, scale: float = 1.0, bare: bool = False):
        """bare: render only the two 3D panes (no header, callouts, status or footer) -> frame() returns them."""
        self.key, self.sp = key, SPECS[key]
        self.s, self.bare = scale, bare
        self.W, self.H = int(IW * scale), int(IH * scale)
        self.pw, self.ph = self.W, self.H - int((HEAD + FOOT) * scale)
        s = bench_setup(key)
        self.setup = s
        sp = self.sp
        p = pv.Plotter(shape=(1, 2), window_size=(self.pw, self.ph), off_screen=True, border=False,
                       col_weights=[PANE_SPLIT, 1 - PANE_SPLIT], lighting="light_kit")
        self.p = p
        self.items_l, self.items_r = [], []
        is_in = lambda n: n.startswith(self.sp["input"])
        is_mech = lambda n: n.startswith(self.sp["mech"])
        xb = sp["xray"]
        vox = s.scene.get("solids") or voxel_cell().solids()
        self.focus = tuple(s.right["focus"])
        # ---- left: X-ray view from the robot side, the skin and frame see-through
        p.subplot(0, 0)
        p.set_background("white")
        self.vox_l = []
        for sld in vox:
            cs = cut(sld, (((xb[0] + xb[1]) / 2, (xb[2] + xb[3]) / 2, -32), (xb[1] - xb[0], xb[3] - xb[2], 64)))
            if cs is not None:
                n0 = len(self.items_l)
                add(p, self.items_l, cs, C_VOX, "static", opacity=0.55)
                self.vox_l += self.items_l[n0:]
        self.named_l = {}
        for part in s.parts:
            n = part.name
            if n.startswith(sp["hide"]):
                continue
            col, op = part.color, 0.45
            if is_in(n):
                col, op = C_INPUT, 1.0
            elif is_mech(n):
                col, op = C_MECH, 1.0
            else:
                for pre, o in sp["ghost"].items():
                    if n.startswith(pre):
                        op = o
            n0 = len(self.items_l)
            add(p, self.items_l, part.shape, col, s.group(part), s.deform(part), opacity=op, edges=op > 0.3)
            self.named_l[n] = self.items_l[n0] if len(self.items_l) > n0 else None
        p.enable_depth_peeling(number_of_peels=8)
        fc = np.array([(xb[0] + xb[1]) / 2, (xb[2] + xb[3]) / 2, (xb[4] + xb[5]) / 2])
        p.camera_position = [tuple(fc + 1000 * np.array(sp["xray_cam"])), tuple(fc), (1.0, 0.0, 0.0)]
        p.reset_camera(bounds=xb)
        p.camera.zoom(sp["xray_zoom"])
        self.cam_l = (np.array(p.camera.position), np.array(p.camera.focal_point), np.array(p.camera.up))
        # ---- right: section A-A through bore pin 1 (as in the bench close-up)
        p.subplot(0, 1)
        p.set_background("white")
        r = dict(s.right)
        x0, y0 = r["focus"]
        if r["axis"] == "X":
            box = ((x0 - 20, y0, 40), (40, 2 * r["half"], 260))
            self.sec_bounds = (x0 - 1, x0, y0 - r["half"], y0 + r["half"], *r["z"])
            view = np.array([800.0, 0, 0])
        else:
            box = ((x0, y0 - 20, 40), (2 * r["half"], 40, 260))
            self.sec_bounds = (x0 - r["half"], x0 + r["half"], y0 - 1, y0, *r["z"])
            view = np.array([0, 800.0, 0])
        self.vox_r, self.named_r = [], {}
        for sld in vox:
            cs = cut(sld, box)
            if cs is not None:
                n0 = len(self.items_r)
                add(p, self.items_r, cs, C_VOX, "static")
                self.vox_r += self.items_r[n0:]
        for part in s.parts:
            if part.name.startswith(sp["hide"]):
                continue
            cs = cut(part.shape, box)
            if cs is None:
                continue
            n = part.name
            col = C_INPUT if is_in(n) else C_MECH if is_mech(n) else part.color
            n0 = len(self.items_r)
            add(p, self.items_r, cs, col, s.group(part), s.deform(part))
            self.named_r[n] = self.items_r[n0] if len(self.items_r) > n0 else None
        b = self.sec_bounds
        c = [(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2]
        p.camera_position = [tuple(np.array(c) + view), tuple(c), A.wall.section_up(r["axis"])]
        p.enable_parallel_projection()
        p.reset_camera(bounds=b)
        p.camera.zoom(1.25)
        sh = np.array([0.0, 0.0, 0.0 if bare else 0.16 * (b[5] - b[4])])   # leave room for callouts on the right
        p.camera.focal_point = tuple(np.array(p.camera.focal_point) + sh)
        p.camera.position = tuple(np.array(p.camera.position) + sh)
        p.enable_anti_aliasing("msaa", multi_samples=8)
        self.f_h = ImageFont.truetype(FONT_B, int(23 * scale))
        self.f_s = ImageFont.truetype(FONT_B, int(17 * scale))
        self.f_l = ImageFont.truetype(FONT, int(17.5 * scale))
        self.f_f = ImageFont.truetype(FONT, int(16 * scale))

    # anchors ---------------------------------------------------------
    def _anchor(self, items, named, vox, prefix, inst):
        if prefix == "@voxel":
            cands = vox
        else:
            names = sorted(n for n in named if n.startswith(prefix) and named[n] is not None)
            if not names:
                return None
            if inst is not None:
                pick = [n for n in names if n.endswith(f" {inst + 1}")]
                names = pick or names
            cands = [named[names[0]]]
        best = None
        for it in cands:
            P = np.asarray(it.mesh.points, float)
            if not len(P):
                continue
            M = np.asarray(it.actor.user_matrix) if it.actor.user_matrix is not None else np.eye(4)
            Pw = P @ M[:3, :3].T + M[:3, 3]
            if prefix == "@voxel":                 # the boss ring around bore pin 1
                bx, by = self.focus
                d = np.hypot(Pw[:, 0] - bx, Pw[:, 1] - by)
                q = Pw[(d > 9) & (d < 24)]
                if len(q) > 8 and (best is None or len(q) > best[1]):
                    best = (q[np.argmax(q[:, 1])], len(q))      # its +Y rim: on the boss, clear of the pin
            else:
                best = (Pw.mean(axis=0), 0)
        return None if best is None else best[0]

    def _to_px(self, sub, X):
        ren = self.p.renderers[sub]
        ren.SetWorldPoint(float(X[0]), float(X[1]), float(X[2]), 1.0)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        return x, self.ph - y

    # frame -------------------------------------------------------------
    def frame(self, p, orbit: float = 0.0) -> Image.Image:
        st = state(self.key, p)
        mats = st["M"]
        for it in self.items_l + self.items_r:
            M = mats.get(it.group, np.eye(4))
            if it.fn is not None:
                it.mesh.points[:] = it.fn(it.base, st)
                it.mesh.Modified()
            it.actor.user_matrix = M
        pos, foc, up = self.cam_l
        R = A.Raxis((0, 0, 1), orbit)[:3, :3]
        cam = self.p.renderers[0].camera
        cam.position = tuple(foc + R @ (pos - foc))
        cam.focal_point = tuple(foc)
        cam.up = tuple(R @ up)
        self.p.renderers[0].reset_camera_clipping_range()
        self.p.render()
        img = Image.fromarray(self.p.screenshot(return_img=True))
        if self.bare:
            xs = int(self.pw * PANE_SPLIT)
            ImageDraw.Draw(img).line([(xs, 12), (xs, self.ph - 12)], fill=RULE, width=max(1, int(2 * self.s)))
            return img
        # labels
        L = []
        for text, prefix, inst in self.sp["labels"]:
            X = self._anchor(self.items_l, self.named_l, self.vox_l, prefix, inst)
            if X is not None:
                L.append((text, self._to_px(0, X), prefix == "@voxel" or not prefix.startswith(self.sp["mech"] + self.sp["input"])))
        S = []
        for text, prefix, inst in self.sp["sec_labels"]:
            X = self._anchor(self.items_r, self.named_r, self.vox_r, prefix, inst)
            if X is not None:
                S.append((text.split("\n")[0], self._to_px(1, X), not prefix.startswith(self.sp["mech"])))
        card = Image.new("RGBA", (self.W, self.H), CARD + (255,))
        top = int(HEAD * self.s)
        card.paste(img, (0, top))
        d = ImageDraw.Draw(card)
        xs = int(self.pw * PANE_SPLIT)
        d.line([(xs, top + 8), (xs, top + self.ph - 8)], fill=RULE, width=max(1, int(2 * self.s)))
        self._callouts(d, L, (0, top, xs, top + self.ph))
        self._callouts(d, S, (xs, top, self.W, top + self.ph), sides=("right",))
        # header: what you are looking at + lock state
        pad = int(18 * self.s)
        d.text((pad, int(10 * self.s)), "How it locks", font=self.f_h, fill=INK)
        sub_y = int(38 * self.s)
        f_sm = ImageFont.truetype(FONT, int(14 * self.s))
        d.text((pad, sub_y), self.sp["xray_sub"], font=f_sm, fill=MUTED)
        d.text((xs + pad, sub_y), self.sp["sec_sub"], font=f_sm, fill=MUTED)
        u = self.sp["frac"](p)
        k = 0 if u < 0.02 else (2 if u > 0.98 else 1)
        txt = self.sp["status"][k]
        col = (MUTED, AMBER, GREEN)[k]
        tw = d.textlength(txt, font=self.f_s)
        bx1 = self.W - pad
        bx0 = bx1 - tw - int(44 * self.s)
        d.rounded_rectangle([bx0, int(9 * self.s), bx1, int(35 * self.s)], radius=int(12 * self.s), fill=(255, 255, 255),
                            outline=col, width=max(1, int(2 * self.s)))
        d.ellipse([bx0 + int(10 * self.s), int(16 * self.s), bx0 + int(22 * self.s), int(28 * self.s)], fill=col)
        d.text((bx0 + int(30 * self.s), int(11 * self.s)), txt, font=self.f_s, fill=INK)
        bar_w = int(160 * self.s)
        d.rounded_rectangle([bx1 - bar_w, int(41 * self.s), bx1, int(47 * self.s)], radius=3, fill=(225, 229, 233))
        d.rounded_rectangle([bx1 - bar_w, int(41 * self.s), bx1 - bar_w + max(int(bar_w * u), 6), int(47 * self.s)],
                            radius=3, fill=col)
        # footer: one sentence on how it works
        fy = top + self.ph + int(6 * self.s)
        self._wrap(d, self.sp["how"], (pad, fy), self.W - 2 * pad, self.f_f, INK)
        d.rounded_rectangle([0, 0, self.W - 1, self.H - 1], radius=int(14 * self.s), outline=RULE, width=max(1, int(2 * self.s)))
        mask = Image.new("L", card.size, 0)
        ImageDraw.Draw(mask).rounded_rectangle([0, 0, self.W - 1, self.H - 1], radius=int(14 * self.s), fill=255)
        card.putalpha(mask)
        return card

    def _wrap(self, d, text, xy, width, font, fill):
        words, lines, cur = text.split(), [], ""
        for w in words:
            t = (cur + " " + w).strip()
            if d.textlength(t, font=font) > width and cur:
                lines.append(cur)
                cur = w
            else:
                cur = t
        lines.append(cur)
        x, y = xy
        for ln in lines[:2]:
            d.text((x, y), ln, font=font, fill=fill)
            y += int(21 * self.s)

    def _callouts(self, d, labels, rect, sides=("left", "right")):
        """Labels in the pane's side margins, sorted by height and spread apart, leader lines to their anchors."""
        x0, y0, x1, y1 = rect
        cx = (x0 + x1) / 2
        lh = int(20 * self.s)
        pad = int(8 * self.s)
        groups = {"left": [], "right": []}
        for text, (ax, ay), ctx in labels:
            ay += y0
            side = "left" if (ax < cx and "left" in sides) else ("right" if "right" in sides else "left")
            groups[side].append([text, ax, ay, ctx])
        for side, g in groups.items():
            g.sort(key=lambda r: r[2])
            hs = [lh * (r[0].count("\n") + 1) + 2 * pad // 2 for r in g]
            ys = [min(max(r[2] - h / 2, y0 + pad), y1 - pad - h) for r, h in zip(g, hs)]
            for _ in range(60):                                   # push apart
                for i in range(1, len(g)):
                    if ys[i] < ys[i - 1] + hs[i - 1] + pad:
                        ys[i] = ys[i - 1] + hs[i - 1] + pad
                over = (ys[-1] + hs[-1]) - (y1 - pad) if g else 0
                if over > 0:
                    ys = [y - over for y in ys]
                    ys[0] = max(ys[0], y0 + pad)
                else:
                    break
            for (text, ax, ay, ctx), y, h in zip(g, ys, hs):
                lines = text.split("\n")
                tw = max(d.textlength(t, font=self.f_l) for t in lines)
                bx0 = x0 + pad if side == "left" else x1 - pad - tw - 2 * pad
                bx1 = bx0 + tw + 2 * pad
                ex = bx1 if side == "left" else bx0
                ey = y + h / 2
                col = MUTED if ctx else RED
                d.line([(ex, ey), (ax, ay)], fill=col + (255,), width=max(1, int(2 * self.s)))
                r = int(4 * self.s)
                d.ellipse([ax - r, ay - r, ax + r, ay + r], fill=col, outline=(255, 255, 255), width=max(1, int(self.s)))
                d.rounded_rectangle([bx0, y, bx1, y + h], radius=int(6 * self.s), fill=(255, 255, 255, 235), outline=col,
                                    width=max(1, int(1.5 * self.s)))
                ty = y + pad // 2
                for t in lines:
                    d.text((bx0 + pad, ty), t, font=self.f_l, fill=INK)
                    ty += lh

    def close(self):
        self.p.close()


# ------------------------------------------------------------------ compositing
def project(cam, X, W, H):
    pos, tgt, fov = np.asarray(cam[0], float), np.asarray(cam[1], float), float(cam[2])
    f = tgt - pos
    f /= np.linalg.norm(f)
    r = np.cross(f, [0.0, 0.0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    v = np.asarray(X, float) - pos
    z = v @ f
    if z <= 1e-6:
        return None
    th = math.tan(math.radians(fov) / 2)
    return (W / 2 * (1 + (v @ r) / z / (th * W / H)), H / 2 * (1 - (v @ u) / z / th))


BBOX = ((-0.155, -0.155), (0.155, 0.155))      # face-frame extent of the payload [m] (set per design in compose)


def panel_centre(f):
    (x0, y0), (x1, y1) = BBOX
    return (np.asarray(f["panel"]) @ np.array([(x0 + x1) / 2, (y0 + y1) / 2, 0.0, 1.0]))[:3]


def panel_box(f, W, H, grow=0.45):
    """Screen box of the payload being installed (its corners projected), grown by `grow` of its size each way."""
    P = np.asarray(f["panel"])
    (x0, y0), (x1, y1) = BBOX
    pts = [project(f["cam"], (P @ np.array([x, y, 0.0, 1.0]))[:3], W, H) for x in (x0, x1) for y in (y0, y1)]
    pts = [q for q in pts if q is not None]
    if not pts:
        return None
    xs, ys = [q[0] for q in pts], [q[1] for q in pts]
    gx, gy = grow * (max(xs) - min(xs) + 40), grow * (max(ys) - min(ys) + 40)
    return min(xs) - gx, min(ys) - gy, max(xs) + gx, max(ys) + gy


def place(frames, t0, t1, inset, W, H):
    """The screen corner whose inset rectangle overlaps the panel (and the arm working on it) least over the window;
    top corners start below the title."""
    m = int(30 * H / 1080)
    top = int(110 * H / 1080)
    cands = [(m, H - inset.H - m), (W - inset.W - m, H - inset.H - m), (W - inset.W - m, top), (m, top)]
    boxes = [panel_box(f, W, H) for f in frames if t0 <= f["t"] <= t1 and "panel" in f]
    boxes = [b for b in boxes if b is not None][::5]

    def cost(c):
        x0, y0, x1, y1 = c[0], c[1], c[0] + inset.W, c[1] + inset.H
        a = 0.0
        for b in boxes:
            a += max(0.0, min(x1, b[2]) - max(x0, b[0])) * max(0.0, min(y1, b[3]) - max(y0, b[1]))
        return a
    best = min(cands, key=cost)
    print(f"inset corner {best}, overlap costs {[round(cost(c) / max(len(boxes), 1) / 1e3) for c in cands]} kpx", flush=True)
    return best


def title_layer(text: str, W: int, H: int) -> Image.Image:
    s = H / 1080
    f = ImageFont.truetype(FONT_B, int(40 * s))
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    x, y = int(40 * s), int(30 * s)
    d.text((x + 2, y + 2), text, font=f, fill=(0, 0, 0, 200))
    sh = im.filter(ImageFilter.GaussianBlur(4 * s))
    d = ImageDraw.Draw(sh)
    d.text((x, y), text, font=f, fill=(255, 255, 255, 255))
    return sh


def window(frames, sp):
    ps = np.array([scalar(sp["progress"](f)) for f in frames])
    act = np.array([bool(sp["active"](f)) for f in frames])
    moving = np.where((np.abs(np.diff(ps, prepend=ps[0])) > 1e-4) & act)[0]
    if not len(moving):
        return None, ps
    return (frames[moving[0]]["t"] - PRE, frames[moving[-1]]["t"] + POST), ps


def push_depth(frames):
    """Push depth [mm] of the payload above its final (seated) pose, along the face normal, per frame."""
    seat = np.linalg.inv(np.asarray(frames[-1]["panel"]))
    for f in frames:
        if "panel" in f:
            f["h_mm"] = float(1000 * (seat @ np.asarray(f["panel"]))[2, 3])


def compose(key: str, title: str, base: str | None = None, out_dir: Path | None = None):
    global BBOX
    base = base or f"top5_{key}"
    mj = json.loads((SIM / f"{base}_mech.json").read_text())
    W, H, fps = mj["W"], mj["H"], mj["fps"]
    frames = mj["frames"]
    sp = SPECS[key]
    BBOX = sp["bbox_m"]
    if sp.get("push"):
        push_depth(frames)
    (t0, t1), _ = window(frames, sp)
    inset = Inset(key, scale=0.80 * H / 1080)
    ox, oy = place(frames, t0, t1, inset, W, H)
    tl = title_layer(title, W, H)
    rd = imageio.get_reader(SIM / f"{base}_raw.mp4")
    out = (out_dir or SIM) / f"{base}.mp4"
    wr = imageio.get_writer(out, fps=fps, codec="libx264", quality=8, macro_block_size=8,
                            ffmpeg_params=["-preset", "medium"])
    poster = None
    for i, img in enumerate(rd):
        if i >= len(frames):
            break
        fr = frames[i]
        t = fr["t"]
        im = Image.fromarray(img).convert("RGBA")
        im.alpha_composite(tl)
        if t0 - FADE <= t <= t1 + FADE:
            a = min(1.0, (t - (t0 - FADE)) / FADE, ((t1 + FADE) - t) / FADE)
            p = sp["progress"](fr)
            orbit = -7.0 + 14.0 * (t - t0) / max(t1 - t0, 1e-6)
            card = inset.frame(p, orbit)
            # pointer from the inset to the panel in the scene
            c = project(fr["cam"], panel_centre(fr), W, H) if "panel" in fr else None
            lay = Image.new("RGBA", (W, H), (0, 0, 0, 0))
            dd = ImageDraw.Draw(lay)
            inside = c is not None and ox <= c[0] <= ox + inset.W and oy <= c[1] <= oy + inset.H
            if c is not None and 0 <= c[0] <= W and 0 <= c[1] <= H and not inside:
                ex = min(max(c[0], ox + 20), ox + inset.W - 20)       # nearest point on the inset's edge
                ey = min(max(c[1], oy + 20), oy + inset.H - 20)
                rr = int(18 * H / 1080)
                dd.line([(ex, ey), c], fill=AMBER + (230,), width=max(2, int(3 * inset.s)))
                dd.ellipse([c[0] - rr, c[1] - rr, c[0] + rr, c[1] + rr], outline=AMBER + (255,), width=max(2, int(3 * inset.s)))
            lay.paste(card, (ox, oy), card)
            if a < 1.0:
                lay.putalpha(lay.getchannel("A").point(lambda v: int(v * a)))
            im.alpha_composite(lay)
        rgb = np.asarray(im.convert("RGB"))
        wr.append_data(rgb)
        if poster is None and t >= (t0 + t1) / 2:
            poster = f"{base}_{i:04d}.jpg"
            Image.fromarray(rgb).save((out_dir or SIM) / poster, quality=90)
        if i % 150 == 0:
            print(f"[{key}] frame {i}/{len(frames)}", flush=True)
    wr.close()
    rd.close()
    inset.close()
    meta_p = SIM / f"{base}.json"
    if meta_p.exists() and out_dir is None:
        m = json.loads(meta_p.read_text())
        old = m.get("poster")
        if old and old != poster and (SIM / old).exists():
            (SIM / old).unlink()
        m["poster"] = poster
        m["overlay"] = dict(inset_window_s=[round(t0, 2), round(t1, 2)], text="design name only; labels inside the inset")
        meta_p.write_text(json.dumps(m, indent=1))
    print(f"[{key}] wrote {out.name}: inset {t0:.1f}-{t1:.1f} s, poster {poster}", flush=True)
    return out


def titles():
    info = {r["key"]: r["title"] for r in json.loads((ROOT / "out" / "round2.json").read_text())}
    info.update({r["key"]: r["title"] for r in json.loads((ROOT / "out" / "boxes_multi.json").read_text())})
    return info


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="*", default=list(SPECS))
    ap.add_argument("--still", default="", help="comma-separated lock fractions: write inset PNGs only")
    a = ap.parse_args()
    for k in a.keys:
        if a.still:
            ins = Inset(k)
            for v in [float(x) for x in a.still.split(",")]:
                p = (min(2 * v, 1.0), max(2 * v - 1, 0.0)) if k == "R2-RD" else (30.0 * (1 - v) if k == "M1" else v)
                ins.frame(p).save(SIM / f"_inset_{k}_{v:.2f}.png")
            ins.close()
            print("wrote insets", k)
        else:
            compose(k, titles()[k])
