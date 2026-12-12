"""Shared geometry, checks and load estimates for the multi-voxel box study (M-series, 2 x 3 example:
3 voxels WIDE x 2 voxels HIGH).

Wall: the voxel faces form a vertical wall (voxel_panels.wall: up = face +X, gravity -X, robot in front
at +Z). The box covers voxel_at(i, j) for rows i = 0, 1 (going up along +X) and columns j = 0, 1, 2
(along Y). STEP / module frame: the lattice is shifted one pitch in y (Layout.dy = -P) so the frame origin
is the face centre of the DATUM voxel voxel_at(0, 1) (bottom row, centre column); voxel_at(i, j)'s face
centre is at (P*i, P*(j-1), 0); +X up, +Y along the wall, +Z out of the wall toward the robot.

Datum rule (voxel-registered concepts): the whole datum (weight + angle) sits in the bottom-centre voxel
voxel_at(0, 1): a weight-bearing pin/saddle/ball in its lowest (-X) bore, i.e. directly under the CoM line,
and an angular reference in its +X bore (265 mm lever). Every other voxel's interface floats. An angular
reference in another voxel would rotate the box with that voxel's error and add ~1.5 mm at the far columns;
keeping it in one voxel limits every floating element to its own voxel's error: +/-1.5 mm in x and y and
+/-0.3 deg about its centre (<= 2.8 mm at a bore). The seam-registered concept (SEAM layout) sits half a
pitch higher: its centre voxel voxel_at(1, 1) is a whole voxel at the box centre and carries the datum.

Payload: the box interior is payload space. All mechanism lives in a thin back interface layer (under a
1 mm bay floor) or in side-wall channels; grasp features sit on the outside of the front lid. The bay is
the largest clean axis-aligned block left (payload_bay / bay_hits).
"""
from __future__ import annotations

import itertools
import math
from functools import lru_cache

from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, Shape, extrude

from voxel_panels.common import (C_FDM, C_FDM2, NOSE_TIGHT_D, STANDOFF, Z_SHEET_TOP, Part, foot,
                                 grasp_handle, handle_center_z, pilot_nose, revolve_profile, tag_decal)
from voxel_panels.voxel import BORES, PITCH, voxel_at
from dataclasses import dataclass

P = PITCH
VOXELS = [(i, j) for i in (0, 1) for j in (0, 1, 2)]
DATUM_V = (0, 1)
XC = P / 2                               # box centre (x, on the row seam); y centre = 0
BOX_L = 2 * P - 6.0                      # 610.5 high (x)
BOX_W = 3 * P - 6.0                      # 918.75 wide (y)
Y_EDGE = BOX_W / 2 - 3.0                 # where lid cable covers turn into a side wall
BASE_T = 5.0
Z_BASE_BOT = STANDOFF
Z_BASE_TOP = STANDOFF + BASE_T           # 9
Z_TOP = 298.0                            # front lid outer face (same envelope depth as before)
WALL_T = 2.0
TOL, TOL_DEG = 1.5, 0.3
STEP = 1.0                                # rev B: out-of-plane voxel step (face proud / recessed), lattice-error case
HANDLES = ((XC, -P), (XC, P))            # two-arm carry: one handle over each outer column, at mid-height
C_BOX = "#b9c7d6"
C_BASE = "#8fa3b8"
C_BAY = "#9be3a3"


class Layout:
    """Which voxels sit behind the box, and where (dx, dy shift the whole lattice under the box)."""
    def __init__(self, name: str, voxels, dx: float, datum, dy: float = 0.0):
        self.name, self.voxels, self.dx, self.dy, self.datum = name, list(voxels), dx, dy, datum

    def __repr__(self):
        return f"Layout({self.name})"


DEFAULT = Layout("voxel-centred", VOXELS, 0.0, DATUM_V, dy=-P)
# seam-registered: the same box half a pitch UP relative to the lattice: rows i = 0, 1, 2 at x = -P/2, P/2,
# 3P/2 (half, full, half); the box's top and bottom edges fall on rows 0 and 2's centre lines, its back layer
# sits over the two horizontal seams, and its centre voxel voxel_at(1, 1) is whole and carries the datum
SEAM = Layout("seam-centred", [(i, j) for i in (0, 1, 2) for j in (0, 1, 2)], -P / 2, (1, 1), dy=-P)


def centre(v, lay: Layout = DEFAULT) -> tuple[float, float]:
    return v[0] * P + lay.dx, v[1] * P + lay.dy


def bore(v, k, lay: Layout = DEFAULT) -> tuple[float, float]:
    cx, cy = centre(v, lay)
    return cx + BORES[k][0], cy + BORES[k][1]


def bores_under(lay: Layout = DEFAULT) -> list:
    """(x, y, v, k) of every boss whose whole end face lies under the box footprint."""
    x0, x1, y0, y1 = XC - BOX_L / 2, XC + BOX_L / 2, -BOX_W / 2, BOX_W / 2
    out = []
    for v in lay.voxels:
        for k in range(4):
            x, y = bore(v, k, lay)
            if x0 + 12.5 <= x <= x1 - 12.5 and y0 + 12.5 <= y <= y1 - 12.5:
                out.append((x, y, v, k))
    return out


BORES_ALL = bores_under(DEFAULT)


def tag(v, k=None) -> str:
    return f"r{v[0]}c{v[1]:+d}" + ("" if k is None else f"-{k+1}")


def at_bore(shape: Shape, v, k, lay: Layout = DEFAULT) -> Shape:
    """Place a shape modelled at the origin (local +X radial outward from its voxel's face centre)."""
    x, y = bore(v, k, lay)
    bx, by = BORES[k]
    return Pos(x, y, 0) * Rot(0, 0, math.degrees(math.atan2(by, bx))) * shape


# ---------------------------------------------------------------------------------------
# voxels (optionally with per-voxel lattice error relative to the datum voxel)
def _err_key(err):
    return tuple(sorted((k, tuple(v)) for k, v in (err or {}).items()))


_LAYOUTS = {}


def _e4(e) -> tuple:
    """Lattice error of one voxel: (dx, dy, rz) or, rev B, (dx, dy, rz, dz) with dz = out-of-plane step."""
    e = tuple(e)
    return e + (0.0,) * (4 - len(e))


@lru_cache(maxsize=48)
def _vox(err_key, lay_name) -> tuple:
    lay = _LAYOUTS[lay_name]
    err = dict(err_key)
    out = []
    for v in lay.voxels:
        dx, dy, rz, dz = _e4(err.get(v, (0.0, 0.0, 0.0)))
        cx, cy = centre(v, lay)
        for s in voxel_at(*v).solids():
            s = Pos(lay.dx, lay.dy, 0) * s
            s = Pos(dx, dy, dz) * Pos(cx, cy, 0) * Rot(0, 0, rz) * Pos(-cx, -cy, 0) * s
            s._vkey, s._vdz = v, dz                     # rev B: lets sprung carriers follow their own voxel's step
            out.append(s)
    return tuple(out)


def vox_solids(err: dict | None = None, lay: Layout = DEFAULT) -> tuple:
    _LAYOUTS[lay.name] = lay
    return _vox(_err_key(err), lay.name)


def exposed_faces(err: dict | None = None, lay: Layout = DEFAULT) -> list:
    s = vox_solids(err, lay)
    return [max(s[6 * n:6 * n + 6], key=lambda q: q.bounding_box().max.Z) for n in range(len(lay.voxels))]


def move_with_voxel(shape: Shape, v, err: dict, lay: Layout = DEFAULT) -> Shape:
    dx, dy, rz, dz = _e4(err.get(v, (0.0, 0.0, 0.0)))
    cx, cy = centre(v, lay)
    return Pos(dx, dy, dz) * Pos(cx, cy, 0) * Rot(0, 0, rz) * Pos(-cx, -cy, 0) * shape


# ---------------------------------------------------------------------------------------
# the box
def base_plate(holes=(), rects=(), z0: float = Z_BASE_BOT, t: float = BASE_T) -> Shape:
    p = Pos(XC, 0, z0 + t / 2) * Box(BOX_L, BOX_W, t)
    for x, y, d in holes:
        p = p - Pos(x, y, z0 + t / 2) * Cylinder(d / 2, t * 3)
    for x, y, w, h in rects:
        p = p - Pos(x, y, z0 + t / 2) * Box(w, h, t * 3)
    return p


def box_body(z_bot: float = Z_BASE_TOP, z_top: float = Z_TOP) -> Shape:
    """Closed sheet-metal shell (2 mm walls + lid) standing on the base plate: NO internal parts."""
    h = z_top - z_bot
    outer = Pos(XC, 0, z_bot + h / 2) * Box(BOX_L, BOX_W, h)
    inner = Pos(XC, 0, z_bot + (h - WALL_T) / 2) * Box(BOX_L - 2 * WALL_T, BOX_W - 2 * WALL_T, h - WALL_T)
    return outer - inner


# ---- rev B: carry keys are machined 6061 on lid brackets tied to the top and bottom walls ---------------
BRACKET_T, BRACKET_W, BRACKET_FL = 3.0, 70.0, 10.0
C_BRKT = "#8e9aa6"


def lid_bracket(x: float, y: float, i: int = 1, holes=()) -> Part:
    """3 mm 6061 channel on the OUTSIDE of the lid along X (= up the wall, the jaw axis) from the bottom wall to the
    top wall, two 10 mm upstanding flanges; the key bolts through it (4 x M4), so the ~10 kg per arm and its CoM
    moment go into the walls instead of a 2 mm lid."""
    t, w, fl = BRACKET_T, BRACKET_W, BRACKET_FL
    L = BOX_L - 4.0
    s = Pos(XC, y, Z_TOP + t / 2) * Box(L, w, t)
    for sy in (-1, 1):
        s = s + Pos(XC, y + sy * (w / 2 - t / 2), Z_TOP + t + fl / 2) * Box(L, t, fl)
    for hx, hy, d in holes:
        s = s - Pos(hx, hy, Z_TOP) * Cylinder(d / 2, 10 * t)
    return Part(f"Lid carry bracket {i} (3 mm 6061, riveted to the top + bottom walls)", s, "Al 6061-T6", "machined",
                C_BRKT, explode=236)


def carry_calc(mass: float = 20.0, arms: int = 2, e: float = 150.0, g: float = 3.0) -> dict:
    """Per-arm carry case on the 6061 key + lid bracket (fixed-fixed bracket, key moment at mid-span: M/2)."""
    t, w, fl = BRACKET_T, BRACKET_W, BRACKET_FL
    parts = [(w * t, t / 2, w * t ** 3 / 12)] + [(t * fl, t + fl / 2, t * fl ** 3 / 12)] * 2
    A = sum(a for a, _, _ in parts)
    zc = sum(a * z for a, z, _ in parts) / A
    I = sum(i + a * (z - zc) ** 2 for a, z, i in parts)
    Z = I / max(zc, t + fl - zc)
    W = mass * 9.81 / arms
    M1 = W * e / 1000.0
    s3 = M1 * g * 1000.0 / 2 / Z
    bolt = M1 * g * 1000.0 / 20.0 / 2
    return dict(W_N=round(W), M1_Nm=round(M1, 1), M3_Nm=round(M1 * g, 1), Z_mm3=round(Z), sigma3_MPa=round(s3),
                sf_bracket=round(276.0 / s3, 1), bolt_N=round(bolt), sf_bolt=round(5600.0 / bolt, 1))


def carry_text(c: dict, what: str = "two front-lid keys") -> str:
    return (f" Carry (rev B): the {what} are machined 6061, each bolted (4 × M4) through a 3 mm 6061 lid bracket riveted "
            f"to the top and bottom walls, and are gripped jaw-vertical so each arm's ~{c['W_N']} N sits on its lower "
            f"fingertip's pegs; the {c['M1_Nm']} N·m per key ({c['M3_Nm']} N·m at 3 g) gives ~{c['sigma3_MPa']} MPa in a "
            f"bracket at 3 g (safety ~{c['sf_bracket']} on 6061-T6 yield) and ~{c['bolt_N']} N per M4 (safety ~{c['sf_bolt']}).")


def common_box_parts(feet_at=(), holes=(), handles=HANDLES, handle_names=None, base_z0: float = Z_BASE_BOT,
                     body_z0: float = Z_BASE_TOP, bracket_holes=None) -> list[Part]:
    """Base plate, shell, standoff feet on the given bores, front-lid handles, one fiducial per column.
    Rev B: each handle is machined 6061 on its own lid carry bracket (BRACKET_T thick)."""
    parts = [Part("Base plate (5 mm 6061, ribbed)", base_plate(holes, z0=base_z0), "Al 6061-T6", "machined", C_BASE,
                  explode=30),
             Part("Box body (2 mm 5052 shell)", box_body(z_bot=body_z0), "Al 5052-H32 sheet", "sheet", C_BOX,
                  explode=200)]
    for v, k in feet_at:
        parts.append(Part(f"Standoff foot {tag(v, k)}", move_bore_foot(v, k), "PETG (FDM)", "fdm", C_FDM2))
    for i, (x, y) in enumerate(handles):
        nm = handle_names[i] if handle_names else f"Grasp handle {i+1} (front lid)"
        parts.append(Part(nm, Pos(x, y, 0) * grasp_handle(z0=Z_TOP + BRACKET_T), "Al 6061-T6", "machined", "#c8c8cc",
                          explode=240))
        parts.append(lid_bracket(x, y, i + 1, holes=(bracket_holes or {}).get(i, ())))
    for i, (x, y) in enumerate(((XC + 150.0, -P), (XC - 150.0, 0.0), (XC + 150.0, P))):
        d = Pos(0, 0, Z_TOP - Z_SHEET_TOP) * tag_decal(x, y, 60.0)   # one tag per column: box pose and twist
        parts.append(Part(f"Fiducial decal {i+1}", d, "Vinyl decal", "cots", "#151515", explode=240))
    return parts


def move_bore_foot(v, k, lay: Layout = DEFAULT) -> Shape:
    cx, cy = centre(v, lay)
    return Pos(cx, cy, 0) * foot(k)


def handle_z(z0: float = Z_TOP + BRACKET_T) -> float:
    return handle_center_z(z0)


def contact_pads(handles=HANDLES) -> Shape:
    """Gold pads on both grip faces of each front-lid grasp key, between the cheeks and below the peg sockets,
    where the custom peg-lock fingertips carry spring contacts."""
    from voxel_panels.common import CHEEK_GAP, KEY_JAW
    pads = None
    for x, y in handles:
        for s in (-1, 1):
            q = Pos(x + s * (KEY_JAW / 2 - 0.3), y, Z_TOP + BRACKET_T + 2.2) * Box(0.6, CHEEK_GAP - 2.0, 3.0)
            pads = q if pads is None else pads + q
    return pads


def front_protrusion(parts) -> float:
    """How far the robot-side hardware stands proud of the front lid (mm)."""
    return max(p.shape.bounding_box().max.Z for p in parts) - Z_TOP


# ---------------------------------------------------------------------------------------
# payload bay
CHANNEL = {"cable": 6.0, "wire": 3.0}            # wall-channel depth inside the 2 mm sheet
SHELL = ("Box body", "Bay floor")


def wall_channel(x: float, y_side: float, kind: str = "cable", z0: float = Z_BASE_TOP,
                 z1: float = Z_TOP - WALL_T, width: float = 14.0) -> Part:
    """Vertical channel inside the +Y (y_side=1) or -Y side wall, from the back layer to the lid."""
    d = CHANNEL[kind]
    y1 = BOX_W / 2 - WALL_T
    sh = Pos(x, y_side * (y1 - d / 2), (z0 + z1) / 2) * Box(width, d, z1 - z0)
    return Part(f"Wall channel ({'Bowden cables' if kind == 'cable' else 'wires'}) {'+Y' if y_side > 0 else '-Y'}",
                sh, "Al 6061-T6", "machined", "#6b7c8c", explode=200)


def lid_cover(x0: float, y0: float, x1: float, y1: float, w: float = 12.0) -> Part:
    """Low cable cover on the OUTSIDE of the front lid."""
    L = math.hypot(x1 - x0, y1 - y0)
    a = math.degrees(math.atan2(y1 - y0, x1 - x0))
    sh = Pos((x0 + x1) / 2, (y0 + y1) / 2, Z_TOP + 1.5) * Rot(0, 0, a) * Box(max(L, w), w, 3.0)
    return Part(f"Lid cable cover ({y0:+.0f}->{y1:+.0f})", sh, "PETG (FDM)", "fdm", "#6b7c8c", explode=250)


def floor_cable(x0, y0, x1, y1, z) -> Shape:
    L = math.hypot(x1 - x0, y1 - y0)
    a = math.degrees(math.atan2(y1 - y0, x1 - x0))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z) * Rot(0, 0, a) * Box(max(L, 1.0), 2.5, 2.5)


def bay_floor(z_if: float) -> Part:
    sh = Pos(XC, 0, z_if - 0.5) * Box(BOX_L - 2 * WALL_T, BOX_W - 2 * WALL_T, 1.0)
    return Part("Bay floor (1 mm 5052)", sh, "Al 5052-H32 sheet", "sheet", "#cfd8df", explode=150)


def interface_top(parts) -> float:
    """Top of the back interface layer: the highest mechanism part that is not lid hardware,
    a wall channel or the shell (anything taller crosses the bay and fails bay_hits)."""
    top = Z_BASE_TOP
    for p in parts:
        if p.name.startswith(SHELL) or p.name.startswith("Wall channel"):
            continue
        bb = p.shape.bounding_box()
        if bb.max.Z < Z_TOP - 60:
            top = max(top, bb.max.Z)
    return top


def finish_box(parts: list[Part], wall_zone: dict | None = None) -> tuple[list[Part], dict]:
    """Add the bay floor above the interface layer; return (parts, bay spec)."""
    z_if = interface_top(parts) + 1.0
    parts = parts + [bay_floor(z_if)]
    return parts, dict(z_if=z_if, wall_zone=wall_zone or {})


def payload_bay(spec: dict):
    wz = {"+x": 0.0, "-x": 0.0, "+y": 0.0, "-y": 0.0}
    wz.update(spec.get("wall_zone") or {})
    z0, z1 = spec["z_if"], Z_TOP - WALL_T
    x0, x1 = XC - BOX_L / 2 + WALL_T + wz["-x"], XC + BOX_L / 2 - WALL_T - wz["+x"]
    y0, y1 = -BOX_W / 2 + WALL_T + wz["-y"], BOX_W / 2 - WALL_T - wz["+y"]
    bay = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
    vol = (x1 - x0) * (y1 - y0) * (z1 - z0) / 1e6
    env = BOX_L * BOX_W * (Z_TOP - Z_BASE_BOT) / 1e6
    info = dict(bay_mm=[round(x1 - x0, 1), round(y1 - y0, 1), round(z1 - z0, 1)], payload_L=round(vol, 1),
                payload_pct=round(100 * vol / env, 1), envelope_L=round(env, 1), z_bay_from=round(z0, 1),
                interface_mm=round(z0 - Z_BASE_BOT, 1), wall_zone_mm={k: round(v + WALL_T, 1) for k, v in wz.items()})
    return bay, info


def bay_hits(parts, bay, min_vol: float = 0.05, move=None) -> list[str]:
    hits = []
    for p in parts:
        if p.name.startswith(SHELL):
            continue
        sh = move(p) if move else p.shape
        v = overlap(sh, bay)
        if v > min_vol or v < 0:
            hits.append(p.name)
    return hits


# ---------------------------------------------------------------------------------------
# locators and floating dog pins (sized for 2.8 mm of relative error at any non-datum bore)
FLOAT_R = 7.0                     # Ø14 in the Ø20 bore: clears 2.12 mm (+/-1.5 x, y) + 0.69 mm (0.3 deg at 132 mm)
TIGHT_R = 9.8
DOG_Z = (-13.2, -10.6)            # dog top 0.6 mm under the boss end face
DOG_OUT, DOG_IN = (6.0, 15.0), (-2.6, 6.4)   # dog span along local y (tangential): locked / retracted
DOG_W = 2.5
PUSH_Z0 = -17.6
CAP_DOG_PIN = 75.0                # N per dog pin on a boss end ring (as C15/C19)
FLOAT_NEED = math.hypot(TOL, TOL) + math.radians(TOL_DEG) * 132.32


def datum_nose(v, k, kind: str = "round", length: float = 16.0, lay: Layout = DEFAULT) -> Shape:
    """Rigid locating nose: 'round' (weight + x, y) or 'diamond' (free radially, fixes the angle)."""
    cx, cy = centre(v, lay)
    n = Pos(cx, cy, 0) * pilot_nose(k, NOSE_TIGHT_D, length)
    if kind == "diamond":
        n = n & at_bore(Pos(0, 0, -length / 2) * Box(6.0, NOSE_TIGHT_D + 2, length * 2 + 4), v, k, lay)
    return n


def dog_pin_body(r: float = FLOAT_R, z_bot: float = -18.0) -> Shape:
    prof = [(0, 4.0), (r, 4.0), (r, z_bot + 3.0), (r - 2.5, z_bot), (0, z_bot)]
    p = revolve_profile(prof)
    zc, hz = (DOG_Z[0] + DOG_Z[1]) / 2, DOG_Z[1] - DOG_Z[0] + 0.4
    return p - Pos(0, 0, zc) * Box(2 * DOG_W + 0.8, 60, hz)


def dogs(locked: bool, push_in: bool = False) -> Shape:
    lo, hi = DOG_OUT if locked else DOG_IN
    z0, z1 = (PUSH_Z0 if push_in else DOG_Z[0]), DOG_Z[1]
    d = None
    for s in (-1, 1):
        if push_in:
            b = min(hi - lo, z1 - z0 - 0.8)
            pts = [(lo, z0), (hi - b, z0), (hi, z0 + b), (hi, z1), (lo, z1)]
        else:
            pts = [(lo, z0), (hi, z0), (hi, z1), (lo, z1)]
        prof = Polygon(*[(s * y, z) for y, z in pts], align=None)
        b3 = Pos(s * (DOG_W / 2 + 0.2), 0, 0) * extrude(Plane.YZ * prof, amount=DOG_W / 2, both=True)
        d = b3 if d is None else d + b3
    return d


@dataclass
class SprungPart(Part):
    """Rev B: part of a sprung dog carrier (foot + pin + dogs) that floats axially on a spring cartridge and
    lands on ITS OWN voxel's boss face: in the lattice-error checks it follows that voxel's out-of-plane step."""
    voxel: tuple | None = None
    travel: float = 2.0


FLOAT_TRAVEL = 2.0                # axial carrier travel (~1 mm pre-compressed on a flat lattice: +/-1 mm steps)


def dog_pin_parts(v, k, locked: bool, name: str, push_in: bool = False, with_foot: bool = True,
                  lay: Layout = DEFAULT, sprung: bool = False, cartridge: str = "Float cartridge (wave spring, 2 mm)") -> list[Part]:
    """Floating dog pin (+ foot). sprung=True (rev B): foot, pin and dogs are one carrier on a soft spring cartridge
    above the base plate (~2 mm axial travel, ~1 mm pre-compressed, ~4 N), so each carrier seats on its own boss
    face (out-of-plane steps); under the constant peel the upper carriers settle onto their stops."""
    z_bot = (PUSH_Z0 - 3.0) if push_in else -18.0
    P_ = (lambda *a, **kw: SprungPart(*a, voxel=v, travel=FLOAT_TRAVEL, **kw)) if sprung else Part
    out = []
    if with_foot:
        out.append(P_(f"Standoff foot {tag(v, k)}", move_bore_foot(v, k, lay) -
                      at_bore(Pos(0, 0, 2) * Cylinder(FLOAT_R + 0.3, 6), v, k, lay), "PETG (FDM)", "fdm", C_FDM2))
    out.append(P_(f"Dog pin (floating) {tag(v, k)}", at_bore(dog_pin_body(FLOAT_R, z_bot), v, k, lay), "Al 6061-T6",
                  "machined", "#c8c8cc", explode=-15))
    out.append(P_(f"{name} {tag(v, k)}", at_bore(dogs(locked, push_in), v, k, lay), "Steel", "machined", "#c0392b",
                  explode=-15, rigid=not push_in))
    if sprung:
        cart = at_bore(Pos(0, 0, Z_BASE_TOP + 1.5) * (Cylinder(11.0, 3.0) - Cylinder(5.0, 4.0)), v, k, lay)
        out.append(Part(f"{cartridge} {tag(v, k)}", cart, "Steel", "cots", "#6b6f75", explode=20, rigid=False))
    return out


# ---- rev B: per-module mechanical override (robot pull key on the module's yoke cable) --------------------
def module_override(v, x_key: float, side: int, z_floor: float, lay: Layout = DEFAULT, stroke: float = 12.0) -> list[Part]:
    """A standard 6061 grasp key on a detented slide on the lid near the +/-Y edge, inside a low guard; its steel
    cable runs under a lid cover to the side wall, down a 3 mm wall zone and along the back layer to the module yoke.
    The robot grips it like any key and pulls it `stroke` mm toward the edge: that module's dogs retract, no current."""
    cx, cy = centre(v, lay)
    y_key = side * (Y_EDGE - 70.0)
    key = Pos(x_key, y_key, 0) * grasp_handle(z0=Z_TOP)
    ya, yb = y_key - side * 20.0, y_key + side * (stroke + 20.0)
    y0, y1 = min(ya, yb), max(ya, yb)
    g = Pos(x_key, (y0 + y1) / 2, Z_TOP + 5.0) * (Box(66.0, y1 - y0 + 6.0, 10.0) - Box(60.0, y1 - y0, 12.0))
    yw = side * (BOX_W / 2 - WALL_T - 1.5)
    cover = Pos(x_key, (yb + side * 3.0 + side * (Y_EDGE + 1.0)) / 2, Z_TOP + 1.5) * \
        Box(8.0, abs(side * (Y_EDGE + 1.0) - yb - side * 3.0), 3.0)
    cab = floor_cable(cx, cy, x_key, cy, z_floor + 1.5) + floor_cable(x_key, cy, x_key, yw, z_floor + 1.5)
    cab = cab + Pos(x_key, yw, (z_floor + Z_TOP) / 2) * Cylinder(0.75, Z_TOP - WALL_T - z_floor)
    t = tag(v)
    return [Part(f"Override pull key {t} (6061, module yoke cable)", key, "Al 6061-T6", "machined", "#d98c3a",
                 explode=250),
            Part(f"Override guard + lid cover {t}", g + cover, "Al 6061-T6", "machined", C_BRKT, explode=246),
            Part(f"Override cable {t} (yoke to pull key)", cab, "Steel", "cots", "#5a5a5a", explode=80)]


def strut_fork(v, x_off: float, side: float = 1.0, z_bot: float = -4.0, length: float = 8.0) -> Shape:
    """Two tines straddling voxel v's +Y (side=1) / -Y corner strut: fixes y only, free along x."""
    from voxel_panels.voxel import STRUT_IN, STRUT_OUT
    cx, cy = centre(v)
    x = cx + x_off
    h = Z_BASE_BOT - z_bot
    t = None
    for y0, y1 in ((STRUT_IN - 0.2 - 2.5, STRUT_IN - 0.2), (STRUT_OUT + 0.2, STRUT_OUT + 0.2 + 2.5)):
        b = Pos(x, cy + side * (y0 + y1) / 2, z_bot + h / 2) * Box(length, y1 - y0, h)
        t = b if t is None else t + b
    return t + Pos(x, cy + side * (STRUT_IN + STRUT_OUT) / 2, Z_BASE_BOT - 1.0) * Box(length, STRUT_OUT - STRUT_IN + 5.4, 2.0)


# ---------------------------------------------------------------------------------------
# checks against the six voxels
def _bb_overlap(a, b) -> bool:
    return not (a.max.X < b.min.X or b.max.X < a.min.X or a.max.Y < b.min.Y or b.max.Y < a.min.Y or
                a.max.Z < b.min.Z or b.max.Z < a.min.Z)


def overlap(a: Shape, b: Shape) -> float:
    if not _bb_overlap(a.bounding_box(), b.bounding_box()):
        return 0.0
    try:
        r = a & b
        return 0.0 if r is None else float(r.volume)
    except Exception:
        return -1.0


def interference(parts, solids, min_vol=0.2):
    hits = []
    for p in parts:
        for i, v in enumerate(solids):
            vol = overlap(p.shape, v)
            if vol > min_vol or vol < 0:
                hits.append(dict(part=p.name, voxel_solid=i, volume_mm3=round(vol, 3),
                                 intended=p.intended_contact, rigid=p.rigid))
    return hits


def _dz_map(solids) -> dict:
    return {s._vkey: s._vdz for s in solids if hasattr(s, "_vkey")}


def _follow(p, dzm: dict) -> Shape:
    """Rev B: a sprung carrier part sits on its own voxel's face, i.e. it follows that voxel's out-of-plane step
    (within its travel); everything else stays with the box."""
    if isinstance(p, SprungPart) and p.voxel is not None:
        dz = dzm.get(p.voxel, 0.0)
        if dz and abs(dz) <= p.travel / 2 + 1e-6:
            return Pos(0, 0, dz) * p.shape
    return p.shape


def sweep(parts, solids, poses, min_vol=0.2):
    rigid, compliant = [], []
    dzm = _dz_map(solids)
    for i, pose in enumerate(poses):
        for p in parts:
            s = pose(_follow(p, dzm))
            for j, v in enumerate(solids):
                vol = overlap(s, v)
                if vol > min_vol or vol < 0:
                    rec = dict(step=i, part=p.name, voxel_solid=j, volume_mm3=round(vol, 3))
                    (rigid if p.rigid else compliant).append(rec)
    return dict(rigid=rigid, compliant=compliant)


def straight_path(heights=(30, 20, 13, 8, 5, 3, 2, 1, 0.3)):
    return [lambda s, h=h: Pos(0, 0, h) * s for h in heights]


def engagement(parts, prefixes, solids, dz=1.0):
    """Retention element engaged = it hits the voxel when pulled dz off the wall. Rev B: in an out-of-plane step
    case it must ALSO sit in free space when seated (a dog that would have to deploy inside its boss ring is not
    latched): rigid carriers fail that on a recessed voxel, sprung carriers follow their own face and pass."""
    dzm = _dz_map(solids)
    stepped = any(abs(x) > 1e-9 for x in dzm.values())
    out = []
    for p in parts:
        if not p.name.startswith(prefixes):
            continue
        sh = _follow(p, dzm)
        s = Pos(0, 0, dz) * sh
        vol = sum(max(overlap(s, v), 0.0) for v in solids)
        rec = dict(part=p.name, overlap_mm3=round(vol, 2), engaged=vol > 0.2)
        if stepped and not p.intended_contact:
            seat = sum(max(overlap(sh, v), 0.0) for v in solids)
            rec.update(seat_mm3=round(seat, 2), engaged=vol > 0.2 and seat <= 0.2)
        out.append(rec)
    return out


def engagement_spec(parts, spec, solids):
    if spec and isinstance(spec[0], str):
        spec = [(tuple(spec), 1.0)]
    out = []
    for prefixes, dz in spec:
        out += engagement(parts, tuple(prefixes), solids, dz=dz)
    return out


def tolerance_cases(lay: Layout = DEFAULT) -> list[dict]:
    """Worst-case lattice error patterns for the five non-datum voxels (relative to the datum voxel).
    Because the whole datum is in the centre-bottom voxel, the box pose never depends on another
    voxel, so each floating element only sees its own voxel's error; the patterns cover all four
    diagonal shifts, both rotations, and the two combined extremes, applied to all five at once."""
    pats = [(sx * TOL, sy * TOL, 0.0) for sx, sy in itertools.product((1, -1), (1, -1))]
    pats += [(0.0, 0.0, TOL_DEG), (0.0, 0.0, -TOL_DEG), (TOL, TOL, TOL_DEG), (-TOL, -TOL, -TOL_DEG)]
    out = []
    for dx, dy, rz in pats:
        out.append({v: (dx, dy, rz) for v in lay.voxels if v != lay.datum})
    # rev B: out-of-plane steps (every non-datum voxel face proud / recessed by STEP relative to the datum voxel)
    for dz in (STEP, -STEP):
        out.append({v: (0.0, 0.0, 0.0, dz) for v in lay.voxels if v != lay.datum})
    return out


def describe(err: dict) -> str:
    dx, dy, rz, dz = _e4(next(iter(err.values())))
    s = f"{len(err)} non-datum voxels at ({dx:+.1f}, {dy:+.1f}) mm, {rz:+.1f}°"
    return s + (f", face step {dz:+.1f} mm out of plane" if dz else "")


# ---------------------------------------------------------------------------------------
# loads: ~20 kg box (range 12-30 kg), CoM 150 mm off the wall, 3 g dynamic
MASS_KG, H_CG, G_DYN = 20.0, 0.150, 3.0


def _tip_capacity(elements, dist):
    ds = [(dist(e) / 1000.0, e[2]) for e in elements]
    dmax = max(d for d, _ in ds)
    return sum(c * (d / dmax) * d for d, c in ds)


def load_estimate(elements: list[tuple[float, float, float]]) -> dict:
    """elements: (x, y, capacity_N). Wall case: weight m g along -X (shear into the datum) and a constant
    moment m g h_cg about the bottom edge peeling the upper rows. Any direction: 3 g straight off, and
    tipping about the weakest edge. Racking: closed 2 mm shell (Bredt) under the 3 g wall moment."""
    W = MASS_KG * 9.81
    M1 = W * H_CG
    x_min = XC - BOX_L / 2
    wall_cap = _tip_capacity(elements, lambda e: e[0] - x_min)
    out = dict(mass_kg=MASS_KG, weight_N=round(W), wall_shear_N=round(W), wall_moment_Nm=round(M1, 1),
               wall_moment_3g_Nm=round(M1 * G_DYN, 1), wall_moment_capacity_Nm=round(wall_cap, 1),
               wall_sf_static=round(wall_cap / M1, 1), wall_sf_3g=round(wall_cap / (M1 * G_DYN), 2))
    F = W * G_DYN
    M = F * H_CG
    pull_cap = sum(c for _, _, c in elements)
    out.update(design_pull_N=round(F), design_moment_Nm=round(M, 1), pull_capacity_N=round(pull_cap),
               pull_sf=round(pull_cap / F, 2))
    edges = {"bottom edge": (lambda e: e[0] - x_min), "top edge": (lambda e: (XC + BOX_L / 2) - e[0]),
             "side edge (-Y)": (lambda e: e[1] + BOX_W / 2), "side edge (+Y)": (lambda e: BOX_W / 2 - e[1])}
    worst = None
    for name, dist in edges.items():
        cap = _tip_capacity(elements, dist)
        if worst is None or cap / M < worst[1]:
            worst = (name, cap / M, cap)
    out.update(moment_capacity_Nm=round(worst[2], 1), moment_sf=round(worst[1], 2), worst_case=worst[0])
    # racking: closed thin-walled shell, section 918 x 290 mm, t = 2 mm 5052 (G = 26 GPa)
    A = (BOX_W / 1000) * ((Z_TOP - Z_BASE_TOP) / 1000)
    s = 2 * (BOX_W + Z_TOP - Z_BASE_TOP) / 1000
    J = 4 * A * A * (WALL_T / 1000) / s
    twist = M * (BOX_L / 1000) / (26e9 * J)
    out.update(racking_twist_deg=round(math.degrees(twist), 4))
    return out
