"""Round 2 shared architecture: Soll-E-style back frame + alignment petals + bore pins + flat skin.

Face frame as everywhere (voxel.py): Z = 0 is the voxel's outer face, +Z toward the robot, up = +X.

Stack (Z, mm)
  0 – 4    feet: Ø23 FDM pucks on the four boss end faces only (the only contact with the voxel face)
  4 – 8    frame: one waterjet-cut 6061 plate: rim, hub ring, 4 axial spokes to the bore pads,
           4 diagonal spokes that carry the petals (the package's Soll-E frame, adapted to the bores)
  8 – 18   mechanism bay between frame and skin (links, cranks, cables, actuator), standoff posts
  18 – 20  skin: flat 2 mm 5052 cover; nothing structural, nothing on it in the RD versions
Below the face: four alignment petals on the face diagonals reach ~46 mm into the open face window
(steer the panel in, never loaded once seated) and four bore pins (exact-constraint set) carry
every load into the bosses, the voxel's intended attachment points.

Reduced-dimension (RD) skins: the four corners are cut back (legs RD_CHAMFER from the cell corner),
like the package's Reduced_Dimension_Active_Gripper_Panel. The corner pockets, and, where needed,
edge notches over the bores, hold flush grasp/actuation keys whose grip faces are perpendicular to
the panel, so the gripper reaches them between neighbouring panels and the face stays flat.
"""
from __future__ import annotations

import math

from build123d import Axis, Box, Cylinder, Plane, Polygon, Pos, Rot, Shape, extrude, revolve

from ..common import (C_FDM, C_FDM2, C_MACH, C_SHEET, C_TAG, KEY_DEPTH, KEY_JAW, KEY_RIB_Z, Part,
                      Z_SHEET_TOP, key_face, key_sockets, revolve_profile, tag_decal)
from ..voxel import BORES, HALF, PITCH
from ..concepts._joins import BORE_PIN_ROLES, exact_pin

Z_FOOT = (0.0, 4.0)
Z_FRAME = (4.0, 8.0)
Z_SKIN = (18.0, 20.0)
SKIN_TOP = Z_SKIN[1]
SIDE = 302.25                     # same skin size as the panel study (fits a lattice cell with 3 mm gaps)
RIM_O, RIM_W = 147.0, 9.0         # frame rim: outer half-width, bar width
RD_CHAMFER = 90.0                 # RD corner cut, legs measured from the lattice-cell corner
RD_LINE = 2 * HALF - RD_CHAMFER   # |x| + |y| of the RD skin's chamfer edge (218.25)
FOOT_D2 = 23.0                    # foot on the boss end face only (boss OD 25; strut edge at 120.5)
PAD_D = 34.0
PIN_NECK_R = 7.0
NOTCH_R = 25.0                    # RD edge notch over a bore: clears the fingertips' twist sweep (r ~23)
KEY_POCKET_S = 45.0               # corner key centre, from the cell corner along the diagonal
DRIVE_POCKET_S = 30.0             # a corner key that turns 90 deg sits closer in (its fingers sweep)
FLUSH_KEY_Z0, FLUSH_KEY_H = 9.0, 11.0     # flush key: base at 9, top flush with the skin (20)
C_FRAME = "#7f8c99"
C_PETAL = "#2e8b57"
C_LUG = "#6d7a87"

CORNERS = [(1, 1), (-1, 1), (-1, -1), (1, -1)]     # 0: top-right, 1: top-left, 2: bottom-left, 3: bottom-right


# ---------------------------------------------------------------------------------------
# small helpers
def bar(p0, p1, w: float, z0: float, z1: float) -> Shape:
    (x0, y0), (x1, y1) = p0, p1
    L = math.hypot(x1 - x0, y1 - y0)
    a = math.degrees(math.atan2(y1 - y0, x1 - x0))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Rot(0, 0, a) * Box(L, w, z1 - z0)


def disc(x, y, r, z0, z1) -> Shape:
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


def union(shapes):
    out = None
    for s in shapes:
        out = s if out is None else out + s
    return out


def corner_xy(c: int, s: float = KEY_POCKET_S) -> tuple[float, float]:
    """Centre of a corner-pocket feature, s mm in from the lattice-cell corner along the diagonal."""
    sx, sy = CORNERS[c]
    d = HALF - s / math.sqrt(2)
    return sx * d, sy * d


def corner_yaw(c: int) -> float:
    """Jaw axis of a corner key: perpendicular to the diagonal (fingertips sit along the chamfer)."""
    return 45.0 + 90.0 * c + 90.0


def chamfer_cut(z0: float, z1: float, line: float = RD_LINE) -> Shape:
    """Solid removing the four corners beyond |x| + |y| = line."""
    cut = None
    for sx, sy in CORNERS:
        ang = math.degrees(math.atan2(sy, sx))
        d = line / math.sqrt(2) + 200
        b = Pos(sx * d / math.sqrt(2), sy * d / math.sqrt(2), (z0 + z1) / 2) * Rot(0, 0, ang) * Box(400, 600, z1 - z0 + 2)
        cut = b if cut is None else cut + b
    return cut


# ---------------------------------------------------------------------------------------
# keys
def key(z0: float, h: float = 12.0, yaw: float = 0.0, jaw: float = KEY_JAW) -> Shape:
    """The shared 2F-85 grasp key (cheeks + peg sockets on both grip faces) with a chosen height; pegs at z0 + 6.5."""
    core = Pos(0, 0, z0 + h / 2) * Box(jaw, KEY_DEPTH, h)
    f = key_face(jaw, z0, h)
    return Rot(0, 0, yaw) * (core + f + Rot(0, 0, 180) * f - key_sockets(jaw, z0))


def grip_z(z0: float) -> float:
    return z0 + KEY_RIB_Z


def corner_key(c: int, s: float = KEY_POCKET_S, z0: float = FLUSH_KEY_Z0, h: float = FLUSH_KEY_H) -> Shape:
    x, y = corner_xy(c, s)
    return Pos(x, y, 0) * key(z0, h, corner_yaw(c))


def corner_lug(c: int, s: float = KEY_POCKET_S, w: float = 20.0) -> Shape:
    """Frame lug from the chamfered rim out under a corner key (narrower than the key's jaw, so the
    fingertips drop beside it). Also the bearing block for a corner drive shaft."""
    sx, sy = CORNERS[c]
    x, y = corner_xy(c, s)
    r_key = math.hypot(x, y)
    r_in = (RD_LINE - 14) / math.sqrt(2)
    ang = math.degrees(math.atan2(sy, sx))
    L = r_key + 14 - r_in
    return Pos(0, 0, 0) * Rot(0, 0, ang) * Pos(r_in + L / 2, 0, sum(Z_FRAME) / 2) * Box(L, w, Z_FRAME[1] - Z_FRAME[0])


# ---------------------------------------------------------------------------------------
# frame, feet, petals, standoffs, skin
def frame_plate(rd: bool = False, lugs=(), hub_hole: float = 0.0) -> Shape:
    z0, z1 = Z_FRAME
    outer = Pos(0, 0, (z0 + z1) / 2) * Box(2 * RIM_O, 2 * RIM_O, z1 - z0)
    inner = Pos(0, 0, (z0 + z1) / 2) * Box(2 * (RIM_O - RIM_W), 2 * (RIM_O - RIM_W), z1 - z0 + 2)
    if rd:                                          # octagonal rim following the chamfered skin
        outer = outer - chamfer_cut(z0, z1, RD_LINE - 6)
        inner = inner - chamfer_cut(z0, z1, RD_LINE - 6 - RIM_W * math.sqrt(2))
    rim = outer - inner
    parts = [rim, disc(0, 0, 40, z0, z1)]
    for k, (bx, by) in enumerate(BORES):
        parts.append(bar((0, 0), (bx, by), 14, z0, z1))
        parts.append(disc(bx, by, PAD_D / 2, z0, z1))
    for sx, sy in CORNERS:
        reach = (RD_LINE - 8) / 2 if rd else RIM_O - 4
        parts.append(bar((0, 0), (sx * reach, sy * reach), 12, z0, z1))
    for c in lugs:
        parts.append(corner_lug(c))
    f = union(parts)
    f = f - disc(0, 0, 24 if not hub_hole else hub_hole, z0 - 1, z1 + 1)     # hub ring bore
    for bx, by in BORES:
        f = f - disc(bx, by, PIN_NECK_R + 0.2, z0 - 1, z1 + 1)
    return f


def feet() -> list[Shape]:
    out = []
    for bx, by in BORES:
        out.append(disc(bx, by, FOOT_D2 / 2, *Z_FOOT) - disc(bx, by, PIN_NECK_R + 0.2, -1, 6))
    return out


def petal(k: int) -> Shape:
    """Alignment petal on diagonal k, a 40 deg strip of a revolved profile, 3 mm thick (rev C, 2026-12-10):
    a straight section at r 105 (2.5 mm inside the face window's edge at r 107.5) from the face to Z -24,
    then a 45 deg funnel to r 80 at Z -50. The funnel enters the window first (lateral capture ~±27 mm along
    each diagonal) and the straight section brings the panel within ±2.5 mm BEFORE the bore pins (18 mm long)
    reach the bosses. Rev B (a single cone, r 103 -> 79 over 47 mm) only touched the window edge for offsets
    > ~16 mm by the time the pins landed, so offsets of ~10-16 mm stalled the pins on the boss rims (found in
    the Newton contact sim, sim/grasp/insert.py). Never loaded once seated."""
    prof = [(96.0, 8.0), (105.0, 8.0), (105.0, -24.0), (81.0, -48.0), (80.0, -50.0), (78.5, -48.5), (102.0, -24.0),
            (102.0, 3.0), (96.0, 3.0)]
    p = revolve(Plane.XZ * Polygon(*prof, align=None), Axis.Z, 40)
    return Rot(0, 0, 45.0 + 90.0 * k - 20.0) * p


def standoff_xy(rd: bool = False) -> list[tuple[float, float]]:
    pts = []
    for k in range(8):
        a = math.radians(22.5 + 45 * k)
        pts.append((85 * math.cos(a), 85 * math.sin(a)))
    for k in range(4):
        for s in (-1, 1):
            x, y = 142.5, s * 62.0
            c, si = math.cos(math.pi / 2 * k), math.sin(math.pi / 2 * k)
            pts.append((x * c - y * si, x * si + y * c))
    return pts


def standoffs(rd: bool = False, skip=()) -> Shape:
    return union(disc(x, y, 4.5, Z_FRAME[1], Z_SKIN[0]) for i, (x, y) in enumerate(standoff_xy(rd)) if i not in skip)


def skin(rd: bool = False, holes=(), notches: bool = False) -> Shape:
    z0, z1 = Z_SKIN
    s = Pos(0, 0, (z0 + z1) / 2) * Box(SIDE, SIDE, z1 - z0)
    if rd:
        s = s - chamfer_cut(z0, z1)
    if notches:
        for bx, by in BORES:
            a = math.degrees(math.atan2(by, bx))
            s = s - disc(bx, by, NOTCH_R, z0 - 1, z1 + 1)
            s = s - Pos(0, 0, 0) * Rot(0, 0, a) * Pos(math.hypot(bx, by) + 15, 0, (z0 + z1) / 2) * Box(30, 2 * NOTCH_R, 6)
    for x, y, d in holes:
        s = s - disc(x, y, d / 2, z0 - 1, z1 + 1)
    return s


def decal() -> Shape:
    return Pos(0, 0, SKIN_TOP - Z_SHEET_TOP) * tag_decal()


# ---------------------------------------------------------------------------------------
# bore pins and dogs (the C15 / C19 / C20 load path, with a neck up through foot and frame pad)
def _neck(r=PIN_NECK_R):
    return Pos(0, 0, 4.0) * Cylinder(r, 8.0)


def cam_pin_body(r: float = 9.8):
    from ..concepts.c19_quarter_turn_cams import pin_body
    return pin_body(r) + (_neck() - Cylinder(3.2, 30))


def dog_pin_body(r: float = 9.8):
    from ..concepts.c15_squeeze_bore_pins import pin_body
    return pin_body(r) + _neck()


def at_bore(shape: Shape, k: int) -> Shape:
    x, y = BORES[k]
    return Pos(x, y, 0) * Rot(0, 0, math.degrees(math.atan2(y, x))) * shape


def pins(kind: str = "dog") -> list[Part]:
    make = cam_pin_body if kind == "cam" else dog_pin_body
    out = []
    for k in range(4):
        out.append(Part(f"Bore pin ({BORE_PIN_ROLES[k]}) {k+1}", at_bore(exact_pin(make, BORE_PIN_ROLES[k]), k),
                        "Al 6061-T6", "machined", C_MACH, explode=-15))
    return out


# ---------------------------------------------------------------------------------------
def base_parts(rd: bool = False, lugs=(), skin_holes=(), notches: bool = False, hub_hole: float = 0.0,
               skip_standoffs=()) -> list[Part]:
    """Skin + frame + feet + petals + standoffs + decal: everything every R design shares."""
    parts = [Part("Skin (flat cover)" if rd else "Skin", skin(rd, skin_holes, notches), "Al 5052-H32 sheet", "sheet",
                  C_SHEET, explode=60),
             Part("Back frame (Soll-E style)", frame_plate(rd, lugs, hub_hole), "Al 6061-T6", "machined", C_FRAME,
                  explode=0),
             Part("Standoff posts", standoffs(rd, skip_standoffs), "Al 6061-T6", "machined", C_LUG, explode=30)]
    for k, f in enumerate(feet()):
        parts.append(Part(f"Boss foot {k+1}", f, "PETG (FDM)", "fdm", C_FDM2, explode=-8))
    for k in range(4):
        parts.append(Part(f"Alignment petal {k+1}", petal(k), "PETG (FDM)", "fdm", C_PETAL, explode=-30))
    parts.append(Part("Fiducial decal", decal(), "Vinyl decal", "cots", C_TAG, explode=65))
    return parts


def neighbour_skins(rd: bool = False, rows=(-1, 0, 1), cols=(-1, 0, 1)) -> list[tuple]:
    """Already-installed R-series neighbours (skin + frame silhouette) for renders and videos."""
    from ..wall import C_NEIGHBOUR
    s = skin(rd)
    items = []
    for i in rows:
        for j in cols:
            if (i, j) != (0, 0):
                items.append((Pos(i * PITCH, j * PITCH, 0) * s, C_NEIGHBOUR))
    return items


def context(rd: bool = False) -> list[tuple]:
    from ..wall import context as wall_context
    return wall_context(skins=False) + neighbour_skins(rd)
