"""Shared panel building blocks: sheet-metal skin, standoff feet, pilot noses, the 2F-85
grasp handle, fiducial decal, simple fastener models, and the Part/Concept containers.

All geometry is in the face frame (see voxel.py): voxel outer face at Z = 0, +Z outward.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from build123d import (Axis, Box, Compound, Cone, Cylinder, Plane, Polygon, Pos, Rot,
                       Shape, extrude, revolve)

from .voxel import BORE_D, BORES, PITCH

# ---------------------------------------------------------------------------------------
# Panel parameters
# ---------------------------------------------------------------------------------------
SHEET_T = 2.0              # 5052-H32 aluminium sheet thickness
EDGE_GAP = 1.0             # clearance to the lattice-cell boundary on each side
STANDOFF = 4.0             # foot height: sheet underside sits this far above the voxel face
FLANGE_H = 8.0             # bent return flange, measured from the sheet top (0 = flat sheet)
FLANGE_NOTCH = 15.0        # half-width of flange notch at each edge midpoint (voxel corners)
# Panel side chosen so panels on perpendicular faces at a concave (inside) corner never
# overlap: each panel stays inside its own cell minus (sheet + gap).
SIDE = PITCH - 2 * (SHEET_T + EDGE_GAP)
Z_SHEET_BOT = STANDOFF
Z_SHEET_TOP = STANDOFF + SHEET_T

FOOT_D = 32.0              # standoff foot diameter (centred on each boss bore)
NOSE_TIGHT_D = BORE_D - 0.4    # locating nose: 0.2 mm radial clearance
NOSE_LOOSE_D = BORE_D - 2.0    # relieved nose on the two non-datum bores

# 2F-85 grasp interface, the same on every robot-operated feature: a low "grasp key" gripped by
# custom PEG-LOCK fingertips (rev C, 2026-12-10). Each fingertip carries two hardened Ø4 dowel pegs
# (13 mm apart, 4 mm proud) that drop into chamfered, reamed Ø4.1 sockets in the key's grip faces as the jaw
# closes; side cheeks on the key centre the fingertip first (lead-in). The grasp is then form-closed
# by the pegs in shear: push/pull, lateral shear, twist and, above all, the tipping moment from a load
# at the far corner of a 300 mm panel are carried by pegs bearing in their sockets, not by friction.
# Straight pegs put no opening force on the jaw, so only opening the gripper releases the part.
# (Rev B used a V-rib in a V-groove: a V cams the fingers open, so it was friction-limited.)
PAD_W, PAD_L, PAD_T = 22.0, 37.5, 6.35     # standard Robotiq pad (reference: Robotiq ROS description)
FT_W, FT_L, FT_T = 22.0, 20.0, 8.0         # custom fingertip: width, length (along approach), thickness
FT_BELOW = 6.0                             # fingertip end below the grip point (the peg axis)
KEY_JAW = 24.0                             # distance between the two grip faces = jaw when gripped
KEY_H = 12.0                               # key height above its mounting face
KEY_RIB_Z = 6.5                            # grip point (peg axis) above the key base (name kept from rev B)
PEG_D, PEG_L, PEG_Y = 4.0, 4.0, 6.5        # fingertip dowel pegs: diameter, protrusion, +/- offset across the tip
SOCKET_D, SOCKET_DEPTH, SOCKET_CHAMFER = 4.1, 4.6, 0.5   # key-face sockets, reamed (0.05 mm radial clearance; steel-bushed in FDM keys)
GRIP_OPEN_MIN = 2 * PEG_L + 2.0            # jaw must open at least this much beyond the grip jaw to clear the pegs
CHEEK_H = 3.5                              # cheek protrusion beyond the grip face (< fingertip thickness)
CHEEK_GAP = FT_W + 1.0                     # pocket between the cheeks (fingertip width + clearance)
KEY_DEPTH = CHEEK_GAP + 2 * 4.0            # key size along the fingertip width
HANDLE_JAW = KEY_JAW
HANDLE_DEPTH = KEY_DEPTH
HANDLE_TOTAL_H = KEY_H
# squeeze tabs (C7/C15-type grasp actuation) carry the same key face on their outer side
TAB_H = 14.0
TAB_Z0 = Z_SHEET_TOP + 2.0
TAB_GRIP_Z = TAB_Z0 + KEY_RIB_Z
# legacy spool dimensions (no longer used for geometry)
HANDLE_GROOVE, HANDLE_LIP, HANDLE_BASE_H, HANDLE_CAP_H = PAD_L + 2.5, 4.0, 4.0, 5.0

# palette
C_SHEET = "#a9bfd6"
C_FDM = "#f0a030"
C_FDM2 = "#4fa3a5"
C_MACH = "#c8c8cc"
C_COTS = "#55585e"
C_RUBBER = "#2b2b2b"
C_TAG = "#151515"


# ---------------------------------------------------------------------------------------
# Containers
# ---------------------------------------------------------------------------------------
@dataclass
class Part:
    name: str
    shape: Shape
    material: str
    kind: str                     # sheet | fdm | machined | cots
    color: str
    explode: float = 0.0          # extra +Z offset in the exploded view
    rigid: bool = True            # False -> compliant element, skipped in rigid sweep checks
    intended_contact: bool = False  # True -> designed interference (detent, preload)
    qty: int = 1


@dataclass
class Concept:
    key: str
    title: str
    parts: list[Part]                       # installed + locked state
    states: dict[str, list[Part]] = field(default_factory=dict)  # e.g. {"insert": [...]}
    info: dict = field(default_factory=dict)
    section: tuple = ("XZ", (BORES[0][0], 0.0), 60.0)  # (plane, focus xy, half-width)
    grasp: list[tuple] = field(default_factory=list)   # gripper poses for renders
    sweep_state: str | None = None          # which state to use for insertion sweep
    path: list | None = None                # optional non-straight insertion path: callables shape->shape
    site: str = "voxel"                     # registration: "voxel" (centred on one face), "seam" (straddles
                                            # two voxels, seam along Y at x = 0), "corner" (four voxels)

    def compound(self, state: str | None = None) -> Compound:
        parts = self.states.get(state, self.parts) if state else self.parts
        return Compound([p.shape for p in parts])

    def bom(self) -> list[dict]:
        rows: dict[tuple, dict] = {}
        for p in self.parts:
            base = p.name.rstrip("0123456789 _-")
            k = (base, p.material, p.kind)
            rows.setdefault(k, {"part": base, "material": p.material, "kind": p.kind,
                                "qty": 0, "mass_g": 0.0})
            rows[k]["qty"] += p.qty
            rows[k]["mass_g"] += p.shape.volume * DENSITY.get(p.material.split(" (")[0], 1.2e-3)
        return list(rows.values())


DENSITY = {  # g/mm^3
    "Al 5052-H32 sheet": 2.68e-3, "Al 6061-T6": 2.70e-3, "PETG": 1.27e-3, "PA12": 1.01e-3,
    "Steel": 7.85e-3, "Stainless": 8.0e-3, "Bronze": 8.8e-3, "Vinyl decal": 1.4e-3,
    "COTS latch": 2.0e-3, "Acetal": 1.41e-3, "TPU 95A": 1.21e-3, "Electronics": 1.8e-3,
    # C17 skin is 1.0 mm 301 stainless in practice; modelled at the shared 2 mm, so half density
    "Stainless 301 sheet": 4.0e-3,
}


# ---------------------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------------------
def at_bore(shape: Shape, k: int) -> Shape:
    """Place a shape modelled at the origin (local +X = radial outward from face centre)
    onto bore k, rotating so local +X points radially outward."""
    x, y = BORES[k]
    ang = math.degrees(math.atan2(y, x))
    return Pos(x, y, 0) * Rot(0, 0, ang) * shape


def rot_k(shape: Shape, k: int) -> Shape:
    """Rotate a shape by k*90 deg about the face normal (4-fold pattern)."""
    return Rot(0, 0, 90 * k) * shape


def sheet_panel(holes: list[tuple[float, float, float]] = (),
                rects: list[tuple[float, float, float, float, float]] = (),
                skip_flanges: tuple[int, ...] = (), notch: float = FLANGE_NOTCH, trim: float = 0.0) -> Shape:
    """Laser-cut + bent 5052 panel: square skin with four return flanges (notched at the
    edge midpoints to clear the voxel's face corners) and the given through holes
    [(x, y, diameter)]."""
    half = SIDE / 2
    t = SHEET_T
    skin = Pos(0, 0, Z_SHEET_BOT + t / 2) * Box(SIDE, SIDE, t)
    if FLANGE_H > 0:
        zf_top, zf_bot = Z_SHEET_TOP, Z_SHEET_TOP - FLANGE_H
        flen = SIDE - 2 * (t + 0.5) - 2 * trim          # corner relief (+ optional end trim)
        fl = Pos(half - t / 2, 0, (zf_top + zf_bot) / 2) * Box(t, flen, FLANGE_H)
        fl = fl - Pos(half - t / 2, 0, (zf_top + zf_bot) / 2) * Box(t * 3, 2 * notch,
                                                                    FLANGE_H + 1)
        for k in range(4):
            if k not in skip_flanges:          # k: 0 = +X edge, 1 = +Y, 2 = -X, 3 = -Y
                skin = skin + rot_k(fl, k)
    for x, y, d in holes:
        skin = skin - Pos(x, y, Z_SHEET_BOT + t / 2) * Cylinder(d / 2, t * 3)
    for x, y, w, h, ang in rects:                       # (cx, cy, size_x, size_y, yaw)
        skin = skin - Pos(x, y, Z_SHEET_BOT + t / 2) * Rot(0, 0, ang) * Box(w, h, t * 3)
    return skin


def foot(k: int, screw_holes: bool = True) -> Shape:
    """FDM standoff foot under the sheet, centred on bore k. Bears on the boss end face,
    the corner strut and the frame corner (all coplanar at Z = 0)."""
    f = Pos(0, 0, STANDOFF / 2) * Cylinder(FOOT_D / 2, STANDOFF)
    if screw_holes:
        for s in (-1, 1):
            f = f - Pos(0, s * 11.0, STANDOFF / 2) * Cylinder(2.0, STANDOFF + 1)  # M3 insert
    return at_bore(f, k)


def foot_screw_heads(k: int) -> list[Shape]:
    """M3 button-head screws from the outside into heat-set inserts in the foot."""
    out = []
    for s in (-1, 1):
        h = Pos(0, s * 11.0, Z_SHEET_TOP + 0.8) * Cylinder(2.85, 1.65)
        out.append(at_bore(h, k))
    return out


def pilot_nose(k: int, d: float, length: float, chamfer: float = 4.0) -> Shape:
    """Rigid locating nose hanging from the foot into bore k: cylinder + conical lead-in."""
    body_len = length - chamfer
    body = Pos(0, 0, -body_len / 2) * Cylinder(d / 2, body_len)
    tip = Pos(0, 0, -body_len - chamfer / 2) * Cone(d / 2, d / 2 - chamfer * 0.75, chamfer)
    return at_bore(body + tip, k)


def diamond_relief(nose: Shape, k: int, d: float, length: float) -> Shape:
    """Turn a round nose into a 'diamond' pin: keep contact only tangentially (perpendicular
    to the line joining the two datum bores) so the pair is not over-constrained."""
    keep = Box(6.0, d + 2, length * 2 + 4)                  # thin tangential band
    return nose & at_bore(Pos(0, 0, -length / 2) * keep, k)


def key_face(jaw: float, z0: float, h: float, depth: float = KEY_DEPTH) -> Shape:
    """Side cheeks on the +X grip face (at x = jaw/2) of a key or tab whose base is at z0. The face itself
    is flat; subtract face_sockets(jaw, z0) from the key/tab body for the peg sockets."""
    xa, xb = jaw / 2, jaw / 2 + CHEEK_H
    y0, y1 = CHEEK_GAP / 2, depth / 2
    face = None
    for sy in (-1, 1):                       # cheeks, chamfered on the pocket side as a lead-in
        pts = [(xa, sy * y0), (xb, sy * (y0 + 1.5)), (xb, sy * y1), (xa, sy * y1)]
        if sy < 0:
            pts = pts[::-1]
        c = Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), h)
        face = c if face is None else face + c
    return face


def face_sockets(jaw: float, z0: float) -> Shape:
    """Cutter for the two peg sockets in the +X grip face (at x = jaw/2) of a key or tab with base z0:
    Ø4.3 x 4.6 deep, 0.5 mm x 45° lead-in chamfer, at y = +/-PEG_Y on the grip height."""
    zr = z0 + KEY_RIB_Z
    xa = jaw / 2
    cut = None
    for y in (-PEG_Y, PEG_Y):
        bore = Pos(xa - SOCKET_DEPTH / 2 + 0.25, y, zr) * Rot(0, 90, 0) * Cylinder(SOCKET_D / 2, SOCKET_DEPTH + 0.5)
        cham = Pos(xa - SOCKET_CHAMFER / 2 + 0.25, y, zr) * Rot(0, 90, 0) * Cone(
            SOCKET_D / 2, SOCKET_D / 2 + SOCKET_CHAMFER + 0.25, SOCKET_CHAMFER + 0.5)
        c = bore + cham
        cut = c if cut is None else cut + c
    return cut


def key_sockets(jaw: float, z0: float) -> Shape:
    """Peg sockets in both grip faces (x = +/- jaw/2)."""
    return face_sockets(jaw, z0) + Rot(0, 0, 180) * face_sockets(jaw, z0)


def grasp_handle(z0: float = Z_SHEET_TOP, yaw: float = 0.0) -> Shape:
    """Standard grasp key (12 mm tall): the fingertips close along local X onto the faces at
    x = +/- KEY_JAW/2, between the cheeks, their dowel pegs entering the face sockets."""
    core = Pos(0, 0, z0 + KEY_H / 2) * Box(KEY_JAW, KEY_DEPTH, KEY_H)
    f = key_face(KEY_JAW, z0, KEY_H)
    k = core + f + Rot(0, 0, 180) * f - key_sockets(KEY_JAW, z0)
    return Rot(0, 0, yaw) * k


def handle_center_z(z0: float = Z_SHEET_TOP) -> float:
    """Grip point (fingertip peg axis) of a key whose base is at z0."""
    return z0 + KEY_RIB_Z


def tag_decal(cx: float = 72.0, cy: float = -72.0, size: float = 60.0) -> Shape:
    """Stylised AprilTag (tag36h11-style) decal on the panel's outer face for D415 pose
    verification after install. Black border + coarse bit pattern, 0.2 mm thick."""
    z = Z_SHEET_TOP + 0.1
    cell = size / 8
    bits = ["11111111", "10110101", "11001001", "10111011", "11010011", "10011101",
            "11100101", "11111111"]
    shapes = []
    for r, row in enumerate(bits):
        for c, b in enumerate(row):
            if b == "1":
                x = cx - size / 2 + (c + 0.5) * cell
                y = cy + size / 2 - (r + 0.5) * cell
                shapes.append(Pos(x, y, z) * Box(cell, cell, 0.2))
    out = shapes[0]
    for s in shapes[1:]:
        out = out + s
    return out


def revolve_profile(pts: list[tuple[float, float]]) -> Shape:
    """Revolve an (r, z) profile about the Z axis (closed polygon, r >= 0)."""
    prof = Polygon(*pts, align=None)
    return revolve(Plane.XZ * prof, Axis.Z, 360)


def common_parts(handle: bool = True, tag: bool = True, feet: bool = True,
                 extra_holes: list[tuple[float, float, float]] = (),
                 rects: list[tuple[float, float, float, float, float]] = (),
                 skip_flanges: tuple[int, ...] = (), handle_yaw: float = 0.0) -> list[Part]:
    """Sheet skin + 4 standoff feet (+ screws) + optional grasp handle (turned by handle_yaw) + fiducial decal."""
    holes = [(0.0, 0.0, 6.0)] if handle else []            # handle screw (M5) clearance
    for k in range(4):
        x, y = BORES[k]
        for s in (-1, 1):  # foot screws
            ang = math.atan2(y, x)
            holes.append((x - s * 11.0 * math.sin(ang), y + s * 11.0 * math.cos(ang), 3.4))
    holes += list(extra_holes)
    parts = [Part("Panel skin", sheet_panel(holes, rects, skip_flanges), "Al 5052-H32 sheet", "sheet",
                  C_SHEET, explode=40)]
    for k in range(4):
        if feet:
            parts.append(Part(f"Standoff foot {k+1}", foot(k), "PETG (FDM)", "fdm", C_FDM2,
                              explode=0))
        for i, s in enumerate(foot_screw_heads(k)):
            parts.append(Part(f"M3 button screw {2*k+i+1}", s, "Steel", "cots", C_COTS,
                              explode=70))
    if handle:
        parts.append(Part("Grasp handle", grasp_handle(yaw=handle_yaw), "PETG (FDM)", "fdm", C_FDM,
                          explode=90))
    if tag:
        parts.append(Part("Fiducial decal", tag_decal(), "Vinyl decal", "cots", C_TAG,
                          explode=45))
    return parts
