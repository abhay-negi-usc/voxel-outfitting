"""Shared pieces for panels registered on the joins between voxels (seam- or corner-centred).
The panel frame keeps the panel centre at the origin; the voxels sit at voxel.SITE_OFFSETS."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import C_FDM, C_FDM2, C_TAG, Part, STANDOFF, Z_SHEET_TOP, grasp_handle, revolve_profile, sheet_panel, tag_decal
from ..voxel import HALF, SEAM_BORES

SEAM_PIN_ANG = [0.0, 180.0]          # pin local +X points away from its own voxel's centre (toward the seam)


def skin_parts(holes=(), rects=(), handle: bool = True, decal=(72.0, -72.0), site: str = "seam") -> list[Part]:
    """Panel skin (+ fixed handle + fiducial) without the voxel-centred foot screws. On a seam the
    two edges across the seam ends pass over edge-midpoint bosses, so those flanges are left off; on a
    corner every edge midpoint has a boss pair under it, so the notches are widened to ±40 mm."""
    skin = (sheet_panel(list(holes), list(rects), skip_flanges=(0, 2), trim=12.0) if site == "seam"
            else sheet_panel(list(holes), list(rects), notch=40.0, trim=12.0))
    parts = [Part("Panel skin", skin, "Al 5052-H32 sheet", "sheet", "#a9bfd6", explode=40)]
    if handle:
        parts.append(Part("Grasp handle", grasp_handle(), "PETG (FDM)", "fdm", C_FDM, explode=90))
    parts.append(Part("Fiducial decal", tag_decal(*decal), "Vinyl decal", "cots", C_TAG, explode=45))
    return parts


def at_seam_bore(shape, k: int):
    x, y = SEAM_BORES[k]
    return Pos(x, y, 0) * Rot(0, 0, SEAM_PIN_ANG[k]) * shape


def seam_foot(pin_hole_r: float = 7.1):
    """One FDM foot spanning both seam bosses (the bridge sits above the seam joint)."""
    f = None
    for x, y in SEAM_BORES:
        c = Pos(x, y, STANDOFF / 2) * Cylinder(16.0, STANDOFF)
        f = c if f is None else f + c
    f = f + Pos(0, 0, STANDOFF / 2) * Box(2 * SEAM_BORES[1][0], 22, STANDOFF)
    for x, y in SEAM_BORES:
        f = f - Pos(x, y, STANDOFF / 2) * Cylinder(pin_hole_r, STANDOFF + 1)
    return f


def seam_corner_pads():
    """Four small pads near the panel corners, on the edge-midpoint bosses the seam panel half-covers."""
    pads = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = Pos(sx * (HALF - 9.5), sy * 132.32, STANDOFF / 2) * Box(12, 18, STANDOFF)
            pads = p if pads is None else pads + p
    return pads


def seam_feet() -> list[Part]:
    return [Part("Seam foot (both bosses)", seam_foot(), "PETG (FDM)", "fdm", C_FDM2),
            Part("Corner pads", seam_corner_pads(), "PETG (FDM)", "fdm", C_FDM2)]


# ---------------------------------------------------------------------------------------
# Rev B helpers: exact-constraint pin sets and a robot-operable mechanical release override
# ---------------------------------------------------------------------------------------
RELIEVED_R = 9.4          # Ø18.8 relieved pin: ±0.6 mm float in the Ø20 bore (vs 0.2 mm for the datum)
DIAMOND_HALF = 8.0        # diamond pin: flats at ±8 mm along the datum line, Ø19.6 lands across it
BORE_PIN_ROLES = ("round datum", "relieved", "diamond", "relieved")   # four boss bores (k = 0..3)
SEAM_PIN_ROLES = ("round datum", "diamond")                           # the two seam bosses


def exact_pin(make_pin, role: str):
    """A pin from make_pin(r=...) (modelled at the origin, local +X along the line to the datum pin)
    in its exact-constraint role: 'round datum' = full Ø19.6; 'diamond' = flats across the datum
    line (locates rotation only); 'relieved' = Ø18.8, floats ±0.6 mm (no locating duty)."""
    if role == "relieved":
        return make_pin(r=RELIEVED_R)
    p = make_pin()
    if role == "diamond":
        p = p & Pos(0, 0, -7.0) * Box(2 * DIAMOND_HALF, 60.0, 60.0)
    return p


OVERRIDE_TRAVEL = 10.0    # pull-key stroke that fully retracts the dogs / turns the lock open


def override_key(x: float, y: float, yaw: float = 0.0, z0: float = Z_SHEET_TOP, cable_to=None,
                 cable_z: float = 2.0) -> list[Part]:
    """Mechanical release override the 2F-85 can grip: a standard 31 x 31 x 12 key on a short
    spring-returned stem through the skin, pulled ~10 mm by the robot. Optional steel cable in the
    standoff gap from (cable_to) to under the key. Returns [key, cable(+stem)]."""
    key = Pos(x, y, 0) * grasp_handle(z0=z0, yaw=yaw)
    stem = Pos(x, y, (cable_z + z0) / 2) * Cylinder(1.5, z0 - cable_z)
    parts = [Part("Override pull key", key, "PETG (FDM)", "fdm", "#e74c3c", explode=95)]
    cab = stem
    if cable_to is not None:
        x0, y0 = cable_to
        L = math.hypot(x - x0, y - y0)
        a = math.degrees(math.atan2(y - y0, x - x0))
        cab = cab + Pos((x + x0) / 2, (y + y0) / 2, cable_z) * Rot(0, 0, a) * Box(L, 2.0, 2.0)
    parts.append(Part("Override cable (steel)", cab, "Steel", "cots", "#2b2b2b", explode=-8))
    return parts
