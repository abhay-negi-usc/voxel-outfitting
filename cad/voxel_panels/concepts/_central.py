"""Shared core for centre-plunger concepts (C14 push-push, C16 slam latch): a plunger in a
housing on the panel centre, and four radial latch bolts on the X/Y axes that reach under the
corner struts (stopping short of the boss behind them)."""
from __future__ import annotations

from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, extrude

from ..common import C_COTS, C_FDM2, C_MACH, Part, Z_SHEET_TOP, grasp_handle, rot_k

BOLT_W, Z_BOLT_TOP, BOLT_T = 10.0, -5.6, 4.0
TIP_LOCKED = 119.0            # under the strut (115.5-120.5), short of the boss (>= 120.9 at y = +/-5)
HOUSING_TOP = Z_SHEET_TOP + 16.0


def bolt(r_in: float, r_tip: float, bevel: float = 0.0):
    """Radial bolt along +X between r_in and r_tip; optional 45 deg bevel on the lower outer edge."""
    zb = Z_BOLT_TOP - BOLT_T
    pts = [(r_in, zb), (r_tip - bevel, zb), (r_tip, zb + bevel), (r_tip, Z_BOLT_TOP), (r_in, Z_BOLT_TOP)]
    return extrude(Plane.XZ * Polygon(*pts, align=None), amount=BOLT_W / 2, both=True)


def guides():
    """Two FDM guide brackets per bolt hanging from the sheet into the face window."""
    g = None
    for r in (55.0, 98.0):
        blk = Pos(r, 0, (Z_SHEET_TOP - 2 + (Z_BOLT_TOP - BOLT_T - 1.5)) / 2) * \
            Box(12, BOLT_W + 8, Z_SHEET_TOP - 2 - (Z_BOLT_TOP - BOLT_T - 1.5))
        slot = Pos(r, 0, Z_BOLT_TOP - BOLT_T / 2) * Box(14, BOLT_W + 0.6, BOLT_T + 0.6)
        b = blk - slot
        g = b if g is None else g + b
    return g


def bolt_parts(r_in: float, r_tip: float, bevel: float, name: str, explode: float = -20) -> list[Part]:
    out = []
    for k in range(4):
        out.append(Part(f"{name} {k+1}", rot_k(bolt(r_in, r_tip, bevel), k), "Steel", "machined", C_MACH,
                        explode=explode))
        out.append(Part(f"Bolt guides {k+1}", rot_k(guides(), k), "PETG (FDM)", "fdm", C_FDM2, explode=explode))
    return out


def housing() -> Part:
    h = Pos(0, 0, (Z_SHEET_TOP + HOUSING_TOP) / 2) * (Cylinder(18, HOUSING_TOP - Z_SHEET_TOP) - Cylinder(6.3, 60))
    return Part("Plunger housing", h, "PETG (FDM)", "fdm", C_FDM2, explode=55)


def plunger(lift: float, z_bottom: float):
    """Rod from z_bottom up to the handle seat, raised by `lift`; plus the handle on top."""
    top = HOUSING_TOP
    rod = Pos(0, 0, (z_bottom + top) / 2) * Cylinder(6, top - z_bottom)
    h = grasp_handle(z0=top)
    return Pos(0, 0, lift) * rod, Pos(0, 0, lift) * h
