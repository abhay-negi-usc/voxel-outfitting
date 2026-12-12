"""Elements shared by several concepts: split snap noses (bore snap-fits) and locating feet."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Shape

from ..common import (C_FDM2, FOOT_D, NOSE_LOOSE_D, NOSE_TIGHT_D, STANDOFF, Part, at_bore,
                      diamond_relief, foot, pilot_nose, revolve_profile)
from ..voxel import BOSS_L

Z_CATCH = -(BOSS_L + 0.3)          # barb catch face sits 0.3 mm below the boss end face


def split_snap_nose(R: float = 9.7, h: float = 1.6, y_barb: float = 0.8,
                    lead_deg: float = 30.0, return_deg: float = 45.0, tip_r: float = 6.5,
                    core_hole: float = 0.0) -> tuple[Shape, dict]:
    """Two-leg split snap nose, modelled at the origin with local +X radial (outward) and
    legs flexing along local Y (tangential to the face edge, away from the perpendicular
    face's boss). Legs root at Z = 0 (the foot underside).

    Returns (solid, geometry dict for the force calc)."""
    rb = (R + 0.3) + y_barb                     # barb tip radius (bore radius + y)
    dz_ret = 0.0 if return_deg >= 89.9 else (rb - R) / math.tan(math.radians(return_deg))
    dz_lead = (rb - tip_r) / math.tan(math.radians(lead_deg))
    z1 = Z_CATCH - dz_ret
    z2 = z1 - 0.8                               # short land at full barb radius
    z_tip = z2 - dz_lead
    prof = [(0, 0), (R, 0), (R, Z_CATCH), (rb, z1), (rb, z2), (tip_r, z_tip), (0, z_tip)]
    body = revolve_profile(prof)
    a_c = R - h                                 # legs = |y| >= a_c
    slot = Pos(0, 0, (z_tip - 1) / 2) * Box(2 * R + 4, 2 * a_c, abs(z_tip) + 1.0)
    body = body - slot
    if core_hole > 0:
        body = body - Pos(0, 0, -20) * Cylinder(core_hole / 2, 60)
    L = abs(Z_CATCH) + dz_ret / 2 + 0.4         # root (Z=0) to barb contact region
    return body, dict(R=R, h=h, y=rb - (R + 0.3), a_c=a_c, L=L, z_tip=z_tip,
                      lead_deg=lead_deg, return_deg=return_deg)


def locating_feet(length: float = 16.0, color: str = C_FDM2) -> list[Part]:
    """Standoff feet with rigid pilot noses: bore 1 = round datum, bore 3 = diamond pin
    (opposite), bores 2 and 4 = relieved (no locating duty). Noses are FDM, one part with
    the foot; the chamfered tips give the vision-error capture range."""
    parts = []
    for k in range(4):
        f = foot(k)
        if k == 0:
            n = pilot_nose(k, NOSE_TIGHT_D, length)
            tag = "round datum"
        elif k == 2:
            n = diamond_relief(pilot_nose(k, NOSE_TIGHT_D, length), k, NOSE_TIGHT_D, length)
            tag = "diamond pin"
        else:
            n = pilot_nose(k, NOSE_LOOSE_D, length)
            tag = "relieved"
        parts.append(Part(f"Locating foot ({tag}) {k+1}", f + n, "PETG (FDM)", "fdm", color))
    return parts


def capture_range(length: float, chamfer: float = 4.0, d: float = NOSE_TIGHT_D) -> float:
    """Lateral misalignment a chamfered nose can still steer into the 20 mm bore."""
    tip_r = d / 2 - chamfer * 0.75
    return 10.0 - tip_r
