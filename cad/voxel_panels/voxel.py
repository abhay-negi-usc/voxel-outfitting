"""Hex Box voxel interface geometry, expressed in the *face frame*.

Face frame (used by every panel concept):
  origin  = centre of the exposed voxel face, on its outer surface
  +Z      = outward face normal (toward the robot / panel)
  X, Y    = along the cube edges of the voxel
  Z < 0   = inside the voxel

Source geometry: assets/Hex Box Cell.step (6 x Hex Box Frame). In that file +Y is up,
the top face's outer surface is at Y = 305.75 and the cube axes are the XZ diagonals.
All constants below were measured from the STEP files (see measure() for the checks).
"""
from __future__ import annotations

import math
from functools import lru_cache
from pathlib import Path

from build123d import Box, Compound, Plane, Pos, Shape, import_step

REPO = Path(__file__).resolve().parents[2]
CELL_STEP = REPO / "assets" / "Hex Box Cell.step"

# ---- measured voxel constants (mm) -------------------------------------------------
PITCH = 308.25            # outer face to outer face (lattice pitch)
HALF = PITCH / 2
BAR = 5.0                 # frame bars are 5 x 5 mm; they occupy Z in [-5, 0]
BORE_D = 20.0             # boss through-bore
BOSS_OD = 25.0
BOSS_L = 10.0             # boss protrudes inward: Z in [-10, 0]
BORE_OFFSET = 132.32      # bore centre distance from face centre along X / Y
DIAMOND_IN = 152.03       # frame square is a diamond in the face frame: |x|+|y| of inner edge
DIAMOND_OUT = 159.10      # ... and of outer edge (corners truncated at |x| or |y| = HALF)
STRUT_IN = 115.5          # corner strut (parallel to the cube edge), inner edge |x| (or |y|)
STRUT_OUT = 120.5         # ... outer edge

BORES = [(BORE_OFFSET, 0.0), (0.0, BORE_OFFSET), (-BORE_OFFSET, 0.0), (0.0, -BORE_OFFSET)]

# Plane whose local coordinates are the face frame (built from the cell file's frame).
FACE_PLANE = Plane(origin=(0, 305.75, 0), x_dir=(1, 0, 1), z_dir=(0, 1, 0))


@lru_cache(maxsize=1)
def voxel_cell() -> Compound:
    """The full voxel (6 face frames) in the face frame; exposed face on top at Z = 0."""
    cell = import_step(str(CELL_STEP))
    return Compound(FACE_PLANE.to_local_coords(cell).solids())


def exposed_face() -> Shape:
    """Only the exposed (top) face frame solid."""
    return max(voxel_cell().solids(), key=lambda s: s.bounding_box().center().Z)


def voxel_at(i: int, j: int, k: int = 0) -> Compound:
    """A voxel translated by lattice indices (i, j, k); k = -1 is the layer below."""
    return Pos(i * PITCH, j * PITCH, k * PITCH) * voxel_cell()


def opening_radius(theta_rad: float) -> float:
    """Plan-view radius of the open window in the face centre (inside diamond bars and
    inside the corner struts) along direction theta. Used to size parts that must drop
    through the face."""
    c, s = abs(math.cos(theta_rad)), abs(math.sin(theta_rad))
    r_diamond = DIAMOND_IN / (c + s)
    r_strut = min(STRUT_IN / c if c > 1e-9 else 1e9, STRUT_IN / s if s > 1e-9 else 1e9)
    return min(r_diamond, r_strut)


def measure() -> dict:
    """Re-derive the key constants from the STEP so drift is caught (used by tests/build)."""
    face = exposed_face()
    bb = face.bounding_box()
    out = {"face_z": (round(bb.min.Z, 2), round(bb.max.Z, 2)),
           "face_xy_halfspan": round(bb.max.X, 2)}
    # bore check: a slim probe down each bore axis must not hit material
    hits = []
    for x, y in BORES:
        probe = Pos(x, y, -5) * Box(BORE_D - 0.6, 0.6, 12)
        hits.append(round((face & probe).volume, 3) if face.intersect(probe) else 0.0)
    out["bore_probe_overlap_mm3"] = hits
    # strut check: slab along Y=20 through the +X corner region
    slab = face & (Pos(118, 20, -2.5) * Box(20, 0.4, 5))
    sb = slab.bounding_box()
    out["strut_x_at_y20"] = (round(sb.min.X, 2), round(sb.max.X, 2))
    return out


if __name__ == "__main__":
    print(measure())


# ---- registration on the joins between voxels ----------------------------------------------
# A panel can also be centred on a SEAM (it straddles a lower and an upper voxel; the seam is the
# line x = 0 of the panel frame, voxel centres at x = -/+HALF) or on a 4-voxel CORNER (voxel centres
# at (+/-HALF, +/-HALF)). Coordinates below are in that panel frame.
SITE_OFFSETS = {"voxel": [(0.0, 0.0)], "seam": [(-HALF, 0.0), (HALF, 0.0)],
                "corner": [(-HALF, -HALF), (HALF, -HALF), (-HALF, HALF), (HALF, HALF)]}
SEAM_GAP = HALF - BORE_OFFSET           # 21.8: a seam boss sits this far from the seam line
SEAM_BORES = [(-SEAM_GAP, 0.0), (SEAM_GAP, 0.0)]   # the two bosses under a seam-centred panel
CORNER_BAR_OUT = 2 * HALF - DIAMOND_OUT  # |x|+|y| of the window edge around a 4-voxel corner (149.15)
CORNER_BAR_IN = 2 * HALF - DIAMOND_IN    # |x|+|y| of the far edge of those four diamond bars (156.2)


def site_voxels(site: str = "voxel") -> list:
    """Solids of the voxels a panel at this registration sits on, in the panel frame."""
    if site == "voxel":
        return list(voxel_cell().solids())
    return [Pos(x, y, 0) * s for x, y in SITE_OFFSETS[site] for s in voxel_cell().solids()]


def site_faces(site: str = "voxel") -> list:
    """Only the exposed face frames of those voxels."""
    f = exposed_face()
    return [Pos(x, y, 0) * f for x, y in SITE_OFFSETS[site]]
