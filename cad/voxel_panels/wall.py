"""Wall presentation: the panels (and boxes) are mounted on voxel faces that form a vertical wall.

Geometry stays in the face frame (Z out of the face, toward the robot). For every visual:
  world up  = face +X      (gravity acts along face -X)
  robot     = in front of the wall, on the +Z side
So the -X edge of a panel is its bottom edge (C8's hooks drop behind the bottom strut) and
voxel_at(i, j) is row i (up), column j (along the wall).
Use these camera settings in renders and videos so every picture shows the wall the same way.
"""
from __future__ import annotations

UP = (1.0, 0.0, 0.0)                       # world vertical, in face coordinates
GRAVITY = (-1.0, 0.0, 0.0)

# render(view=..., up=UP): direction from the target toward the camera, face coordinates
HERO = (0.35, -1.15, 1.2)                  # in front of the wall, a little above and to the side
EXPLODED = (0.45, -1.45, 0.95)             # more from the side, so the stack along +Z reads
UNDERSIDE = (0.6, -1.0, -1.3)              # from behind the wall (inside the voxel)
DETAIL = (-0.45, -1.0, -0.9)               # inside the voxel, looking up at the contact
FRONT = (0.0, 0.0, 1.0)                    # straight at the wall (fiducial / face views)
BEHIND = (0.0, 0.0, -1.0)                  # from inside the voxel


def section_up(axis: str) -> tuple:
    """Up vector for a section viewed along the face X or Y axis: the wall always reads vertical.
    A Y-axis cut is a true vertical cut of the wall (up = +X); an X-axis cut is a plan cut.
    Viewed from +X / +Y (the default), the robot side (+Z) is on the right in both."""
    return UP if axis == "Y" else (0.0, -1.0, 0.0)


# video overview camera: [(position), (focal point), (view up)]
VIDEO_CAM = [(520.0, -1050.0, 1650.0), (0.0, 0.0, 70.0), UP]


C_NEIGHBOUR = "#cfd9e3"          # already-installed neighbour panels (skin only), lighter than C_SHEET


def context(rows=(-1, 0, 1), cols=(-1, 0, 1), skins: bool = True, centre: bool = False,
            site: str = "voxel") -> list[tuple]:
    """Wall context for renders: the voxels around the working voxel(s) (row i up along X, column j
    along Y) and, optionally, plain panel skins already installed on the neighbouring panel sites.
    For join-centred panels (site "seam" / "corner") the voxel grid is offset by half a pitch
    against the panel grid. Returns (shape, colour) items; the working voxel(s) are left out unless
    centre=True."""
    from build123d import Pos

    from .common import sheet_panel
    from .voxel import HALF, PITCH, SITE_OFFSETS, voxel_cell
    ox, oy = {"voxel": (0.0, 0.0), "seam": (HALF, 0.0), "corner": (HALF, HALF)}[site]
    work = {(round(x, 3), round(y, 3)) for x, y in SITE_OFFSETS[site]}
    items = []
    span = 1.6 * PITCH
    for i in range(-2, 3):
        for j in range(-2, 3):
            cx, cy = i * PITCH + ox, j * PITCH + oy
            if abs(cx) > span or abs(cy) > span or (abs(cx) > 1.1 * PITCH and abs(cy) > 1.1 * PITCH and site == "voxel"):
                continue
            if (round(cx, 3), round(cy, 3)) in work and not centre:
                continue
            items += [(Pos(cx, cy, 0) * s, "#8c8f94") for s in voxel_cell().solids()]
    if skins:
        skin = sheet_panel()
        for i in rows:
            for j in cols:
                if (i, j) != (0, 0):
                    items.append((Pos(i * PITCH, j * PITCH, 0) * skin, C_NEIGHBOUR))
    return items
