"""Visual-only Robotiq 2F-85 on the iiwa flange, with the wrist D415.

Concept-level model of the real gripper's look and kinematics, NOT vendor CAD:
  * black housing with rounded shoulders on a round coupling, iiwa media flange above;
  * per finger, the 2F-85 parallel four-bar: an outer (driver) knuckle in bare aluminium and an
    inner knuckle in black, both pivoting in the housing and both pinned to the inner finger, which
    stays vertical and carries the fingertip, so the tips move on an arc and stay parallel;
  * 85 mm stroke; four-bar link length 57 mm (Robotiq 2F-85 kinematics, approx.);
  * custom peg-lock fingertips 22 x 20 x 8 mm (replacing the standard 22 x 37.5 x 6.35 mm pads), each
    with two hardened Ø4 dowel pegs 4 mm proud that enter the grasp key's face sockets; D415 body 99 x 23 x 20 mm.
Swap in the vendor STEP for any real clearance study.

Frame: origin at the grip point (the peg axis on the key face centre line) with the jaw at HANDLE_JAW; the tool points
down (-Z); the jaw closes along X. The housing is fixed in this frame: opening the jaw swings the
knuckles out and lifts the tips on their arc (about 10 mm at full stroke), as on the real gripper.
"""
from __future__ import annotations

import math

import numpy as np
from build123d import (Axis, Box, Cone, Cylinder, Location, Plane, Polygon, Pos, Rot, Shape, extrude,
                       fillet)

from .common import FT_BELOW, FT_L, FT_T, FT_W, HANDLE_JAW, PEG_D, PEG_L, PEG_Y

C_GRIP = "#2b2d31"        # housing, inner knuckles, inner fingers (black)
C_METAL = "#a3a7ab"       # outer knuckles (bare aluminium)
C_COUPLING = "#55585d"    # coupling ring
C_PAD = "#111111"         # custom peg-lock fingertips (kept unique: close-ups filter on it)
C_PEG = "#d9dce0"         # hardened dowel pegs on the fingertips (also unique)
C_ARM = "#e8e8e8"
C_CAM = "#6d6f73"

STROKE = 85.0
LINK_L = 57.0                       # four-bar link length (pivot to pivot)
TIP_A = 14.0                        # inner distal pin: outboard of the fingertip's grip face
TIP_Z = 40.0                        # inner distal pin: height above the grip point
PIV_X = 24.0                        # inner proximal pin: |x| in the housing
OUT_DX, OUT_DZ = 17.0, -6.0         # outer pins relative to the inner pins (both ends: parallelogram)
FINGER_Y = 24.0                     # inner finger / knuckle width
GROUPS = ("body", "L", "R", "Li", "Lo", "Ri", "Ro")


def _phi(jaw: float) -> float:
    """Knuckle angle from vertical (rad), positive = swung outward."""
    jaw = min(max(jaw, 0.0), STROKE)
    return math.asin((jaw / 2 + TIP_A - PIV_X) / LINK_L)


PIV_Z = TIP_Z + LINK_L * math.cos(_phi(HANDLE_JAW))     # housing pin height (fixed in the frame)


def tip_lift(jaw: float) -> float:
    """Height of the tips above their HANDLE_JAW position (they ride the four-bar arc)."""
    return LINK_L * (math.cos(_phi(HANDLE_JAW)) - math.cos(_phi(jaw)))


def _pivots(s: int) -> dict[str, tuple[float, float]]:
    return {"i": (s * PIV_X, PIV_Z), "o": (s * (PIV_X + OUT_DX), PIV_Z + OUT_DZ)}


def group_mats(jaw: float) -> dict[str, np.ndarray]:
    """4x4 pose of each part group at `jaw`, relative to gripper_local()'s reference geometry
    (tips at jaw 0 on the grip level, knuckles hanging vertically)."""
    out = {"body": np.eye(4)}
    phi, dz = _phi(jaw), tip_lift(jaw)
    for s, k in ((-1, "L"), (1, "R")):
        m = np.eye(4)
        m[:3, 3] = (s * jaw / 2, 0.0, dz)
        out[k] = m
        b = -s * phi                                  # rotation about +Y swinging the link outward
        c, sn = math.cos(b), math.sin(b)
        R = np.eye(4)
        R[0, 0], R[0, 2], R[2, 0], R[2, 2] = c, sn, -sn, c
        for kk, (px, pz) in _pivots(s).items():
            Tp, Tm = np.eye(4), np.eye(4)
            Tp[:3, 3], Tm[:3, 3] = (px, 0, pz), (-px, 0, -pz)
            out[k + kk] = Tp @ R @ Tm
    return out


def _fingertip(s: int):
    """Custom peg-lock fingertip on finger side s (grip face at x = 0 when the jaw is 0)."""
    tip = Pos(FT_T / 2, 0, FT_L / 2 - FT_BELOW) * Box(FT_T, FT_W, FT_L)
    return tip if s > 0 else Rot(0, 0, 180) * tip


def _pegs(s: int):
    """Two Ø4 hardened dowel pegs, 4 mm proud of the grip face, 0.6 mm lead-in chamfer at the tip."""
    out = None
    for y in (-PEG_Y, PEG_Y):
        body = Pos(-(PEG_L - 0.6) / 2 + 0.3, y, 0) * Rot(0, 90, 0) * Cylinder(PEG_D / 2, PEG_L - 0.6 + 0.6)
        nose = Pos(-PEG_L + 0.3, y, 0) * Rot(0, 90, 0) * Cone(PEG_D / 2 - 0.6, PEG_D / 2, 0.6)
        p = body + nose
        out = p if out is None else out + p
    return out if s > 0 else Rot(0, 0, 180) * out


def _inner_finger(s: int):
    """The 2F-85 inner finger: a vertical bar behind the fingertip that kinks outward at the top
    to carry both distal pins (built for s = +1, mirrored for s = -1)."""
    a, z = TIP_A, TIP_Z
    pts = [(FT_T, -FT_BELOW), (FT_T + 9, -FT_BELOW), (FT_T + 9, 16), (a + OUT_DX + 7, z + OUT_DZ - 5),
           (a + OUT_DX + 7, z + OUT_DZ + 5), (a + 6, z + 7), (FT_T, z + 7)]
    f = extrude(Plane.XZ * Polygon(*pts, align=None), amount=FINGER_Y / 2, both=True)
    for px, pz in ((a, z), (a + OUT_DX, z + OUT_DZ)):           # pin bosses
        f = f + Pos(px, 0, pz) * Rot(90, 0, 0) * Cylinder(5.5, FINGER_Y + 3)
    return f if s > 0 else Rot(0, 0, 180) * f


def _link(px: float, pz: float, width: float, depth: float):
    """A knuckle hanging straight down from pin (px, pz), rounded at both pins."""
    bar = Pos(px, 0, pz - LINK_L / 2) * Box(width, depth, LINK_L)
    for zz in (pz, pz - LINK_L):
        bar = bar + Pos(px, 0, zz) * Rot(90, 0, 0) * Cylinder(width / 2, depth)
    return bar


def _housing():
    """Black housing: rounded shoulders in the front view, a palm under it with slots the
    knuckles swing in, the round coupling and the iiwa flange on top, D415 on a bracket."""
    z0 = PIV_Z - 8                                   # housing underside (the knuckle pins sit just above)
    h, w, d = 62.0, 88.0, 64.0
    body = Pos(0, 0, z0 + h / 2) * Box(w, d, h)
    try:
        body = fillet(body.edges().filter_by(Axis.Y).group_by(Axis.Z)[-1], 20)
        body = fillet(body.edges().filter_by(Axis.Z), 9)
    except Exception:                                # keep the plain box if OCC refuses a fillet
        pass
    for s in (-1, 1):                                # knuckle slots in the underside
        body = body - Pos(s * (PIV_X + OUT_DX / 2), 0, z0 + 6) * Box(OUT_DX + 18, FINGER_Y + 6, 28)
    palm = Pos(0, 0, z0 - 3) * Box(2 * PIV_X - 16, 44, 6)
    zc = z0 + h
    parts = [(body, C_GRIP), (palm, C_GRIP),
             (Pos(0, 0, zc + 4) * Cylinder(37.5, 8), C_COUPLING),
             (Pos(0, 0, zc + 10) * Cylinder(33, 4), C_GRIP),
             (Pos(0, 0, zc + 12 + 22) * Cylinder(44, 44), C_ARM),               # iiwa A7 media flange
             (Pos(0, 58, zc + 12 + 8) * Box(99, 20, 23), C_CAM),                # D415
             (Pos(0, 42, zc + 12 + 8) * Box(30, 16, 12), C_CAM)]                # bracket
    for s in (-1, 1):                                # pin heads: inner pins through the housing faces,
        for kk, (px, pz) in _pivots(s).items():      # outer pins inside the knuckle slots
            parts.append((Pos(px, 0, pz) * Rot(90, 0, 0) * Cylinder(4.5, d + 2 if kk == "i" else FINGER_Y + 10),
                          C_METAL))
    return parts


def gripper_local() -> dict[str, list[tuple[Shape, str]]]:
    """Reference geometry, one list per part group (GROUPS): 'body' (housing, coupling, flange,
    camera), 'L'/'R' (inner finger + fingertip, jaw 0, tips on the grip level) and the knuckles
    'Li','Lo','Ri','Ro' hanging vertically from their housing pins. Pose each group with
    group_mats(jaw)."""
    out = {k: [] for k in GROUPS}
    out["body"] = _housing()
    for s, k in ((-1, "L"), (1, "R")):
        out[k] = [(_inner_finger(s), C_GRIP), (_fingertip(s), C_PAD), (_pegs(s), C_PEG)]
        piv = _pivots(s)
        out[k + "o"] = [(_link(*piv["o"], 10.0, FINGER_Y + 4), C_METAL)]
        out[k + "i"] = [(_link(*piv["i"], 9.0, FINGER_Y - 6), C_GRIP)]
    return out


def _location(m: np.ndarray) -> Location:
    """build123d Location from a rigid 4x4 (rotation about Y + translation only, as group_mats)."""
    ang = math.degrees(math.atan2(m[0, 2], m[0, 0]))
    return Pos(*m[:3, 3]) * Rot(0, ang, 0)


def gripper_2f85(jaw: float, center: tuple[float, float, float], yaw: float = 0.0,
                 approach_tilt: float = 0.0) -> list[tuple[Shape, str]]:
    """Gripper at `jaw` mm between the fingertips' grip faces, closing along local X, tool pointing
    down (-Z). `center` is the grip point at HANDLE_JAW (the groove centre on the grasp key).
    Returns (shape, colour) pairs."""
    loc, mats = gripper_local(), group_mats(jaw)
    place = Pos(*center) * Rot(0, 0, yaw) * Rot(approach_tilt, 0, 0)
    return [(place * (_location(mats[k]) * shp), col) for k in GROUPS for shp, col in loc[k]]
