"""C6 - Bimanual quarter-turn compression latches (COTS), behind the corner struts.

Arm 1 holds and seats the panel by its handle. Arm 2 turns four wing-knob quarter-turn
compression latches by 90 deg; each cam arm swings under a corner strut beside a boss and
draws the panel down."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import (grasp_handle, C_COTS, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, common_parts,
                      handle_center_z, rot_k)
from ..snapfit import frame_bar_capacity
from ._shared import capture_range, locating_feet

P_LATCH = (103.0, 22.0)
ARM_L, ARM_W, ARM_T = 22.0, 9.0, 3.0
C_LATCH, C_KNOB = "#7b7d80", "#1d1f22"


def latch_local(angle: float, z_arm_top: float) -> dict:
    """Quarter-turn compression latch at the origin; cam arm/wing point along `angle`."""
    bezel = Pos(0, 0, Z_SHEET_TOP + 0.75) * Cylinder(10.0, 1.5)
    body = Pos(0, 0, (-3.0 + Z_SHEET_TOP) / 2) * Cylinder(8.0, Z_SHEET_TOP + 3.0)
    nut = Pos(0, 0, 2.25) * Cylinder(12.0, 3.5, ) - Cylinder(8.1, 10)
    knob = Pos(0, 0, Z_SHEET_TOP + 2.5) * Cylinder(8.0, 2.0)
    wing = grasp_handle(z0=Z_SHEET_TOP + 3.5)                              # standard grasp key
    shaft = Pos(0, 0, (z_arm_top - 3.0) / 2) * Cylinder(4.0, abs(z_arm_top) + 3.0)
    arm = Pos(ARM_L / 2, 0, z_arm_top - ARM_T / 2) * Box(ARM_L, ARM_W, ARM_T)
    arm = arm + Pos(0, 0, z_arm_top - ARM_T / 2) * Cylinder(7.0, ARM_T)
    r = Rot(0, 0, angle)
    return dict(body=bezel + body, nut=nut, knob=r * (knob + wing), cam=r * (shaft + arm))


def latch_parts(locked: bool) -> list[Part]:
    angle = 0.0 if locked else -90.0
    z_arm = -5.0 if locked else -6.0          # compression latch lifts the cam 1 mm on locking
    parts = []
    for k in range(4):
        l = latch_local(angle, z_arm)
        place = lambda s: rot_k(Pos(P_LATCH[0], P_LATCH[1], 0) * s, k)
        parts.append(Part(f"Quarter-turn latch body {k+1}", place(l["body"]), "COTS latch", "cots",
                          C_LATCH, explode=30))
        parts.append(Part(f"Latch panel nut {k+1}", place(l["nut"]), "COTS latch", "cots", C_LATCH,
                          explode=10))
        parts.append(Part(f"Wing knob {k+1}", place(l["knob"]), "COTS latch", "cots", C_KNOB,
                          explode=55))
        parts.append(Part(f"Cam arm {k+1}", place(l["cam"]), "COTS latch", "cots", "#a3a6aa",
                          explode=-15, intended_contact=locked))
    return parts


def build() -> Concept:
    holes = []
    for k in range(4):
        c, s = math.cos(math.pi / 2 * k), math.sin(math.pi / 2 * k)
        holes.append((P_LATCH[0] * c - P_LATCH[1] * s, P_LATCH[0] * s + P_LATCH[1] * c, 16.4))
    base = common_parts(feet=False, extra_holes=holes) + locating_feet(length=14.0)
    locked = base + latch_parts(True)
    insert = base + latch_parts(False)
    bar = frame_bar_capacity(load_N=60.0, span=29.5, a=14.5)
    info = dict(
        short="Bimanual quarter-turn latches",
        family="COTS fastener (active, second arm)",
        tagline="Arm 1 holds the panel, arm 2 turns four wing-knob latches 90°.",
        principle=(
            "Four catalogue quarter-turn compression latches with wing knobs mount through "
            "D-holes in the sheet at (103, 22) mm, rotated in a 4-fold pattern. In the open "
            "position each cam arm points along the strut, inside the face window. A 90° turn "
            "swings the 22 mm arm under the corner strut, beside the boss and 14.5 mm from the "
            "strut node. The latch's internal cam lifts the arm about 1 mm, clamping the "
            "feet onto the face. Pilot noses locate the panel, and the latches only clamp."),
        actuation="Arm 1: place and hold (≈10 N). Arm 2: 4 × (grasp wing, rotate 90°, release).",
        install=["Arm 1 grasps the handle, places the panel (noses ±3 mm capture), and holds about 10 N seat force.",
                 "Arm 2 visits each wing knob: its wrist D415 looks at the knob from about 0.3 m, then "
                 "it grasps across the 7 mm wing, rotates A7 +90° (torque ≈ 0.5–1.5 N·m), and releases.",
                 "Arm 1 releases; re-image the tag and the 4 wing orientations to confirm."],
        remove=["Arm 1 holds the handle; arm 2 turns each wing −90°; arm 1 lifts the panel off (0 N retention)."],
        arms="2 (required on vertical or overhead faces)",
        parts_note="4 COTS quarter-turn latches, 4 FDM locating feet, sheet with D-holes, handle.",
        calc=dict(latch_clamp_N="per catalogue (≈50–150 N)", bar=bar),
        calc_text=("Insertion: seat force only (~10 N). Clamp force comes from the catalogue latch; "
                   "for the 5 × 5 PLA corner strut (≈29.5 mm span between boss and node, load 14.5 mm "
                   f"from the node), 60 N per latch gives {bar['sigma_MPa']:.0f} MPa "
                   f"({100*bar['util']:.0f} % of 30 MPa), so about 240 N panel retention. Required grip "
                   "length ≈ 2 mm sheet + 4 mm standoff + 5 mm strut = 11 mm."),
        capture=f"About ±{capture_range(14.0):.1f} mm (pilot noses); knob grasp ±3 mm (wing length 30 mm).",
        pros=["Proven COTS hardware with a defined clamp force and long cycle life.",
              "Zero insertion force; easy, explicit removal.",
              "Every latch state is visible (wing orientation) to the D415, which makes it simple to verify."],
        cons=["Needs both arms for the whole operation; slowest cycle (5 grasps).",
              "Four protruding wing knobs on the outer face.",
              "COTS grip range must be matched to the 11 mm stack, and the cam arm length to the strut position."],
        variants=["Two latches plus two passive hooks (C2-style) to halve the bimanual steps.",
                  "Flush slotted quarter-turn heads turned by a custom fingertip.",
                  "Single-arm version on top faces only (gravity holds the panel)."],
        tests=["Latch selection: grip range and clamp versus strut deflection.",
               "Bimanual cycle time.",
               "Knob grasp success versus approach error."],
        ratings=dict(robot_simplicity=2, insertion_force=5, retention=5, removability=5,
                     tolerance=4, parts=3, robustness=5, bar_loading=4),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0),
             dict(jaw=HANDLE_JAW, center=(P_LATCH[0], P_LATCH[1], handle_center_z(Z_SHEET_TOP + 3.5)), yaw=0)]
    return Concept("C6", "C6 · Bimanual quarter-turn latches", locked, states={"insert": insert},
                   info=info, section=("Y", P_LATCH, 32.0), grasp=grasp, sweep_state="insert")
