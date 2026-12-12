"""C11 - Adhesive (VHB acrylic foam tape) feet: the bonded baseline.

No mechanism at all: each standoff foot carries a 1.1 mm VHB pad that bonds to the flat
boss end, strut and frame corner under it. Two short pilot noses locate the panel. Included
to anchor the 'permanent' end of the comparison.

Rev B: four stainless bow clips (C9 style, one per diamond bar, on aluminium brackets) snap under
the frame as a passive mechanical backup: if a pad peels under an offset load or shock, the panel
is still held instead of falling (F9). They also hold the panel while the bond builds strength."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot

from ..common import (C_COTS, C_FDM2, C_MACH, FOOT_D, Concept, HANDLE_JAW, NOSE_LOOSE_D, NOSE_TIGHT_D, Part,
                      STANDOFF, Z_SHEET_TOP, at_bore, common_parts, diamond_relief, handle_center_z, pilot_nose)
from ..voxel import BORES
from .c9_spring_steel_clips import clip_local, clip_sites

BACKUP_SITES = (0, 2, 4, 6)       # one bow clip per diamond bar, 30 mm from a node

PAD_T = 1.1


def build() -> Concept:
    parts = common_parts(feet=False)
    for k in range(4):
        f = at_bore(Pos(0, 0, PAD_T + (STANDOFF - PAD_T) / 2) * Cylinder(FOOT_D / 2, STANDOFF - PAD_T), k)
        pad = at_bore(Pos(0, 0, PAD_T / 2) * (Cylinder(FOOT_D / 2, PAD_T) - Cylinder(10.2, 3)), k)
        if k == 0:
            f = f + pilot_nose(k, NOSE_TIGHT_D, 10.0)
        elif k == 2:
            f = f + diamond_relief(pilot_nose(k, NOSE_TIGHT_D, 10.0), k, NOSE_TIGHT_D, 10.0)
        else:
            f = f + pilot_nose(k, NOSE_LOOSE_D, 8.0)
        parts.append(Part(f"Standoff foot {k+1}", f, "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"VHB pad {k+1}", pad, "Acrylic foam tape", "cots", "#e8e2d0", explode=-12,
                          intended_contact=True))
    strip, bracket = clip_local()
    sites = clip_sites()
    for j, i in enumerate(BACKUP_SITES):
        x, y, ang = sites[i]
        place = lambda sh: Pos(x, y, 0) * Rot(0, 0, ang) * sh
        parts.append(Part(f"Backup bow clip {j+1}", place(strip), "Stainless", "cots", "#5b6b7a",
                          explode=-10, rigid=False))
        parts.append(Part(f"Backup clip bracket {j+1}", place(bracket), "Al 6061-T6", "machined", C_MACH,
                          explode=-10))
        parts.append(Part(f"M3 button screw (bracket) {j+1}", place(Pos(-10.7, 0, Z_SHEET_TOP + 0.8) *
                                                                   Box(5.7, 5.7, 1.65)),
                          "Steel", "cots", C_COTS, explode=60))
    area = 4 * 400.0
    clip_in, clip_out = 4 * 5.0, 4 * 8.0
    info = dict(
        short="Adhesive VHB feet",
        family="Adhesive bond (permanent) with mechanical backup",
        tagline="Peel, press and hold: acrylic foam tape bonds the feet; four steel clips catch the frame as a backup.",
        principle=(
            "Each standoff foot carries a die-cut 1.1 mm VHB-type acrylic foam pad. It bonds to whatever "
            "is coplanar under the foot: the boss end ring, the corner strut and the frame corner, about "
            "400 mm² per foot. Two short pilot noses (round + diamond) locate the panel. Four formed "
            "stainless bow clips (as in C9, one per diamond bar, 30 mm from a node, on small aluminium "
            "brackets) snap under the frame bars during the same press. They add almost nothing to the "
            "static strength but give a passive mechanical backup: if a pad peels under an offset load or "
            "a shock, the panel stays on the face instead of falling, and they hold it while the bond "
            "builds strength. There is still nothing to unlock: this is the bonded, permanent reference point."),
        actuation="Push and hold (dwell), one arm.",
        install=["Pre-step at the depot: peel the liners (a fixture, or a liner with a pull tab the gripper can grab).",
                 "Approach; the noses locate the panel before the pads touch.",
                 f"Press about {0.1*area + clip_in:.0f} N (~100 kPa on the pads, plus ~{clip_in:.0f} N to click the "
                 "four backup clips) and hold for a few seconds.",
                 "Release; full bond strength builds over hours (the clips hold the panel meanwhile)."],
        remove=["Not robot-removable: cut the bond with a wire or twist-shear it by hand, then pull the clips."],
        arms="1",
        parts_note="4 feet with pilot noses, 4 die-cut VHB pads, 4 stainless backup bow clips on 4 Al brackets, sheet, handle.",
        calc=dict(total_insert_N=0.1 * area + clip_in, total_retain_N=0.25 * area, backup_retain_N=clip_out),
        calc_text=(f"Rough sizing: about {area:.0f} mm² of bond. Wet-out wants ~100 kPa, so about {0.1*area:.0f} N "
                   f"held for several seconds, plus ~{clip_in:.0f} N to click the backup clips. Tensile strength on rough "
                   f"FDM PLA might be ~0.2–0.4 MPa, so roughly {0.2*area:.0f}–{0.4*area:.0f} N; peel is much weaker "
                   f"than straight tension. The four backup clips hold about {clip_out:.0f} N on their own, roughly "
                   "ten times the panel's weight, so a peeled bond leaves the panel loose but in place."),
        capture="About ±2 mm (short noses); there's no compliance after contact, because the tape grabs immediately. The bow clips tolerate several mm.",
        pros=["Simplest hardware of the set: no moving parts.",
              "Very high static hold in tension and shear.",
              "Peel or shock failure of the bond no longer drops the panel (steel clip backup)."],
        cons=["Highest push force and a dwell time: worst case for a mobile base and a light lattice.",
              "Not removable or repositionable by the robot; a bad placement is final.",
              "Liner removal, surface prep, dust and FDM roughness make bond strength unpredictable.",
              "Backup clips load the diamond bars if the bond fails (light loads only)."],
        variants=["Reclosable fasteners (mushroom-head tape) on the feet and on the voxel: needs voxel modification.",
                  "Hot-melt dots activated by a heated fingertip.",
                  "Hook edge (C8 style) as the backup instead of clips (needs the tilted approach)."],
        tests=["Bond strength on printed PLA versus pressure and dwell.", "Peel resistance.",
               "Drop/shock test with the pads deliberately un-bonded: the clips must keep the panel on."],
        ratings=dict(robot_simplicity=4, insertion_force=1, retention=5, removability=1,
                     tolerance=3, parts=4, robustness=4, bar_loading=4),
        revision=("Rev B: four stainless bow clips snap under the frame bars as a passive backup, so a peeled or "
                  "shocked VHB bond leaves the panel loose but in place instead of falling."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C11", "C11 · Adhesive VHB feet", parts, info=info, section=("X", BORES[0], 30.0),
                   grasp=grasp)
