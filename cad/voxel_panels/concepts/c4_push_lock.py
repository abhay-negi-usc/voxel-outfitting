"""C4 - Push-to-lock / pull-to-release plunger pins (push-rivet principle).

Each foot carries a soft split collet (thin legs, small barbs) that lightly snaps into the
bore. A plunger rod running through the foot then wedges between the legs, so they cannot
flex: the joint is locked. Pulling the plunger head unlocks it. Insertion is nearly
force-free, retention when locked is limited by barb shear, and removal is clean."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos

from ..common import (grasp_handle, C_COTS, C_FDM, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP,
                      at_bore, common_parts, foot, handle_center_z)
from ..snapfit import cantilever, segment_section
from ..voxel import BORES
from ._shared import split_snap_nose

MATERIAL = "PETG (FDM)"
LEG_H, Y_BARB = 1.2, 0.6
COLLAR_H = 5.0
TRAVEL = 18.0
Z_ROD_LOCKED = -14.5


def plunger_local(raised: float = 0.0):
    a_c = 9.7 - LEG_H
    rod_d = 2 * a_c - 0.4
    z_top_collar = Z_SHEET_TOP + COLLAR_H
    rod = Pos(0, 0, (Z_ROD_LOCKED + z_top_collar) / 2) * Cylinder(rod_d / 2, z_top_collar - Z_ROD_LOCKED)
    head = grasp_handle(z0=z_top_collar, yaw=90)                           # standard grasp key
    for z in (Z_SHEET_TOP + 2.0, Z_SHEET_TOP + 2.0 - TRAVEL):              # detent grooves
        rod = rod - Pos(0, 0, z) * (Cylinder(rod_d / 2 + 1, 1.6) - Cylinder(rod_d / 2 - 0.6, 1.6))
    return Pos(0, 0, raised) * (rod + head), rod_d


def build_parts(raised: float) -> list[Part]:
    nose, g = split_snap_nose(h=LEG_H, y_barb=Y_BARB, return_deg=45.0)
    rod, rod_d = plunger_local(raised)
    parts = common_parts(feet=False, extra_holes=[(x, y, rod_d + 0.8) for x, y in BORES])
    # foot screws pass through the collar: move their heads up onto the collar
    parts = [p for p in parts if not p.name.startswith("M3 button screw")]
    for k in range(4):
        f = foot(k) + at_bore(nose, k)
        f = f - at_bore(Pos(0, 0, 0) * Cylinder(rod_d / 2 + 0.2, 12), k)
        parts.append(Part(f"Collet foot {k+1}", f, MATERIAL, "fdm", C_FDM2, rigid=False))
        collar = Pos(0, 0, Z_SHEET_TOP + COLLAR_H / 2) * Cylinder(16.0, COLLAR_H)
        collar = collar - Cylinder(rod_d / 2 + 0.2, 40)
        for s in (-1, 1):
            collar = collar - Pos(0, s * 11.0, Z_SHEET_TOP + COLLAR_H / 2) * Cylinder(1.7, 20)
        parts.append(Part(f"Detent collar {k+1}", at_bore(collar, k), MATERIAL, "fdm", C_FDM,
                          explode=45))
        det = Pos(rod_d / 2 + 4.0, 0, Z_SHEET_TOP + 2.0) * Box(8.0, 4.0, 4.0)
        parts.append(Part(f"M4 ball plunger (detent) {k+1}", at_bore(det, k), "Stainless", "cots",
                          C_COTS, explode=45))
        for i, s in enumerate((-1, 1)):
            h = Pos(0, s * 11.0, Z_SHEET_TOP + COLLAR_H + 0.83) * Cylinder(2.85, 1.65)
            parts.append(Part(f"M3 button screw {2*k+i+1}", at_bore(h, k), "Steel", "cots",
                              C_COTS, explode=75))
        parts.append(Part(f"Lock plunger {k+1}", at_bore(rod, k), "Acetal", "machined", C_MACH,
                          explode=85))
    return parts


def build() -> Concept:
    locked = build_parts(0.0)
    insert = build_parts(TRAVEL)
    _, g = split_snap_nose(h=LEG_H, y_barb=Y_BARB, return_deg=45.0)
    w, I, c = segment_section(g["R"], g["h"])
    calc = cantilever(L=g["L"], y=g["y"], I=I, c=c, n_beams=8, material=MATERIAL,
                      lead_deg=30.0, return_deg=45.0)
    info = dict(
        short="Push-lock plungers",
        family="Positive lock (semi-active, per-pin actuation)",
        tagline="Place the panel with almost no force, then push 4 plungers to lock; pull them to release.",
        principle=(
            "This is the push-rivet principle, sized for the Ø20 bores. Each FDM foot has a soft "
            "two-leg collet (1.2 mm legs, 0.6 mm barbs) that snaps lightly behind the boss. An "
            "acetal plunger rod runs through a collar on the outer face, the sheet and the foot. "
            "When pushed 18 mm down, the rod fills the gap between the legs so they can no "
            "longer flex inward, and the barbs are locked behind the boss. A ball plunger in "
            "the collar gives two detent positions (open and locked), which the robot can feel."),
        actuation="Push (panel), then 4 short pushes (plungers). Removal: 4 pulls, then pull the panel.",
        install=["Locate the face and grasp the handle.",
                 f"Place the panel with plungers up: about {calc.total_insert_N:.0f} N total snap force. "
                 f"The soft snaps hold the panel (~{calc.total_retain_N:.0f} N) on any face orientation.",
                 "Release the handle. With closed fingers, press each plunger head 18 mm until the "
                 "detent clicks (about 10 N each, mostly detent). The second arm can do this while "
                 "arm 1 still holds the panel.",
                 "Verify the head heights (D415 depth or tag) and the force signature."],
        remove=["Grip each plunger head on its flats and pull 18 mm (detent about 10 N).",
                f"Grasp the handle and pull the panel (~{calc.total_retain_N:.0f} N soft snap)."],
        arms="1 (sequential) or 2 (faster: one holds, one locks)",
        parts_note="4 FDM collet feet, 4 FDM collars, 4 acetal plungers, 4 M4 ball plungers, sheet, handle.",
        calc=calc.as_dict(),
        calc_text=(f"Collet legs: segment R 9.7 mm, h {LEG_H} mm, deflection {Y_BARB} mm, "
                   f"{calc.strain_pct:.1f} % strain. Unlocked: about {calc.total_insert_N:.0f} N in and "
                   f"{calc.total_retain_N:.0f} N out (8 legs). Locked: the legs cannot deflect, so retention "
                   "is limited by barb shear or boss strength, roughly ≥ 200 N per pin (estimate)."),
        capture="About ±3 mm (nose lead-in). The plunger heads are Ø22, so finger placement within ±5 mm is fine.",
        pros=["Lowest insertion force of the push concepts, gentle on a mobile base and a light lattice.",
              "Very high locked retention, independent of FDM leg stiffness.",
              "Fully reversible with simple, robot-friendly primitives; detents give tactile confirmation."],
        cons=["9 robot actions per panel (place plus 4 locks; 4 unlocks plus remove).",
              "Plunger heads protrude 17 mm (locked) / 35 mm (open) on the outer face.",
              "More parts per panel; plunger alignment through 3 parts needs a reamed or printed-to-size bore."],
        variants=["Spider linkage: one central push-pull handle drives all 4 plungers through a "
                  "cross-shaped rocker on the outer face (single action; thicker panel).",
                  "COTS nylon push rivets for small brackets."],
        tests=["Locked pull-out to failure.",
               "Plunger detent force window.",
               "Tolerance of plunger entry to leg-gap mismatch."],
        ratings=dict(robot_simplicity=3, insertion_force=5, retention=5, removability=5,
                     tolerance=4, parts=2, robustness=4, bar_loading=5),
    )
    x0, y0 = BORES[0]
    grasp = [dict(jaw=HANDLE_JAW, center=(x0, y0, handle_center_z(Z_SHEET_TOP + COLLAR_H)), yaw=90),
             dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C4", "C4 · Push-lock plungers", locked, states={"insert": insert},
                   info=info, section=("X", BORES[0], 34.0), grasp=grasp, sweep_state="insert")
