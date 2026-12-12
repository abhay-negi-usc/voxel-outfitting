"""B1 - Twist-locked bore cams (C19 back layer), driven from the front through a corner torque tube.

REDESIGN (payload bay): no centre shaft. The C19 cam pins and parallelogram linkage stay in a
20 mm back layer. The robot turns a grasp key on the front face;
a 1:1 timing belt under a cover on the outside of the lid carries the twist to a Ø10 torque tube in
a 13 x 13 mm duct in the (+X, +Y) corner, which runs back through the box to a crank and a fifth
parallelogram link on the hub. The only intrusion into the box is that corner duct (counted: one
13 mm strip of the bay), the price of a positive, spring-free, twist-driven lock."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from voxel_panels.common import C_FDM, C_MACH, HANDLE_JAW, Z_SHEET_TOP, Concept, Part, grasp_handle, handle_center_z
from voxel_panels.concepts import c19_quarter_turn_cams as c19
from voxel_panels.voxel import BORES

from .common import (BOSS_CAP_N, BOX_TOP, H_CG, MASS_KG, X_IN, Z_LID_IN, bay_metrics, box_parts, make_bay,
                     no_button_screws, no_floor_tag, payload_rating, wall_check, wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     AL, C_AL, DOUBLER_T, carry_bracket, carry_calc, carry_text)

TOP = front_top(KEY_PROTRUSION + 8.0 + DOUBLER_T)   # rev B: belt + key sit on a 3 mm lid bracket               # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

DUCT = 13.0
CX = CY = X_IN - DUCT / 2                      # corner torque-tube axis
Z_LINK = (c19.Z_ROD[1] + 0.5, c19.Z_ROD[1] + 2.5)
Z_FLOOR = Z_LINK[1] + 0.5                      # payload bay floor plate underside
BAY = make_bay(Z_FLOOR + 2.0, {"+y": DUCT}, top=TOP)
Z_BELT = (TOP + DOUBLER_T, TOP + DOUBLER_T + 8.0)   # rev B: on top of the lid bracket
Z_HANDLE = Z_BELT[1]
A_LINK = 180.0                                 # fifth link on its own hub pin: the corner crank swings 180-270 deg,
                                               # i.e. always pointing into the box, never into the walls


def corner_parts(theta: float) -> list[Part]:
    a = math.radians(A_LINK + theta)
    ux, uy = math.cos(a), math.sin(a)
    tube = Pos(CX, CY, (c19.Z_CRANK[0] + Z_BELT[1]) / 2) * Cylinder(5.0, Z_BELT[1] - c19.Z_CRANK[0])
    crank = Pos(CX + c19.R_CRANK / 2 * ux, CY + c19.R_CRANK / 2 * uy, sum(c19.Z_CRANK) / 2) * \
        Rot(0, 0, A_LINK + theta) * Box(c19.R_CRANK + 10, 8, c19.Z_CRANK[1] - c19.Z_CRANK[0])
    cpin = Pos(CX + c19.R_CRANK * ux, CY + c19.R_CRANK * uy, (c19.Z_CRANK[1] + Z_LINK[1]) / 2) * \
        Cylinder(1.5, Z_LINK[1] - c19.Z_CRANK[1])
    hpin = Pos(c19.R_CRANK * ux, c19.R_CRANK * uy, (c19.Z_CRANK[1] + Z_LINK[1]) / 2) * Cylinder(1.5, Z_LINK[1] - c19.Z_CRANK[1])
    L = math.hypot(CX, CY)
    link = Pos(c19.R_CRANK * ux + CX / 2, c19.R_CRANK * uy + CY / 2, sum(Z_LINK) / 2) * Rot(0, 0, 45) * \
        Box(L + 8, 6, Z_LINK[1] - Z_LINK[0])
    pul_c = Pos(0, 0, (Z_BELT[0] + Z_BELT[1]) / 2) * Cylinder(16, Z_BELT[1] - Z_BELT[0] - 2)
    pul_k = Pos(CX, CY, (Z_BELT[0] + Z_BELT[1]) / 2) * Cylinder(16, Z_BELT[1] - Z_BELT[0] - 2)
    return [Part("Corner torque tube + crank", tube + crank + cpin, "Steel", "machined", "#9aa0a6", explode=100),
            Part("Corner pulley", pul_k, "Al 6061-T6", "machined", C_MACH, explode=240),
            Part("Fifth link (corner crank to hub)", link, "Al 6061-T6", "machined", C_MACH, explode=70),
            Part("Hub pin (fifth link)", hpin, "Steel", "cots", "#9aa0a6", explode=55),
            Part("Front pulley", pul_c, "Al 6061-T6", "machined", C_MACH, explode=240),
            Part("Rotating grasp handle (front)", grasp_handle(z0=Z_HANDLE, yaw=theta), AL, "machined", C_AL,
                 explode=260)]


def static_box() -> list[Part]:
    L = math.hypot(CX, CY)
    cover = Pos(CX / 2, CY / 2, Z_BELT[1] - 0.75) * Rot(0, 0, 45) * (Box(L + 44, 40, 1.5) - Pos(-L / 2 - 22 + 22, 0, 0) *
                                                                   Cylinder(26, 4))
    belt = None
    for s in (-1, 1):
        b = Pos(CX / 2, CY / 2, (Z_BELT[0] + Z_BELT[1]) / 2) * Rot(0, 0, 45) * Pos(0, s * 16.5, 0) * Box(L, 1.5, 5)
        belt = b if belt is None else belt + b
    duct = Pos(CX, CY, (Z_FLOOR + LID_IN) / 2) * (Box(DUCT, DUCT, LID_IN - Z_FLOOR) -   # starts above the link
                                                  Box(DUCT - 2, DUCT - 2, LID_IN))
    floor = Pos(0, 0, Z_FLOOR + 1) * (Box(2 * X_IN - 1, 2 * X_IN - 1, 2) - Pos(CX, CY, 0) * Box(DUCT + 1, DUCT + 1, 6))
    return [Part("Timing belt (front, 1:1)", belt, "PU belt", "cots", "#2b2b2b", explode=245),
            Part("Belt cover (outside the lid)", cover, "PETG (FDM)", "fdm", "#9fb0c2", explode=250),
            Part("Corner duct (13 × 13)", duct, "Al 5052-H32 sheet", "sheet", "#9fb0c2", explode=140),
            Part("Payload bay floor (over the back layer)", floor, "Al 5052-H32 sheet", "sheet", "#9fb0c2", explode=120)]


def build_parts(theta: float) -> list[Part]:
    base = no_button_screws(no_floor_tag(c19.static_parts()))
    mech = [p for p in c19.mech(theta) if not p.name.startswith("Rotating grasp handle")]
    brg = Pos(0, 0, TOP + DOUBLER_T / 2) * (Cylinder(11.0, DOUBLER_T) - Cylinder(5.0, DOUBLER_T + 1))
    rev_b = [carry_bracket(TOP, width=80.0, flange=0.0, holes=[(0.0, 0.0, 22.0)],
                           name="Lid carry bracket (3 mm 6061, riveted to the top + bottom walls; pulley bearing block)"),
             Part("Front pulley bearing (angular-contact pair, in the bracket)", brg, "Steel", "cots", "#6b6f75", explode=236)]
    return base + mech + corner_parts(theta) + static_box() + rev_b + box_parts(top=TOP)


def build() -> Concept:
    locked, insert = build_parts(c19.TWIST), build_parts(0.0)
    peel = wall_check([(x, y, BOSS_CAP_N) for x, y in BORES])
    bay = bay_metrics(BAY)
    carry = carry_calc(width=80.0, flange=0.0)
    info = dict(
        revision=("Rev B: the PETG pulley key became machined 6061 and the front pulley now turns in a bearing pair in a "
                  "3 mm 6061 lid bracket tied to the top and bottom walls (carried jaw-vertical), so the CoM moment "
                  "goes into the walls instead of a PETG key on a 1.5 mm lid (F3 grasp overload)."),
        short="Twist-locked bore cams, corner drive",
        family="Panel interface as the box floor (wrist-driven through a corner duct)",
        derived_from="C19",
        tagline="C19's four bore cams in a 20 mm back layer, turned from a front key through a belt and a corner torque tube.",
        principle=(
            "The box's back layer is the C19 panel: four turned pins locate in the boss bores, and a hub with a "
            "parallelogram linkage turns a cam in each pin that throws two steel dogs behind the boss end ring. "
            "Positive both ways, no springs. The twist has to reach that layer without crossing the payload bay. "
            "The robot turns a grasp key on a pulley at the centre of the front face (the peg-lock fingertips carry the twist by shape, no friction); a 1:1 timing belt "
            "under a cover on the outside of the lid takes the twist to a Ø10 torque tube in a 13 × 13 mm duct in "
            "the (+X, +Y) corner. At the back, the tube's crank drives the hub through a fifth parallelogram link, "
            "so all four cams copy the key angle. The corner duct is the only thing inside the box, and it costs "
            "one 13 mm strip of the rectangular bay. Rev B: the key is machined 6061 and the front pulley's shaft "
            "runs in an angular-contact bearing pair in a 3 mm 6061 lid bracket riveted to the top and bottom walls; "
            "the box is carried with the jaw vertical (key at 0°), so the weight sits on the lower fingertip and the "
            "CoM moment goes through the bearing block into the walls, not through the belt or the thin lid."),
        actuation="One arm: carry by the front key (form-closed grasp), seat (pins locate, ~5 N), twist A7 +90°. Remove: twist −90°, pull off.",
        install=["Grasp the front key with the peg-lock fingertips (cams open, held by the hub detent).",
                 "Approach the wall horizontally; the four pins self-locate in the bores.",
                 "Seat (~5 N).",
                 "Twist A7 +90°: belt, corner tube and linkage throw all eight dogs; torque rise + detent = locked.",
                 "Release and retract (the key angle shows the state)."],
        remove=["Grasp the key, twist −90° (dogs driven in), pull straight off (~0 N on the voxel)."],
        arms="1",
        parts_note="C19 back layer (4 cam pins, 8 dogs, linkage, hub) + fifth link, corner torque tube in a duct, front belt drive and cover, 6061 front key on a pulley in a bearing block in the lid bracket, box.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, boss_cap_N=BOSS_CAP_N, twist_deg=c19.TWIST, carry=carry,
                  torque_Nm=2.0, push_N=5.0, retain_N=4 * BOSS_CAP_N, bay=bay),
        calc_text=(wall_text(peel) + " Twist torque ~2 N·m (belt, tube and linkage friction) against ~40 N·m at A7. "
                   f"Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site); the corner duct and the 20 mm "
                   "back layer cost ~6 % against B3." + carry_text(carry, "rotating front key (on its pulley shaft and bearing block)")),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm: the pins are the locators.",
        pros=["Positive in both directions with no springs: the cams drive the dogs in and out.",
              "Box load goes only into the four stiff boss nodes (~3 at 3 g).",
              "Lock state visible on the front (key angle) and sensed (A7 torque + detent)."],
        cons=["Getting a twist to the back without crossing the bay costs a corner duct, a belt and a fifth link.",
              "Most moving parts of the set; belt and linkage backlash add up at the dogs.",
              f"Bay {bay['pct_site']:.0f} % of the site vs ~86 % for the electrical/cable releases.",
              "Carry only with the key at 0° (jaw vertical); after the twist the key is jaw-horizontal (no carrying)."],
        variants=["Gear train in the back layer instead of the fifth link.",
                  "Torque tube inside a thickened wall (8 mm) rather than a corner duct."],
        tests=["Backlash from key to dogs.", "Peel and creep test on a printed boss.", "Belt slip at 2 N·m.",
               "Carry test: 5 kg jaw-vertical on the key, pulley bearing and bracket (lid deflection, bearing play)."],
        ratings=dict(robot_simplicity=4, moment_capacity=5, removability=5, handling=4, tolerance=4,
                     robustness=3, modularity=3, insertion_force=5, parts=1,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Push + wrist twist", retention="Positive lock (robot-set)", feature="Boss bores",
                      removal="Reverse the lock motion", carry="One arm, front grasp key", registration="Voxel-centred"),
        summary=dict(push_N=5.0, retain_N=4 * BOSS_CAP_N, force_note="(boss-limited, est.)",
                     actions="1 arm · seat + 90° wrist twist",
                     robot_if="Rotating 6061 grasp key on a front pulley in a bearing block on a 3 mm lid bracket (23 mm proud); peg-lock fingertips carry the twist by shape; belt to a corner tube",
                     voxel_if="4 × Ø20 boss bores: cam dogs behind the boss end rings",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Grasp, twist −90°, pull off", actions=2, voxel_load_N=0.0, life="10,000+",
                           wear="Dog and cam faces; belt", verify="A7 torque + angle; hub detent",
                           fallback="Hex on the corner pulley", score=5),
        bay=BAY,
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(Z_HANDLE)), yaw=c19.TWIST)]
    return Concept("B1", "B1 · Twist cams, corner drive", locked, states={"insert": insert}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")
