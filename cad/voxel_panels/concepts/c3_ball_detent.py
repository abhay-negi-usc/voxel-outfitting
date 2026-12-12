"""C3 - Ball-detent pins (COTS spring plungers) in the boss bores.

A machined aluminium pin hangs from each foot into the bore. Two COTS M5 ball spring
plungers sit radially at the depth of the boss end face, so their balls click over the
bore's inner edge. Retention and insertion are set by a catalogue spring force instead of
by FDM compliance.

Rev B: exact constraint. Only pin 1 is a round Ø19.6 datum; pin 3 is a diamond pin (Ø18.6 with two
narrow Ø19.6 lands, tangential only) and pins 2 and 4 are relieved to Ø18.6, so four rigid pins no
longer fight the printed boss pattern (F4). The ball plungers are unchanged."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot, Sphere

from ..common import (C_COTS, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP,
                      at_bore, common_parts, foot, handle_center_z, revolve_profile)
from ..snapfit import ball_detent
from ..voxel import BORES

NOSE_R = 9.8
NOSE_R_REL = 9.3        # relieved pins (0.7 mm radial clearance in the Ø20 bore)
LAND_W = 6.0            # diamond pin: width of the two tangential lands
PIN_KIND = {0: "round datum", 1: "relieved", 2: "diamond", 3: "relieved"}
BALL_R = 1.5
BALL_PROTRUDE = 0.8
Z_BALL = -11.2          # ball centre: touches the boss end edge (r=10, z=-10) at full protrusion
SPRING_N = 6.0          # light-duty M5 plunger end force (catalogue range ~4-12 N)


def _pin(r: float):
    return revolve_profile([(0, 4.0), (7.0, 4.0), (7.0, 0.0), (r, 0.0), (r, -15.0), (6.5, -18.0), (0, -18.0)])


def nose_local(kind: str = "round datum"):
    if kind == "round datum":
        nose = _pin(NOSE_R)
    elif kind == "diamond":              # relieved core + two lands at local +/-y (tangential contact only)
        nose = _pin(NOSE_R_REL) + (_pin(NOSE_R) & Pos(0, 0, -7) * Box(LAND_W, 2 * NOSE_R + 2, 30))
    else:
        nose = _pin(NOSE_R_REL)
    nose = nose - Pos(0, 0, 0) * Cylinder(3.0, 14)                       # M6 tapped centre
    plungers, balls = [], []
    for s in (-1, 1):
        body_len = NOSE_R - 0.5 - 0.9
        yc = s * (0.9 + body_len / 2)
        hole = Pos(0, yc, Z_BALL) * Rot(90, 0, 0) * Cylinder(2.5, body_len + 0.6)
        nose = nose - hole
        plungers.append(Pos(0, yc, Z_BALL) * Rot(90, 0, 0) * Cylinder(2.5, body_len))
        rc = NOSE_R + BALL_PROTRUDE - BALL_R
        balls.append(Pos(0, s * rc, Z_BALL) * Sphere(BALL_R))
    return nose, plungers, balls


def build() -> Concept:
    noses = {kind: nose_local(kind) for kind in set(PIN_KIND.values())}
    parts = common_parts(feet=False, extra_holes=[(x, y, 6.6) for x, y in BORES])
    for k in range(4):
        nose, plungers, balls = noses[PIN_KIND[k]]
        f = foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 5), k)
        parts.append(Part(f"Standoff foot {k+1}", f, "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"Detent pin {k+1}", at_bore(nose, k), "Al 6061-T6", "machined",
                          C_MACH, explode=-15))
        for i, (pl, b) in enumerate(zip(plungers, balls)):
            parts.append(Part(f"M5 ball spring plunger {2*k+i+1}", at_bore(pl, k) + at_bore(b, k),
                              "Stainless", "cots", C_COTS, explode=-15, rigid=False,
                              intended_contact=True))
        parts.append(Part(f"M6 button screw {k+1}", at_bore(Pos(0, 0, Z_SHEET_TOP + 1.65) *
                                                          Cylinder(5.25, 3.3), k),
                          "Steel", "cots", C_COTS, explode=70))
    d = ball_detent(SPRING_N, n_balls=8)
    lo, hi = d["total_N"]
    info = dict(
        short="Ball-detent pins",
        family="Spring detent (passive, COTS spring)",
        tagline="Push on, pull off: catalogue ball plungers click over the bore edge.",
        principle=(
            "Each FDM foot carries a turned aluminium pin with a 30° lead-in. The pins follow exact "
            "constraint: pin 1 is a round Ø19.6 datum in its Ø20 bore, pin 3 (opposite) is a diamond pin "
            "(two narrow Ø19.6 lands facing tangentially on a Ø18.6 core) that only stops rotation, and "
            "pins 2 and 4 are relieved to Ø18.6 so they never bear. Two M5 ball spring plungers are "
            "threaded in tangentially at Z = −11.2 mm in every pin. "
            "At full protrusion each ball rests on the square inner edge of the boss with a "
            "3-4-5 contact angle, so it resists pull-out until the spring is compressed. The "
            "round + diamond pair locates the panel to ±0.2 mm without over-constraint, and the springs "
            "give repeatable push-in and pull-out forces."),
        actuation="Linear push in, linear pull out (one arm).",
        install=["Locate the face and grasp the handle.",
                 "Approach under impedance control. The 30° pin lead-ins (±3 mm capture) align the panel.",
                 f"Push about {lo:.0f}–{hi:.0f} N. The balls click past the outer bore edge, run "
                 "down the bore, and click out behind the boss end face (a double force signature).",
                 "Release and verify."],
        remove=[f"Pull the handle along +Z, about {lo:.0f}–{hi:.0f} N (symmetric with insertion). "
                "Repeatable for hundreds of cycles; only the plungers wear and they are replaceable."],
        arms="1",
        parts_note="4 turned Al pins (1 round datum, 1 diamond, 2 relieved), 8 COTS M5 ball plungers, 4 FDM feet, M6 plus M3 screws, sheet, handle.",
        calc=d,
        calc_text=(f"Spring {SPRING_N:.0f} N per ball (light M5 plunger), contact normal 0.6 radial / 0.8 axial: "
                   f"{d['per_ball_N'][0]:.1f}–{d['per_ball_N'][1]:.1f} N per ball (μ 0 to 0.2). "
                   f"Panel total (8 balls): about {lo:.0f}–{hi:.0f} N, for both push-in and pull-out. "
                   "Set the force by choosing the plunger: a heavier plunger scales it linearly."),
        capture="About ±3 mm (pin chamfer), then ±0.2 mm location from the round + diamond pair; the relieved pins tolerate ±0.7 mm boss-position error.",
        pros=["Forces come from a catalogue spring: predictable, tunable, no FDM creep.",
              "Fully reversible, high cycle life.",
              "Round + diamond pins give the best final location accuracy of the passive options, without over-constraint.",
              "Clear double-click force signature for robot-side success detection."],
        cons=["Insertion force equals removal force, so the base and the lattice must react it on both strokes.",
              "Turned metal pins plus tapped holes: a machine-shop step.",
              "Ball-on-sharp-edge contact can dent a PLA boss end over many cycles."],
        variants=["Three plungers at 120°.",
                  "Press-fit ball plungers (no tapping).",
                  "Asymmetric variant: chamfered ball housing on insertion, and a vision-checked "
                  "pull with a second arm bracing the voxel."],
        tests=["Force–displacement on a printed boss coupon for 3 plunger grades.",
               "Boss-edge wear after 200 cycles.",
               "Insertion force on voxels with ±0.5 mm boss-position error."],
        ratings=dict(robot_simplicity=5, insertion_force=3, retention=3, removability=5,
                     tolerance=5, parts=3, robustness=4, bar_loading=5),
        revision=("Rev B: exact constraint: one round datum pin, one diamond pin and two relieved pins replace four "
                  "near-tight round pins, so the pins no longer bind on printed boss-position error."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C3", "C3 · Ball-detent pins", parts, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp)
