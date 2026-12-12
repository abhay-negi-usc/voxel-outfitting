"""C15 - Squeeze-release bore pins (cable-driven): C7's grasp actuation, loads into the bosses.

Same two spring tabs as C7, but instead of latch bars the tabs pull four short Bowden cables.
Each cable retracts a pair of spring-loaded dogs inside a turned pin that sits in a boss bore.
Released, the dogs spring out tangentially behind the boss end face; squeezed, they retract
inside the pin. Install = grasp, place, release; removal = grasp, lift."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import KEY_DEPTH, TAB_GRIP_Z, TAB_H, TAB_Z0, face_sockets, key_face, C_COTS, C_FDM, C_FDM2, C_MACH, Concept, Part, Z_SHEET_TOP, at_bore, common_parts, foot, revolve_profile
from ..voxel import BORES
from .c7_squeeze_release import BASE_HALF, TAB_OUT, TRAVEL, base_parts
from ._joins import BORE_PIN_ROLES, exact_pin

DOG_Z = (-13.2, -10.6)        # dog top 0.6 mm under the boss end face
DOG_OUT, DOG_IN = (5.5, 11.5), (2.5, 8.5)      # |y| span of each dog, locked / retracted


def pin_body(r: float = 9.8):
    prof = [(0, 4.0), (7.0, 4.0), (7.0, 0.0), (r, 0.0), (r, -15.0), (7.0, -18.0), (0, -18.0)]
    p = revolve_profile(prof)
    slot = Pos(0, 0, sum(DOG_Z) / 2) * Box(6.4, 30, DOG_Z[1] - DOG_Z[0] + 0.4)
    return p - slot


def dogs(locked: bool):
    lo, hi = DOG_OUT if locked else DOG_IN
    d = None
    for s in (-1, 1):
        b = Pos(0, s * (lo + hi) / 2, sum(DOG_Z) / 2) * Box(6, hi - lo, DOG_Z[1] - DOG_Z[0])
        d = b if d is None else d + b
    return d


def tabs(locked: bool) -> list[Part]:
    out = []
    for s, tag in ((1, "R"), (-1, "L")):
        off = 0.0 if locked else -TRAVEL
        tab = Pos(TAB_OUT - 4 + off, 0, TAB_Z0 + TAB_H / 2) * Box(8, KEY_DEPTH, TAB_H)
        tab = tab + key_face(2 * (TAB_OUT + off), TAB_Z0, TAB_H) - face_sockets(2 * (TAB_OUT + off), TAB_Z0)   # cheeks + peg sockets
        x_in = TAB_OUT - 8 + off
        sp = None
        for y in (-9, 9):
            c = Pos((BASE_HALF + x_in) / 2, y, TAB_Z0 + TAB_H / 2) * Rot(0, 90, 0) * Cylinder(3, x_in - BASE_HALF)
            sp = c if sp is None else sp + c
        R = Rot(0, 0, 0 if s > 0 else 180)
        out += [Part(f"Squeeze tab ({tag})", R * tab, "PETG (FDM)", "fdm", C_FDM, explode=70),
                Part(f"Compression springs ({tag})", R * sp, "Steel", "cots", C_COTS, explode=70)]
    return out


def cables():
    """Four Bowden cables in the standoff gap, from the centre yoke out to each pin."""
    out = None
    for x, y in BORES:
        L = math.hypot(x, y) - 14 - 12
        a = math.degrees(math.atan2(y, x))
        c = Pos(0, 0, 2.0) * Rot(0, 0, a) * Pos(14 + L / 2, 0, 0) * Box(L, 3.0, 2.4)
        out = c if out is None else out + c
    return out


def build_parts(locked: bool) -> list[Part]:
    parts = common_parts(feet=False, handle=False,
                         rects=[(s * (TAB_OUT - 4 - TRAVEL / 2), 0, TRAVEL + 9, 10, 0) for s in (1, -1)])
    parts += base_parts() + tabs(locked)
    yoke = Pos(0, 0, 2.0) * Cylinder(14, 2.4)
    parts.append(Part("Bowden cables + yoke", cables() + yoke, "Steel", "cots", "#2b2b2b", explode=-8))
    for k in range(4):
        parts.append(Part(f"Standoff foot {k+1}", foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 6), k),
                          "PETG (FDM)", "fdm", C_FDM2))
        pin = exact_pin(pin_body, BORE_PIN_ROLES[k])          # rev B: round datum / relieved / diamond
        parts.append(Part(f"Dog pin {k+1}", at_bore(pin, k), "Al 6061-T6", "machined", C_MACH, explode=-15))
        parts.append(Part(f"Pin dogs {k+1}", at_bore(dogs(locked), k), "Steel", "machined", "#c0392b",
                          explode=-15))
    return parts


def build() -> Concept:
    locked, insert = build_parts(True), build_parts(False)
    info = dict(
        short="Squeeze-release bore pins",
        family="Integrated mechanism (grasp-actuated, cable-driven)",
        tagline="C7's squeeze-to-release grasp, but the latches are spring dogs behind the four bosses.",
        principle=(
            "The handle is C7's pair of spring-loaded squeeze tabs. Instead of driving latch bars, the tabs "
            "pull four short Bowden cables running in the standoff gap. Each cable reaches a turned pin "
            "that sits in a boss bore, with two steel dogs in a cross-slot just below the boss end. The four "
            "pins are an exact-constraint set: pin 1 is the round Ø19.6 datum, pin 3 (opposite) is a diamond pin "
            "with flats across the datum line, so it only fixes rotation, and pins 2 and 4 are relieved to Ø18.8 "
            "and float ±0.6 mm, carrying dogs but no locating duty. "
            "Springs push the dogs out tangentially to Ø23, behind the boss end face. Squeezing the tabs "
            "pulls them inside the pin. Locating, load path and retention all go into the stiff corner "
            "nodes, which fixes C7's weakness of loading the slender bars, while keeping its "
            "grasp-only robot program."),
        actuation="Grasp → place → release. Removal: grasp → lift.",
        install=["Grasp the two tabs (closing to 44 mm retracts all eight dogs).",
                 "Approach; the datum and diamond pins locate the panel (0.2 mm clearance, chamfered tips); the relieved pins float.",
                 "Seat the panel (~0 N).",
                 "Open the gripper: the dogs spring out behind the boss ends.",
                 "Retract and verify (tab gap = locked)."],
        remove=["Grasp the tabs (dogs retract), lift the panel straight off."],
        arms="1",
        parts_note="2 squeeze tabs + base + rails + springs, cable yoke, 4 Bowden cables, 4 turned pins, 8 steel dogs, 4 feet.",
        calc=dict(squeeze_N=70.0, retain_N=300.0),
        calc_text=("Rough sizing: eight dog springs at ~5 N plus cable friction, so roughly 70 N of squeeze (the "
                   "2F-85 has up to ~235 N). Insertion ≈ 0 N. Retention: hardened dogs bearing on the boss end "
                   "rings, roughly 300 N or more before the PLA bosses yield, since the load goes into the stiff "
                   "corner nodes."),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm location from the datum + diamond pins; the relieved pins tolerate ±0.6 mm boss error.",
        pros=["Grasp-only robot program, like C7, with zero insertion force.",
              "Load path into the stiff boss nodes (no slender-bar bending).",
              "Pins locate the panel precisely and the dogs form a strong form fit."],
        cons=["Most mechanism of any option: cables, eight dogs, springs.",
              "Cable friction and adjustment; tab squeeze force grows with cable drag.",
              "Small dogs in a Ø19.6 pin: careful detailing needed for strength."],
        variants=["Push-rod linkage instead of cables.", "Two pins (diagonal) instead of four.",
                  "Off-the-shelf ball-lock pins with a cable-pulled release."],
        tests=["Squeeze force versus cable routing.", "Dog engagement and pull-out on a printed boss.",
               "Seating force with bosses displaced ±0.3 mm (exact-constraint pin set)."],
        revision=("Rev B: the four identical Ø19.6 pins became one round datum, one diamond and two Ø18.8 relieved "
                  "pins, so printed boss-position error (±0.3 mm) can no longer jam or preload the pins (F4)."),
        ratings=dict(robot_simplicity=5, insertion_force=5, retention=5, removability=5,
                     tolerance=4, parts=1, robustness=3, bar_loading=5),
    )
    grasp = [dict(jaw=2 * TAB_OUT, center=(0, 0, TAB_GRIP_Z), yaw=0)]
    return Concept("C15", "C15 · Squeeze-release bore pins", locked, states={"insert": insert}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")
