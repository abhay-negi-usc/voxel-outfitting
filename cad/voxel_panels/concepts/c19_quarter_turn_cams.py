"""C19 - Linked quarter-turn bore cams: one 90 deg wrist twist drives four cam pins.

Each boss bore takes a fixed turned pin (it is also the locator) with a cross-slot just below
the boss end. A Ø6 cam shaft runs down the pin axis; its flat cam lobe sits between two steel
dogs. Turning the shaft 90 deg pushes both dogs out behind the boss end face, and turning it
back pulls them in again (the dogs ride in the cam's slot, so they are driven both ways:
no springs to fatigue). The four shafts are tied to a centre hub by four link rods in a
parallelogram linkage, so the rotating handle turns all four cams together.
Install = push + twist 90 deg; removal = twist back + lift (0 N on the voxel)."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import (C_COTS, C_FDM, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, at_bore,
                      common_parts, foot, grasp_handle, handle_center_z, revolve_profile)
from ..voxel import BORES, BORE_OFFSET
from ._joins import BORE_PIN_ROLES, exact_pin

DOG_Z = (-13.2, -10.6)                     # dog top 0.6 mm under the boss end face
DOG_OUT, DOG_IN = (5.5, 11.5), (2.5, 8.5)   # |local y| span of each dog: locked / open
TWIST = 90.0
R_CRANK = 20.0
Z_CRANK = (Z_SHEET_TOP + 3.0, Z_SHEET_TOP + 6.0)       # above the foot screw heads
Z_ROD = (Z_SHEET_TOP + 7.0, Z_SHEET_TOP + 9.0)
Z_HANDLE = Z_SHEET_TOP + 10.5
A0 = [90.0 * k + 45.0 for k in range(4)]   # crank angle (global) in the open state


def pin_body(r: float = 9.8):
    prof = [(0, 4.0), (7.0, 4.0), (7.0, 0.0), (r, 0.0), (r, -15.0), (7.0, -18.0), (0, -18.0)]
    p = revolve_profile(prof)
    zc, hz = sum(DOG_Z) / 2, DOG_Z[1] - DOG_Z[0] + 0.4
    p = p - Pos(0, 0, zc) * Box(6.4, 30, hz) - Pos(0, 0, zc) * Box(12.4, 6.6, hz)
    return p - Pos(0, 0, 0) * Cylinder(3.2, 30)


def dogs(locked: bool):
    lo, hi = DOG_OUT if locked else DOG_IN
    d = None
    for s in (-1, 1):
        b = Pos(0, s * (lo + hi) / 2, sum(DOG_Z) / 2) * Box(6, hi - lo, DOG_Z[1] - DOG_Z[0])
        d = b if d is None else d + b
    return d


def cam_shaft(k: int, theta: float):
    """Cam + shaft + crank of pin k, as placed on the panel (global), rotated theta from open."""
    lobe = Pos(0, 0, sum(DOG_Z) / 2) * Box(11.0, 5.0, DOG_Z[1] - DOG_Z[0] - 0.2)
    shaft = Pos(0, 0, (DOG_Z[1] + Z_CRANK[1]) / 2) * Cylinder(3.0, Z_CRANK[1] - DOG_Z[1])
    local = Rot(0, 0, theta) * (lobe + shaft)      # open: lobe along local x (radial)
    bx, by = BORES[k]
    a = math.radians(A0[k] + theta)
    arm = Pos(bx + R_CRANK / 2 * math.cos(a), by + R_CRANK / 2 * math.sin(a), sum(Z_CRANK) / 2) * \
        Rot(0, 0, A0[k] + theta) * Box(R_CRANK + 8, 8, Z_CRANK[1] - Z_CRANK[0])
    pin = Pos(bx + R_CRANK * math.cos(a), by + R_CRANK * math.sin(a), (Z_CRANK[1] + Z_ROD[1]) / 2) * \
        Cylinder(1.5, Z_ROD[1] - Z_CRANK[1])
    return at_bore(local, k) + arm + pin


def rod(k: int, theta: float):
    """Link rod k (hub pin -> crank pin); in a parallelogram it translates, never rotates."""
    bx, by = BORES[k]
    a = math.radians(A0[k] + theta)
    hx, hy = R_CRANK * math.cos(a), R_CRANK * math.sin(a)
    L = BORE_OFFSET
    ang = math.degrees(math.atan2(by, bx))
    return Pos(hx + bx / 2, hy + by / 2, sum(Z_ROD) / 2) * Rot(0, 0, ang) * \
        Box(L + 8, 6, Z_ROD[1] - Z_ROD[0])


def hub(theta: float):
    disc = Pos(0, 0, sum(Z_CRANK) / 2) * Cylinder(R_CRANK + 6, Z_CRANK[1] - Z_CRANK[0])
    boss = Pos(0, 0, (Z_SHEET_TOP + 0.5 + Z_HANDLE) / 2) * Cylinder(10, Z_HANDLE - Z_SHEET_TOP - 0.5)
    pins = None
    for k in range(4):
        a = math.radians(A0[k] + theta)
        p = Pos(R_CRANK * math.cos(a), R_CRANK * math.sin(a), (Z_CRANK[1] + Z_ROD[1]) / 2) * \
            Cylinder(1.5, Z_ROD[1] - Z_CRANK[1])
        pins = p if pins is None else pins + p
    return disc + boss + pins


def mech(theta: float) -> list[Part]:
    locked = theta > TWIST / 2
    parts = [Part("Rotating hub", hub(theta), "Al 6061-T6", "machined", C_MACH, explode=50),
             Part("Rotating grasp handle", grasp_handle(z0=Z_HANDLE, yaw=theta), "PETG (FDM)", "fdm",
                  C_FDM, explode=90)]
    for k in range(4):
        parts += [Part(f"Cam shaft + crank {k+1}", cam_shaft(k, theta), "Steel", "machined", "#9aa0a6",
                       explode=-10),
                  Part(f"Link rod {k+1}", rod(k, theta), "Al 6061-T6", "machined", C_MACH, explode=60),
                  Part(f"Cam dogs {k+1}", at_bore(dogs(locked), k), "Steel", "machined", "#c0392b",
                       explode=-15)]
    return parts


def static_parts() -> list[Part]:
    holes = [(0.0, 0.0, 12.4)] + [(x, y, 6.6) for x, y in BORES]
    parts = common_parts(feet=False, handle=False, extra_holes=holes)
    for k in range(4):
        parts.append(Part(f"Standoff foot {k+1}", foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 6), k),
                          "PETG (FDM)", "fdm", C_FDM2))
        pin = exact_pin(pin_body, BORE_PIN_ROLES[k])          # rev B: round datum / relieved / diamond
        parts.append(Part(f"Cam pin (locator) {k+1}", at_bore(pin, k), "Al 6061-T6", "machined", C_MACH,
                          explode=-15))
    parts.append(Part("Hub bearing + detent", Pos(0, 0, Z_SHEET_TOP + 0.25) *
                      (Cylinder(9, 0.5) - Cylinder(6.3, 2)), "Bronze", "cots", "#b08d57", explode=45))
    return parts


def build() -> Concept:
    base = static_parts()
    locked, insert = base + mech(TWIST), base + mech(0.0)
    info = dict(
        short="Linked quarter-turn bore cams",
        family="Integrated mechanism (wrist-driven, cam-positive both ways)",
        tagline="Seat the panel, twist the wrist 90°: four cam pins throw steel dogs behind the bosses. Twist back to remove.",
        principle=(
            "Each boss bore takes a fixed turned pin with a cross-slot just below the boss end. The pins are an "
            "exact-constraint set: pin 1 is the round Ø19.6 datum, pin 3 (opposite) a diamond pin with flats across "
            "the datum line, and pins 2 and 4 are relieved to Ø18.8 so they float ±0.6 mm and only carry dogs. "
            "A Ø6 cam shaft runs down the pin; its flat lobe sits between two steel dogs. A 90° "
            "turn swings the lobe from radial to tangential and drives both dogs out to Ø23, behind the boss "
            "end face. Turning back drives them in again: the cam moves the dogs both ways, so nothing relies "
            "on a spring. The four shafts have 20 mm cranks tied to a centre hub by four link rods. "
            "Hub radius = crank radius and rod length = bore spacing, so it is a parallelogram linkage: "
            "the rods translate, every crank copies the hub angle, and the rotating grasp handle turns all four "
            "cams with one wrist twist. The cranks and the 45°–135° working arc stay well clear of the "
            "linkage's dead points."),
        actuation="Push to seat (pins locate, ~0 N), rotate A7 +90°. Remove: rotate −90°, lift (0 N on the voxel).",
        install=["Grasp the rotating handle (open angle, held by a detent).",
                 "Approach; the datum and diamond pins locate the panel; the relieved pins float in their bores.",
                 "Seat (~0 N).",
                 "Rotate joint A7 +90° under light seat force; torque rise + detent click = locked.",
                 "Release and retract. The crank angles are visible to the D415 as a lock indicator."],
        remove=["Grasp the handle, rotate −90° (dogs are driven in), lift straight off with ~0 N."],
        arms="1",
        parts_note="4 turned pins, 4 cam shafts with cranks, 8 steel dogs, 4 link rods, hub + bearing + detent, rotating handle, 4 feet.",
        calc=dict(seat_N=5.0, twist_deg=TWIST, torque_Nm=1.0, retain_N=300.0),
        calc_text=("Rough sizing: insertion ≈ pin friction only (<5 N). Twist torque about 1 N·m (eight dogs sliding "
                   "on the lobe plus linkage friction), against ~40 N·m available at A7. Retention: steel dogs "
                   "bearing on the four boss end rings, roughly 300 N before the PLA bosses yield (same load path "
                   "as C15). Removal puts no load through the voxel: the dogs are driven in before the lift."),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm from the datum + diamond pins; the relieved pins tolerate ±0.6 mm boss error.",
        pros=["Fully reversible with the same motion backwards; no spring, snap or consumable wears.",
              "Load path into the stiff boss nodes; zero insertion and zero removal force.",
              "Lock state visible (crank angle) and sensed (A7 torque + detent).",
              "Rigid linkage: a stuck dog is forced in by the cam, not left to a spring."],
        cons=["Most moving parts after C15: 4 cam pins, 4 rods, hub.",
              "Rods and cranks sit on top of the skin (need a cover if the face must be flat).",
              "Small dogs in a Ø19.6 pin need careful detailing for strength."],
        variants=["Two diagonal cam pins instead of four (half the linkage).",
                  "Gear ring (C18 style) instead of rods, hidden under the skin.",
                  "Ramped dog tops for a few hundred newtons of clamp preload."],
        tests=["Twist torque and dog throw over 1,000 cycles.", "Pull-out on a printed boss.",
               "Linkage backlash: dog engagement at each pin.",
               "Seating force with bosses displaced ±0.3 mm (exact-constraint pin set)."],
        revision=("Rev B: four identical Ø19.6 cam pins became one round datum, one diamond and two Ø18.8 relieved "
                  "pins, so printed boss-position error can no longer jam or preload them (F4)."),
        ratings=dict(robot_simplicity=4, insertion_force=5, retention=5, removability=5,
                     tolerance=4, parts=2, robustness=4, bar_loading=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(Z_HANDLE)), yaw=TWIST)]
    return Concept("C19", "C19 · Linked quarter-turn bore cams", locked, states={"insert": insert},
                   info=info, section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")
