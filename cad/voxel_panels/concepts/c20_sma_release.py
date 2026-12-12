"""C20 - Push-in bore dogs with a gripper-powered SMA release (no battery on the panel).

Same turned pins and Bowden cables as C15, but the dogs have a 45 deg lead bevel on their
lower outer edge: pushing the panel on, the bore cams them in and they spring out behind the
boss ends (flat tops: a pull cannot back-drive them). To release, the 2F-85 closes on the
handle with fingertip pads that carry two spring contacts; ~2 A for ~1 s heats a catalogue
SMA linear actuator, which pulls the cable yoke and retracts all eight dogs. No battery,
radio or electronics live on the panel: power and the 'command' arrive only through the grasp.
Install = push; removal = grasp + 1 s pulse + lift (0 N on the voxel)."""
from __future__ import annotations

from build123d import Box, Cylinder, Plane, Polygon, Pos, extrude

from ..common import (C_COTS, C_FDM, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, at_bore,
                      common_parts, foot, grasp_handle, handle_center_z)
from .c15_squeeze_bore_pins import DOG_IN, DOG_OUT, DOG_Z, cables, pin_body
from ._joins import BORE_PIN_ROLES, OVERRIDE_TRAVEL, exact_pin, override_key

BEVEL = 2.0
ACT = (0.0, 32.0)                  # SMA actuator position on the skin, beside the handle
OVR = (-36.0, -36.0)               # rev B: mechanical override pull key (diagonal, clear of the grasp)


def dogs(locked: bool):
    """Two dogs along local +/-Y with a lead bevel on the lower outer edge."""
    lo, hi = DOG_OUT if locked else DOG_IN
    z0, z1 = DOG_Z
    d = None
    for s in (-1, 1):
        pts = [(lo, z0), (hi - BEVEL, z0), (hi, z0 + BEVEL), (hi, z1), (lo, z1)]
        prof = Polygon(*[(s * y, z) for y, z in pts], align=None)
        b = extrude(Plane.YZ * prof, amount=3.0, both=True)
        d = b if d is None else d + b
    return d


def handle_with_pads():
    h = grasp_handle()
    zc = handle_center_z()
    pads = None
    for s in (-1, 1):
        p = Pos(s * (HANDLE_JAW / 2 - 0.3), 0, zc) * Box(0.6, 14, 12)
        pads = p if pads is None else pads + p
    return h - pads, pads


def build_parts(locked: bool) -> list[Part]:
    parts = common_parts(feet=False, handle=False, extra_holes=[(0.0, 14.0, 5.0), (OVR[0], OVR[1], 5.0)])
    h, pads = handle_with_pads()
    act = Pos(ACT[0], ACT[1], Z_SHEET_TOP + 7) * Box(52, 15, 14)
    cover = Pos(ACT[0], ACT[1], Z_SHEET_TOP + 0.75) * Box(60, 22, 1.5)
    yoke = Pos(0, 0, 2.0) * Cylinder(14, 2.4)
    parts += [Part("Grasp handle (contact pads)", h, "PETG (FDM)", "fdm", C_FDM, explode=90),
              Part("Gold contact pads", pads, "Stainless", "cots", "#d4af37", explode=90),
              Part("SMA linear actuator (9.5 mm stroke)", act, "Electronics", "cots", "#3b4a59", explode=70),
              Part("Actuator mount", cover, "PETG (FDM)", "fdm", C_FDM2, explode=65),
              Part("Bowden cables + yoke", cables() + yoke, "Steel", "cots", "#2b2b2b", explode=-8)]
    # rev B: robot-operable mechanical override on the same yoke (pull the key ~10 mm = dogs in)
    parts += override_key(OVR[0], OVR[1], yaw=-45.0, cable_to=(-10.0, -10.0))
    for k in range(4):
        parts.append(Part(f"Standoff foot {k+1}", foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 6), k),
                          "PETG (FDM)", "fdm", C_FDM2))
        pin = exact_pin(pin_body, BORE_PIN_ROLES[k])          # rev B: round datum / relieved / diamond
        parts.append(Part(f"Dog pin {k+1}", at_bore(pin, k), "Al 6061-T6", "machined", C_MACH, explode=-15))
        parts.append(Part(f"Bevelled dogs {k+1}", at_bore(dogs(locked), k), "Steel", "machined", "#c0392b",
                          explode=-15, rigid=False))
    return parts


def build() -> Concept:
    locked, released = build_parts(True), build_parts(False)
    info = dict(
        short="Push-in dogs, SMA release",
        family="Spring dogs with an electrical release through the grasp",
        tagline="Push on: bevelled dogs click behind the bosses. Grasp + 1 s pulse through the fingertips: they retract.",
        principle=(
            "C15's turned pins sit in the four boss bores, but the steel dogs have a 45° lead bevel on their "
            "lower outer edge. Pushing the panel on, the bore cams each dog in; below the boss end it springs "
            "out, and its flat top bears on the boss end ring, so pulling on the panel cannot open it. To "
            "release, the 2F-85 closes on the handle with custom fingertip pads carrying spring contacts that "
            "meet two gold pads on the handle flats. About 2 A for ~1 s heats a twin-wire SMA linear "
            "actuator (Miga-type, ~40 N over ~9.5 mm, 2.5x the dog-spring load), which pulls the Bowden-cable "
            "yoke and draws all eight dogs in. If the pulse fails (contacts, wire, drag), the robot has a "
            "purely mechanical backup: a red override key on the diagonal, a standard 31 mm grasp key on a "
            "spring-returned stem whose steel cable pulls the same yoke. Gripping it and pulling ~10 mm "
            "retracts all eight dogs; at the end of its stroke the key bottoms on its stop, so the same pull "
            "lifts the panel off. The pins are an exact-constraint set (round datum, opposite diamond, two "
            "Ø18.8 relieved), so boss-position error cannot jam them. The panel carries no battery, radio "
            "or electronics."),
        actuation="Install: push. Remove: grasp (contacts close), 1 s current pulse, lift.",
        install=["Grasp the handle; approach; the pins self-locate in the bores.",
                 "Push to seat (~40 N): eight clicks as the dogs pass the boss ends.",
                 "Release and retract."],
        remove=["Grasp the handle (fingertip contacts meet the pads), energise ~2 A for ~1 s: dogs retract.",
                "Lift straight off (~0 N), then cut the current (dogs spring back out, ready for re-use).",
                "Backup if the panel does not lift: grasp the red override key, pull ~10 mm (~25 N) to "
                "retract the dogs, keep pulling to lift the panel off on the key's stop."],
        arms="1",
        parts_note="4 turned pins (datum, diamond, 2 relieved), 8 bevelled dogs + springs, 4 Bowden cables + yoke, twin-wire SMA actuator, contact pads, handle, override pull key + cable, 4 feet.",
        calc=dict(total_insert_N=40.0, retain_N=300.0, current_A=2.0, pulse_s=1.0, sma_N=40.0,
                  override_pull_N=25.0, override_mm=OVERRIDE_TRAVEL),
        calc_text=("Rough sizing: each bevelled dog needs ~5 N to cam in, so ~40 N to seat. Retention: flat-topped "
                   "steel dogs on the boss end rings, roughly 300 N before the PLA bosses yield (as C15). Release: "
                   "a twin-wire SMA actuator gives ~40 N over ~9.5 mm against eight ~2 N dog springs (16 N) plus "
                   "cable friction, a 2.5x margin (rev A's single ~20 N wire had ~1.2x). ~2 A at ~5 V for ~1 s, "
                   "through two spring contacts in the fingertips. Override: ~25 N over 10 mm at the red key, "
                   "well inside what the fingertip pegs hold."),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm: the pins are the locators.",
        pros=["Push-only install and zero-force removal: the voxel never sees a pull-off load.",
              "No battery, radio or firmware on the panel; it can only be released by a robot grasp.",
              "Load path into the stiff boss nodes; SMA wire has a very long cycle life at low strain.",
              "A purely mechanical override (pull key) means a failed pulse never strands the panel."],
        cons=["Needs custom 2F-85 fingertips with spring contacts and a current source on the arm.",
              "SMA is slow to cool (~2–5 s before the dogs can re-latch) and sensitive to hot environments.",
              "Same cable and small-dog detailing effort as C15; the yoke and cables are still shared by all eight dogs.",
              "The override key is a second exposed release (needs a deliberate 10 mm, ~25 N pull)."],
        variants=["A small solenoid instead of SMA (faster, heavier).",
                  "A magnet 'key' in the fingertips pulling a steel slider (no contacts at all)."],
        tests=["Release reliability versus contact force and current.", "Dog engagement and pull-out on a printed boss.",
               "Actuator cycle life at the panel's worst-case ambient temperature.",
               "Override pull force and stroke with the 2F-85; accidental-pull threshold."],
        revision=("Rev B: a 2F-85-grippable mechanical override key on the dog yoke, a 2.5x-margin twin-wire SMA, "
                  "and a round/diamond/relieved pin set remove the single-path release failure (F11) and pin "
                  "over-constraint (F4)."),
        ratings=dict(robot_simplicity=5, insertion_force=4, retention=5, removability=5,
                     tolerance=4, parts=1, robustness=4, bar_loading=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C20", "C20 · Push-in dogs, SMA release", locked, states={"insert": released},
                   info=info, section=("X", (132.32, 0.0), 30.0), grasp=grasp)
