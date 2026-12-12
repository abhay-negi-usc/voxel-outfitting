"""C16 - Slam latches with a pull-handle release.

Four spring-loaded steel latch bolts sit on the X/Y axes with a 45 deg bevel on their lower
outer edge. As the panel seats, each corner strut cams its bolt inward; once past the strut
the bolt springs out underneath (door-latch principle). The handle is on a stiffly sprung
plunger tied to the bolts by four short cables: carrying the panel doesn't move it, but a
deliberate pull (> ~30 N) lifts the plunger and retracts all four bolts, then lifts the panel."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import C_COTS, C_FDM, C_MACH, Concept, HANDLE_JAW, Part, common_parts, handle_center_z, rot_k
from ._central import HOUSING_TOP, TIP_LOCKED, Z_BOLT_TOP, BOLT_T, bolt_parts, housing, plunger
from ._shared import capture_range, locating_feet

BEVEL = 4.0
R_IN = 30.0


def cables(lift: float):
    out = None
    z0, z1 = -3.0 + lift, Z_BOLT_TOP - BOLT_T / 2
    for k in range(4):
        dx, dz = R_IN - 6, z1 - z0
        L = math.hypot(dx, dz)
        c = Pos(6 + dx / 2, 0, z0 + dz / 2) * Rot(0, 90 - math.degrees(math.atan2(dz, dx)), 0) * Cylinder(1.0, L)
        c = rot_k(c, k)
        out = c if out is None else out + c
    return out


def mech() -> list[Part]:
    rod, handle = plunger(0.0, -4.0)
    yoke = Pos(0, 0, -3.0) * Cylinder(8, 3)
    springs = None
    for k in range(4):
        s = rot_k(Pos(R_IN - 5, 0, Z_BOLT_TOP - BOLT_T / 2) * Rot(0, 90, 0) * Cylinder(2.5, 10), k)
        springs = s if springs is None else springs + s
    hs = Pos(0, 0, HOUSING_TOP + 1.5) * (Cylinder(10, 3) - Cylinder(7, 20))
    return bolt_parts(R_IN, TIP_LOCKED, BEVEL, "Slam bolt") + [
        housing(),
        Part("Release plunger + yoke", rod + yoke, "Al 6061-T6", "machined", C_MACH, explode=-35),
        Part("Grasp / release handle", handle, "PETG (FDM)", "fdm", C_FDM, explode=90),
        Part("Release cables", cables(0.0), "Steel", "cots", "#2b2b2b", explode=-30),
        Part("Bolt springs", springs, "Steel", "cots", C_COTS, explode=-20),
        Part("Plunger preload spring", hs, "Steel", "cots", C_COTS, explode=70)]


def build() -> Concept:
    base = common_parts(feet=False, handle=False, extra_holes=[(0, 0, 12.8)]) + locating_feet(length=16.0)
    parts = base + mech()
    for p in parts:
        if p.name.startswith("Slam bolt"):
            p.rigid = False                        # bolts retract as the strut cams them in
    info = dict(
        short="Slam latches, pull to release",
        family="Spring latch bolts (door-latch principle)",
        tagline="Push the panel on and the bevelled bolts slam under the struts; pull the handle to release.",
        principle=(
            "Four steel latch bolts on the X/Y axes are pushed outward by springs and have a 45° bevel on "
            "the lower outer edge, like a door latch. As the panel seats, each corner strut cams its bolt "
            "inward; once the bolt passes below the strut it snaps back out, and its flat top face sits "
            "under the strut. Pulling on the panel cannot open it. The grasp handle rides on a stiffly "
            "sprung plunger tied to the four bolts by short cables. The panel's weight never lifts the "
            "plunger, so it stays latched while carried, but a deliberate pull of more than ~30 N retracts "
            "all four bolts and then lifts the panel."),
        actuation="Install: push. Remove: pull the handle (it unlatches before it lifts).",
        install=["Grasp the handle; approach; pilot noses locate the panel.",
                 "Push to seat (~40 N): four clicks as the bolts slam under the struts.",
                 "Release the handle and retract."],
        remove=["Grasp the handle and pull: ~30 N lifts the plunger and retracts the bolts, then the panel comes off."],
        arms="1",
        parts_note="4 bevelled steel bolts with guides and springs, plunger + yoke + 4 cables, housing, 4 locating feet.",
        calc=dict(total_insert_N=40.0, release_pull_N=30.0, retain_N=200.0),
        calc_text=("Rough sizing: about 10 N per bolt to cam it in (45° bevel), so ~40 N to seat. Release takes "
                   "~30 N on the handle (plunger preload), well above the panel's ~6 N weight. Retention is a "
                   "positive form fit, roughly 200 N before the struts bend."),
        capture=f"About ±{capture_range(16.0):.1f} mm (pilot noses); the bevel accepts ~3 mm of approach error per bolt.",
        pros=["Install is a single push with no extra motion; removal is a single pull on the same handle.",
              "Latched panels can't be pulled off by accident (pull on the panel, not the handle).",
              "Simple, well-understood latch hardware; springs are catalogue parts."],
        cons=["Cables add friction and need adjustment.",
              "Bolts only ~3.5 mm under each strut (boss behind); needs good placement.",
              "The handle must be grasped for removal; a lost handle means a locked panel."],
        variants=["Off-the-shelf cabinet slam latches mounted to engage the struts.",
                  "Bolts beside each boss (±20 mm) for more engagement."],
        tests=["Latch engagement and pull-out versus placement error.", "Release force consistency over 200 cycles."],
        ratings=dict(robot_simplicity=5, insertion_force=4, retention=4, removability=5,
                     tolerance=3, parts=3, robustness=4, bar_loading=4),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(HOUSING_TOP)), yaw=0)]
    return Concept("C16", "C16 · Slam latches, pull to release", parts, info=info,
                   section=("Y", (64.0, 0.0), 98.0), grasp=grasp)
