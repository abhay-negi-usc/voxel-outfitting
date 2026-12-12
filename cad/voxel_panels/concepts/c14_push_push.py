"""C14 - Push-push (click-pen) centre latch: push the handle once to lock, again to release.

The handle sits on a plunger in a centre housing with a heart-cam (click-pen) track. With the
panel seated, pushing the handle 10 mm drives a 45 deg cone down between four radial bolts and
pushes them 6 mm out under the corner struts; the cam holds the plunger down (locked). A
second push releases the cam: a spring lifts the plunger, return springs pull the bolts in,
and the same handle lifts the panel off."""
from __future__ import annotations

from build123d import Box, Cone, Cylinder, Pos

from ..common import C_COTS, C_FDM, C_MACH, Concept, HANDLE_JAW, Part, common_parts, handle_center_z
from ._central import HOUSING_TOP, TIP_LOCKED, Z_BOLT_TOP, BOLT_T, bolt_parts, housing, plunger
from ._shared import capture_range, locating_feet

PLUNGER_TRAVEL = 10.0
BOLT_TRAVEL = 6.0
R_IN_OPEN = 22.0
CONE_H = 7.0
Z_CONE_BOT_LOCKED = (Z_BOLT_TOP - BOLT_T / 2) - BOLT_TRAVEL       # contact 6 mm up the cone when locked


def mech(locked: bool) -> list[Part]:
    lift = 0.0 if locked else PLUNGER_TRAVEL
    zc = Z_CONE_BOT_LOCKED + lift
    cone = Pos(0, 0, zc + CONE_H / 2) * Cone(R_IN_OPEN, R_IN_OPEN + CONE_H, CONE_H)
    rod, handle = plunger(lift, zc + CONE_H)
    off = BOLT_TRAVEL if locked else 0.0
    parts = bolt_parts(R_IN_OPEN + off, TIP_LOCKED - BOLT_TRAVEL + off, 0.0, "Latch bolt")
    cam = Pos(17.5, 0, HOUSING_TOP - 8) * Box(4, 6, 10)            # heart-cam follower pin (visual)
    spring = Pos(0, 0, HOUSING_TOP + 1 + lift / 2) * (Cylinder(9, 2 + lift) - Cylinder(7, 20))
    parts += [housing(),
              Part("Plunger + cone", rod + cone, "Al 6061-T6", "machined", C_MACH, explode=-35),
              Part("Grasp handle (on plunger)", handle, "PETG (FDM)", "fdm", C_FDM, explode=90),
              Part("Heart-cam follower", cam, "Steel", "cots", C_COTS, explode=55),
              Part("Plunger return spring", spring, "Steel", "cots", C_COTS, explode=70)]
    return parts


def build() -> Concept:
    base = common_parts(feet=False, handle=False, extra_holes=[(0, 0, 12.8)]) + locating_feet(length=16.0)
    locked = base + mech(True)
    insert = base + mech(False)
    info = dict(
        short="Push-push click latch",
        family="Centre mechanism, push-set positive lock",
        tagline="Seat the panel, push the handle once more: click, locked. Push again to release.",
        principle=(
            "This is the click-pen (push-push) principle scaled up. The handle rides on a plunger in a "
            "centre housing whose heart-shaped cam track gives two rest positions, up and down. With the "
            f"panel seated, a further {PLUNGER_TRAVEL:.0f} mm push on the handle drives a 45° cone between four "
            f"radial steel bolts, pushing them {BOLT_TRAVEL:.0f} mm out under the corner struts (stopping short of "
            "the bosses). The cam then holds the plunger down: locked. A second push frees the cam; the "
            "plunger spring lifts it, small return springs pull the bolts in, and the panel lifts off by "
            "the same handle."),
        actuation="Push to seat, then one more push (same direction) to lock. Remove: push, then lift.",
        install=["Grasp the handle (plunger up, bolts retracted).",
                 "Approach; pilot noses locate the panel; seat it (~10 N).",
                 f"Keep pushing: the handle travels {PLUNGER_TRAVEL:.0f} mm, the cone drives the bolts out (~30 N), click.",
                 "Release the handle: it stays down, locked."],
        remove=["Push the handle again (click releases it), let it rise, and lift the panel by the handle."],
        arms="1",
        parts_note="Plunger + cone, heart-cam housing, 4 steel bolts with guides and return springs, 4 locating feet.",
        calc=dict(seat_N=10.0, click_N=30.0, retain_N=200.0),
        calc_text=("Rough sizing: seating about 10 N, then about 30 N to drive the cone against the bolt return "
                   "springs and the click spring. Retention: rigid bolts under the four struts, positively held "
                   "by the cam; roughly 200 N before the 5 × 5 struts bend (struts are short and next to the "
                   "boss nodes)."),
        capture=f"About ±{capture_range(16.0):.1f} mm (pilot noses); bolts clear the window by ~2.5 mm while retracted.",
        pros=["One push direction for everything: no twist, no squeeze, no second arm.",
              "Positive lock with a crisp click (force-sensed).",
              "Same handle carries, locks, unlocks and removes."],
        cons=["Click mechanism (heart cam) wear and dirt sensitivity.",
              "Panel state is ambiguous if a click is missed; needs a visual indicator (handle height).",
              "More parts at the centre; bolts only ~3.5 mm under each strut."],
        variants=["Bolts at ±20 mm beside each boss for more strut engagement.",
                  "Off-the-shelf push-to-close latch cartridges at each strut."],
        tests=["Click reliability over 200 cycles.", "Bolt engagement with ±2 mm placement error."],
        ratings=dict(robot_simplicity=4, insertion_force=4, retention=4, removability=5,
                     tolerance=3, parts=2, robustness=3, bar_loading=4),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(HOUSING_TOP)), yaw=0)]
    return Concept("C14", "C14 · Push-push click latch", locked, states={"insert": insert}, info=info,
                   section=("Y", (64.0, 0.0), 98.0), grasp=grasp, sweep_state="insert")
