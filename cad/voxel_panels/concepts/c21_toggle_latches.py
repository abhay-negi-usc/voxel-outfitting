"""C21 - Over-centre toggle latches: four lever-operated hooks that draw up under the struts.

Each edge carries a small toggle (draw) latch, the kind sold for tool cases and fixtures, mounted so its hook
drops through a slot in the skin beside a corner strut. With the lever up, the hook hangs with
its toe swung inward and clears the strut. Pressing the lever flat (a ~25 N push with the
closed gripper) swings the toe out under the strut and the toggle link goes over centre,
drawing the hook up ~0.8 mm: the panel feet are clamped onto the bosses with a set preload and
the latch cannot open under load. Lifting the lever reverses it. Removal never loads the voxel,
nothing wears, and four flat levers are an unmistakable 'locked' signal for the D415."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import (grasp_handle, C_COTS, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, common_parts,
                      handle_center_z, rot_k)
from ._shared import capture_range, locating_feet

P_LEVER = (86.0, 0.0, Z_SHEET_TOP + 12.0)     # lever pivot (axis along local Y)
P_HOOK = (111.5, 0.0, Z_SHEET_TOP + 7.0)      # hook pivot
LEVER_OPEN = -50.0                            # lever rotation about local Y in the open state
HOOK_OPEN = 15.0                              # hook rotation (toe inward) in the open state
Z_TOE = (-8.6, -5.6)                          # toe 0.6 mm under the strut (closed by the draw)


def _about(shape, p, deg):
    return Pos(*p) * Rot(0, deg, 0) * Pos(-p[0], -p[1], -p[2]) * shape


def bracket():
    base = Pos(97, 0, Z_SHEET_TOP + 1.0) * Box(42, 22, 2.0)
    cheeks = None
    for s in (-1, 1):
        c = Pos(92, s * 8.0, Z_SHEET_TOP + 8.0) * Box(30, 2.5, 12)
        h = Pos(P_HOOK[0], s * 8.0, Z_SHEET_TOP + 5.0) * Box(9, 2.5, 8)
        c = c + h
        cheeks = c if cheeks is None else cheeks + c
    return base + cheeks


def lever(open_: bool):
    z = P_LEVER[2]
    arm = Pos(103, 0, z) * Box(46, 10, 4)
    knob = Pos(122, 0, 0) * grasp_handle(z0=z + 2.0, yaw=90)                 # standard grasp key
    cam = Pos(P_LEVER[0], 0, z) * Rot(90, 0, 0) * Cylinder(5, 10)
    s = arm + knob + cam
    return _about(s, P_LEVER, LEVER_OPEN) if open_ else s


def hook(open_: bool):
    x0, x1 = P_HOOK[0] - 1.5, P_HOOK[0] + 1.5
    ztop = P_HOOK[2] + 2.0
    bar = Pos((x0 + x1) / 2, 0, (ztop + Z_TOE[0]) / 2) * Box(3, 10, ztop - Z_TOE[0])
    toe = Pos((x0 + 119.0) / 2, 0, sum(Z_TOE) / 2) * Box(119.0 - x0, 10, Z_TOE[1] - Z_TOE[0])
    s = bar + toe
    return _about(s, P_HOOK, HOOK_OPEN) if open_ else s


def disc_springs(open_: bool):
    """Rev B: a stack of four steel disc springs on the hook's draw stud, between the hook pivot block and the
    toe bar: the over-centre draw compresses the stack (~1 mm) instead of straining the PLA strut, so the
    clamp preload is carried by metal and strut creep only relaxes it slightly."""
    st = None
    z0 = Z_SHEET_TOP + 2.2
    for i in range(4):
        d = Pos(P_HOOK[0], 0, z0 + 0.5 + i * 1.0) * (Cylinder(5.5, 0.8) - Cylinder(2.0, 2))
        st = d if st is None else st + d
    x0, x1 = P_HOOK[0] - 1.5, P_HOOK[0] + 1.5
    st = st - Pos((x0 + x1) / 2, 0, z0 + 2) * Box(3.0, 10.0, 6.0)      # the draw stud passes through the bar
    return _about(st, P_HOOK, HOOK_OPEN) if open_ else st


def latch_parts(open_: bool) -> list[Part]:
    out = []
    for k in range(4):
        out += [Part(f"Latch bracket {k+1}", rot_k(bracket(), k), "Stainless", "cots", C_COTS, explode=60),
                Part(f"Toggle lever {k+1}", rot_k(lever(open_), k), "Stainless", "cots", "#7d8288", explode=75),
                Part(f"Draw hook {k+1}", rot_k(hook(open_), k), "Stainless", "cots", "#c0392b", explode=-20),
                Part(f"Hook disc springs {k+1}", rot_k(disc_springs(open_), k), "Steel (disc springs)", "cots",
                     "#d4ac0d", explode=-20, rigid=False)]
    return out


def build() -> Concept:
    slots = []
    for k in range(4):
        a = math.radians(90 * k)
        slots.append((P_HOOK[0] * math.cos(a), P_HOOK[0] * math.sin(a), 12.0, 13.0, 90 * k))
    base = common_parts(feet=False, rects=slots) + locating_feet(length=16.0)
    locked, insert = base + latch_parts(False), base + latch_parts(True)
    info = dict(
        short="Over-centre toggle latches",
        family="Catalogue-style toggle (draw) latches, robot-pressed",
        tagline="Seat, then press four levers flat: hooks swing under the struts and draw the panel down. Lift them to remove.",
        principle=(
            "Each edge has a stainless toggle latch, the over-centre kind used on tool cases and fixtures, whose hook drops "
            "through a 12 × 13 mm slot in the skin beside a corner strut. Lever up: the hook hangs with its toe "
            f"swung {HOOK_OPEN:.0f}° inward, clear of the strut, so the panel drops straight on. Pressing the lever flat "
            "swings the toe out under the strut and carries the toggle link over centre, drawing the hook up "
            "~0.8 mm. The draw goes through a stack of four steel disc springs on the hook's stud, so the stack, not "
            "the PLA strut, stores the clamp preload (~40 N over ~1 mm of spring travel): strut creep of a few "
            "tenths of a millimetre only lowers the preload a little, and strut-height error no longer swings it "
            "from 0 to 100 N. A pull on the panel only pushes the toggle further into its stop. Lifting the lever reverses everything. "
            "Removal never loads the voxel, there is no spring or snap to wear, and the lever position is "
            "a large, unambiguous lock indicator for the D415."),
        actuation="Seat (one arm, ~10 N), then press each lever flat (~25 N); remove: lift each lever, then lift the panel.",
        install=["Arm 1 places the panel by its handle; the pilot noses locate it (~10 N).",
                 "Arm 2 (or arm 1 after letting go) presses each lever tip down with the closed fingers (~25 N each).",
                 "Check all four levers are flat (D415) and release."],
        remove=["Arm 2 grasps each lever knob and swings it up (an arc about the lever pivot).",
                "Lift the panel off by its handle (~0 N)."],
        arms="1–2",
        parts_note="4 toggle latches (bracket, lever, hook + disc-spring stack), 4 locating feet, sheet with 4 slots, handle.",
        calc=dict(seat_N=10.0, press_N=25.0, retain_N=200.0, preload_N=40.0),
        calc_text=("Rough sizing: lever press ~25 N each (sets ~40 N of clamp preload per hook through the over-centre "
                   "link) into a four-disc stack of ~40 N/mm, so 0.3 mm of strut creep or height error moves the preload by "
                   "only ~12 N instead of losing it. Retention: four rigid hooks under the corner struts, roughly 200 N "
                   "before the struts bend (as C14), with no rattle thanks to the preload. Each lever lifts with ~15 N."),
        capture=f"About ±{capture_range(16.0):.1f} mm (pilot noses); hooks clear the struts by ~1.5 mm while open.",
        pros=["Over-centre lock: positive, preloaded and self-holding; the preload lives in steel disc springs, not in the PLA.",
              "Infinite cycles; removal puts no load on the voxel.",
              "Lock state is obvious to the camera (flat levers) and robust to dirt.",
              "Close to catalogue hardware: buy, don't design."],
        cons=["Four extra robot actions (press each lever) and four more to remove.",
              "Hooks engage only ~3.5 mm under each strut (boss behind).",
              "Levers stand proud of the skin (~25 mm)."],
        variants=["Two latches on opposite edges plus two pilot noses (half the actions, ~100 N retention).",
                  "One central lever driving four hooks through rods (one action)."],
        tests=["Preload versus hook adjustment.", "Hook engagement with ±2 mm placement error.",
               "Lever press and lift forces with the 2F-85 fingertips.",
               "Preload retained after a week at 40 °C (disc-spring stack vs rigid hook)."],
        revision=("Rev B: a steel disc-spring stack in each draw hook now carries the clamp preload, so creep of "
                  "the PLA corner struts no longer bleeds it away (F7)."),
        ratings=dict(robot_simplicity=3, insertion_force=5, retention=4, removability=5,
                     tolerance=4, parts=3, robustness=5, bar_loading=4),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C21", "C21 · Over-centre toggle latches", locked, states={"insert": insert}, info=info,
                   section=("Y", (100.0, 0.0), 30.0), grasp=grasp, sweep_state="insert")
