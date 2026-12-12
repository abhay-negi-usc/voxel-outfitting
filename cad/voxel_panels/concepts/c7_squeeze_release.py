"""C7 - Squeeze-release spring latches (the gripper's own grasp is the actuator).

The grasp handle is split: two tabs slide on rails and compression springs push them apart.
Each tab drives a post, a latch bar and a cross-head under the sheet. When the 2F-85 closes
on the tabs, the cross-heads retract inside the face window; when it opens, the springs drive
them outward under the corner strut and both adjacent diamond bars. Install = grasp, place,
release. Removal = grasp (unlocks), lift."""
from __future__ import annotations

from build123d import Box, Cylinder, Polygon, Pos, Rot, extrude

from ..common import (KEY_DEPTH, TAB_GRIP_Z, TAB_H, TAB_Z0, face_sockets, key_face, C_COTS, C_FDM, C_FDM2, C_MACH, Concept, Part, Z_SHEET_TOP, common_parts)
from ..snapfit import frame_bar_capacity
from ._shared import capture_range, locating_feet

TRAVEL = 12.0                 # per side
TAB_OUT = 34.0                # tab outer face |x| when released (jaw 68 mm)
Z_TOP = -5.6                  # cross-head top (0.6 mm under the bars)
T_PLATE = 3.0
SPRING_N = 30.0               # per side, at the released position
BASE_HALF = 10.0


def side_parts(locked: bool) -> list[Part]:
    """+X side modelled, -X side is the 180 deg copy; open state shifts inward by TRAVEL."""
    out = []
    for s, tag in ((1, "R"), (-1, "L")):
        off = 0.0 if locked else -TRAVEL
        tab = Pos(TAB_OUT - 4 + off, 0, TAB_Z0 + TAB_H / 2) * Box(8, KEY_DEPTH, TAB_H)
        tab = tab + key_face(2 * (TAB_OUT + off), TAB_Z0, TAB_H) - face_sockets(2 * (TAB_OUT + off), TAB_Z0)   # cheeks + peg sockets
        post = Pos(TAB_OUT - 4 + off, 0, 0) * Box(6, 8, 18)
        bar = Pos(57 + off, 0, Z_TOP - T_PLATE / 2) * Box(70, 14, T_PLATE)
        head2d = Polygon((92, -46), (112, -46), (118, -40), (118, 40), (112, 46), (92, 46), align=None)
        head = Pos(off, 0, Z_TOP - T_PLATE) * extrude(head2d, T_PLATE)
        x_in = TAB_OUT - 8 + off                       # tab inner face
        springs = None
        for y in (-9, 9):
            sp = Pos((BASE_HALF + x_in) / 2, y, TAB_Z0 + TAB_H / 2) * Rot(0, 90, 0) * Cylinder(3, x_in - BASE_HALF)
            springs = sp if springs is None else springs + sp
        R = Rot(0, 0, 0 if s > 0 else 180)
        out += [Part(f"Squeeze tab ({tag})", R * tab, "PETG (FDM)", "fdm", C_FDM, explode=70),
                Part(f"Latch post + bar ({tag})", R * (post + bar), "Al 6061-T6", "machined", C_MACH,
                     explode=-20),
                Part(f"Latch cross-head ({tag})", R * head, "Al 6061-T6", "machined", "#b9bdc2",
                     explode=-20),
                Part(f"Compression springs ({tag})", R * springs, "Steel", "cots", C_COTS, explode=70)]
    return out


def base_parts() -> list[Part]:
    base = Pos(0, 0, TAB_Z0 + TAB_H / 2) * Box(2 * BASE_HALF, KEY_DEPTH, TAB_H)
    rails = None
    for y in (-12, 12):
        r = Pos(0, y, TAB_Z0 + TAB_H - 3.5) * Rot(0, 90, 0) * Cylinder(2, 2 * (TAB_OUT - TRAVEL - 1))   # inside the tabs, clear of the fingers
        rails = r if rails is None else rails + r
    return [Part("Handle base (fixed)", base, "PETG (FDM)", "fdm", C_FDM2, explode=60),
            Part("Guide rails", rails, "Steel", "cots", "#9aa0a6", explode=80)]


def build() -> Concept:
    slots = [(s * (TAB_OUT - 4 - TRAVEL / 2), 0, TRAVEL + 9, 10, 0) for s in (1, -1)]
    common = common_parts(feet=False, handle=False, rects=slots) + locating_feet(length=16.0)
    locked = common + base_parts() + side_parts(True)
    insert = common + base_parts() + side_parts(False)
    bar = frame_bar_capacity(load_N=38.0, span=111.7, a=20.0)
    info = dict(
        short="Squeeze-release latches",
        family="Integrated mechanism (grasp-actuated)",
        tagline="The grasp is the actuator: squeeze to retract the latches, open the gripper to lock.",
        principle=(
            "The grasp key is replaced by two spring-loaded tabs on rails, each with a key face (cheeks + peg sockets) for the fingertips. Each tab is tied, "
            "through a slot in the sheet, to a waterjet-cut latch bar and cross-head under the "
            f"panel. Closing the 2F-85 from 68 to 44 mm pulls both cross-heads in by {TRAVEL:.0f} mm, "
            "clear of the frame, so the panel drops into the face window with no force. Opening the "
            "gripper lets the springs drive each cross-head out under a corner strut and the two "
            "adjacent diamond bars. Removal is the reverse: grasp (which unlocks it), then lift."),
        actuation="Grasp → place → release. Removal: grasp → lift. No extra motion at all.",
        install=["Grasp the two tabs (closing to 44 mm compresses the springs and retracts the latches).",
                 "Approach under impedance control; pilot noses locate the panel.",
                 "Seat the panel (~0 N: nothing touches the frame).",
                 "Open the gripper: the springs shoot the cross-heads under the struts and bars.",
                 "Retract and verify with the tag (tab gap = locked)."],
        remove=["Grasp the tabs (latches retract), lift the panel straight off."],
        arms="1",
        parts_note="Fixed handle base, 2 sliding tabs, 2 waterjet latch bars + cross-heads, 4 springs, rails, 4 locating feet.",
        calc=dict(spring_N=SPRING_N, squeeze_N=2 * SPRING_N * 1.4, bar=bar),
        calc_text=(f"Springs about {SPRING_N:.0f} N per side, so the gripper squeezes roughly {2*SPRING_N*1.4:.0f} N "
                   "(the 2F-85 has up to ~235 N). Insertion ≈ 0 N. Retention: spring-held form fit under the "
                   f"frame; pulling cannot back-drive the latches, so the limit is the 5 × 5 frame bars, "
                   f"roughly 150 N."),
        capture=f"About ±{capture_range(16.0):.1f} mm (pilot noses); about 6 mm cross-head clearance in the window while squeezed.",
        pros=["Simplest possible robot program: the same grasp/release used for carrying is the lock.",
              "Zero insertion force and zero removal force on the mobile base.",
              "Lock state is visible (tab gap) and fails safe: losing grip force locks the panel."],
        cons=["More mechanism in the panel (rails, springs, two sliders).",
              "Handle is wider (68 mm open) and the panel can only be grasped at the tabs.",
              "Loads the diamond bars like C5; window margin is ~6 mm."],
        variants=["One-sided version (one tab fixed) with half the parts.",
                  "Cable-driven latches to reach all four struts."],
        tests=["Squeeze force versus spring choice.", "Latch engagement with ±2 mm placement error."],
        ratings=dict(robot_simplicity=5, insertion_force=5, retention=4, removability=5,
                     tolerance=3, parts=2, robustness=4, bar_loading=2),
    )
    grasp = [dict(jaw=2 * TAB_OUT, center=(0, 0, TAB_GRIP_Z), yaw=0)]
    return Concept("C7", "C7 · Squeeze-release latches", locked, states={"insert": insert}, info=info,
                   section=("Y", (62.0, 20.0), 62.0), grasp=grasp, sweep_state="insert")
