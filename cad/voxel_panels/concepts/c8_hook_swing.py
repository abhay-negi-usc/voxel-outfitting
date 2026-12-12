"""C8 - Hook-and-swing: hook one edge under a corner strut, swing down, snap the far side.

Two rigid J-hooks on the -X edge go into the face window while the panel is tilted 6 deg;
a 9 mm slide puts their tongues under the -X corner strut; swinging the panel flat about that
edge drops a single C1-style snap pin into the +X bore. Only one snap is ever pushed.

Rev B: the snap pin is C1's spring-backed nose (stainless leaf spring carries the barb preload)
and the hook brackets are slotted so they float along X (exact constraint with the snap nose)."""
from __future__ import annotations

from build123d import Box, Pos, Rot

from ..common import (C_COTS, C_FDM2, C_MACH, Concept, HANDLE_JAW, NOSE_LOOSE_D, Part, Z_SHEET_TOP,
                      at_bore, common_parts, foot, handle_center_z, pilot_nose)
from ..voxel import BORES
from .c1_bore_snap import C_SPRING, SPRING_T, SPRING_W, snap_forces, sprung_snap_nose

TILT = 6.0
SLIDE = 9.0
HINGE = (-121.0, 0.0)          # (x, z) of the swing axis (parallel to Y), at the hook pad corner
HOOK_Y = 22.0


def hook(y0: float):
    pad = Pos(-113.5, y0, 2.3) * Box(15, 10, 3.4)                  # Z 0.6..4 over the strut top
    shank = Pos(-109, y0, -4.4) * Box(6, 8, 10.8)                  # Z -9.8..1
    tongue = Pos(-112.75, y0, -8.0) * Box(13.5, 8, 4)              # X -119.5..-106, Z -10..-6
    return pad + shank + tongue


def pose(dx: float, dz: float, tilt: float):
    hx, hz = HINGE
    return lambda s: Pos(dx, 0, dz) * Pos(hx, 0, hz) * Rot(0, -tilt, 0) * Pos(-hx, 0, -hz) * s


def insert_path() -> list:
    p = []
    for i in range(7):                       # lower, tilted and offset
        p.append(pose(SLIDE, 30 * (1 - i / 6), TILT))
    for i in range(1, 5):                    # slide under the strut
        p.append(pose(SLIDE * (1 - i / 4), 0, TILT))
    for i in range(1, 7):                    # swing down
        p.append(pose(0, 0, TILT * (1 - i / 6)))
    return p


def build() -> Concept:
    # slotted hook mounting (3.4 x 6 mm slots along X): the hooks float +/-1.3 mm in X
    rects = [(-113.5 + dx, s * HOOK_Y, 6.0, 3.4, 0.0) for s in (1, -1) for dx in (-4, 4)]
    parts = common_parts(feet=False, rects=rects, skip_flanges=(2,))
    parts = [p for p in parts if not (p.name.startswith("M3 button screw") and p.shape.center().X < -100)]
    nose, spring, g, sp = sprung_snap_nose(return_deg=45.0)
    parts.append(Part("Snap foot (far side) 1", foot(0) + at_bore(nose, 0), "PETG (FDM)", "fdm",
                      C_FDM2, rigid=False))
    parts.append(Part("Leaf spring (snap) 1", at_bore(spring, 0), "Stainless", "cots", C_SPRING,
                      explode=-12, rigid=False))
    for k in (1, 3):
        parts.append(Part(f"Locating foot (relieved) {k+1}", foot(k) + pilot_nose(k, NOSE_LOOSE_D, 10.0),
                          "PETG (FDM)", "fdm", C_FDM2))
    for i, s in enumerate((1, -1)):
        parts.append(Part(f"Hook bracket {i+1}", hook(s * HOOK_Y), "Al 6061-T6", "machined", C_MACH,
                          explode=-25))
        for dx in (-4, 4):
            parts.append(Part(f"M3 button screw (hook) {2*i+(dx>0)+1}",
                              Pos(-113.5 + dx, s * HOOK_Y, Z_SHEET_TOP + 0.8) * Box(5.7, 5.7, 1.65),
                              "Steel", "cots", C_COTS, explode=70))
    petg, calc = snap_forces(g, sp["P_steel"], 2, 30.0, 45.0)
    info = dict(
        short="Hook-and-swing",
        family="Motion-based (tilt, slide, swing)",
        tagline="Hang the bottom edge on a strut, swing the top in, one snap clicks.",
        principle=(
            "On the wall, the bottom edge carries two rigid machined J-hooks (no flange on that edge). The robot "
            f"brings the panel in tilted {TILT:.0f}° with the bottom edge nearest the wall and {SLIDE:.0f} mm high, so the "
            "hooks pass through the face window. Sliding 9 mm down drops the hook tongues behind the bottom "
            "corner strut, with the hook pads resting on its face, so the strut is captured like a hinge pin and "
            "the panel's weight keeps it there. The panel then swings flat about that edge and a single split "
            "snap pin clicks into the top bore. Relieved noses in the side bores keep it square."),
        actuation="Tilted approach → in → 9 mm slide down → swing the top in (one arm, Cartesian path).",
        install=["Grasp the handle; approach with the panel tilted 6° (bottom edge nearest the wall), 9 mm high.",
                 "Move in until the hook tongues are behind the bottom strut's face.",
                 "Slide 9 mm down: the tongues drop behind the strut; gravity holds them there.",
                 f"Swing the top in about the hooks; the top snap clicks (~{calc['total_insert_N']:.0f} N).",
                 "Release and retract."],
        remove=[f"Pull the top out (~{calc['total_retain_N']:.0f} N unsnaps it), tilt 6°, raise 9 mm, move away from the wall."],
        arms="1",
        parts_note="2 machined hooks (slotted mounting), 1 snap foot with stainless leaf spring, 2 relieved locating feet, sheet without the hook-side flange, handle.",
        calc=calc,
        calc_text=(f"Only one snap pin is pushed: about {calc['total_insert_N']:.0f} N to click and "
                   f"{calc['total_retain_N']:.0f} N to unclick. Steel leaf spring {SPRING_W:.0f} × {SPRING_T} mm "
                   f"carries {100*calc['steel_share']:.0f} % of the leg stiffness ({sp['strain_pct']:.2f} % steel strain), "
                   "so the single snap keeps its retention over time and temperature. The hook edge is a rigid "
                   "form fit that cannot pull out while the far side is held; overall retention is set by the "
                   "single snap."),
        capture="Hooks have ~3.5 mm window margin while moving in; the swing then self-centres on the hook line.",
        pros=["Lowest push force of the snap options (one pin), and one edge is a rigid hinge.",
              "Very few parts; nothing moves inside the panel.",
              "On a wall, gravity seats the hooks: the familiar 'hang and swing' motion used for real cladding and cabinet panels."],
        cons=["Needs a planned tilted, sliding approach (more path planning, more vision accuracy).",
              "Needs ~9 mm of free space beside the hook edge while tilted.",
              "Asymmetric: retention is weaker on the snap side (one spring-backed snap)."],
        variants=["A second spring-backed snap on a strut clip beside the far bore for more retention.",
                  "Hooks on the bar near a node instead of the strut.",
                  "Ball detent (C3-style) in place of the snap."],
        tests=["Tilted-approach success rate versus vision error.", "Pull-off at the snap side.",
               "Snap-side retention after 24 h at 40 °C with the panel hanging (expect < 10 % loss)."],
        ratings=dict(robot_simplicity=3, insertion_force=4, retention=3, removability=4,
                     tolerance=4, parts=4, robustness=4, bar_loading=4),
        revision=("Rev B: the single top snap is now spring-backed (stainless leaf spring carries the barb "
                  "preload) so it no longer creeps loose, and the hooks float in slots to avoid fighting the snap nose."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C8", "C8 · Hook-and-swing", parts, info=info, section=("Y", (-110.0, HOOK_Y), 22.0),
                   grasp=grasp, path=insert_path())
