"""B4 - Hang-on box: bottom hooks drop behind the bottom strut, the top swings in and a dog pin locks it.

REDESIGN (payload bay): no shaft, hub or lid recess. The top lock is a C15 dog pin in the top bore,
released by squeeze tabs on the front face through a Bowden cable in a 6 mm channel inside the top
(+X) wall; the interior is clear payload space from the floor up.


On the wall (up = face +X) a box is easiest to place the way you hang a cabinet. It comes in
tilted 6 deg (top away from the wall) and 9 mm high. Its bottom edge (-X) goes into the face
window above the bottom strut, then it moves 9 mm DOWN. Two C8-style hooks drop behind the
bottom corner strut (they hold the bottom edge against the wall) and a Ø8 hanger pin settles
on the lower wall of the bottom boss bore (it carries the weight into the stiffest node).
Gravity keeps all of that seated. The top then swings in about the bottom edge, the relieved top pin
enters the top (+X) bore with its dogs held in by the squeezing grasp, and opening the gripper
lets the dogs spring out behind the top boss ring, which takes the constant peel moment."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot

from voxel_panels.common import (TAB_GRIP_Z, C_FDM2, C_MACH, NOSE_LOOSE_D, Z_SHEET_TOP, Concept, Part, at_bore, common_parts,
                                 foot, pilot_nose, revolve_profile)
from voxel_panels.concepts import c7_squeeze_release as c7
from voxel_panels.concepts import c15_squeeze_bore_pins as c15
from voxel_panels.voxel import BORES, BORE_OFFSET, STRUT_IN, STRUT_OUT

from .common import (BOSS_CAP_N, BOX_TOP, DZ_FRONT, H_CG, MASS_KG, X_IN, Z_LID_IN, bay_metrics, box_parts, lid_strip,
                     lifted, make_bay, payload_rating, strut_capacity, wall_channel, wall_check, wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     DOUBLER_T, arc_dog_area, arc_dogs, arc_slot, carry_bracket, carry_calc, carry_text, fixed_key, metal,
                     tab_block)

TOP = front_top(TAB_PROTRUSION + DOUBLER_T)    # rev B: tab unit and key on a 3 mm lid bracket               # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

TILT = 6.0
SLIDE = 9.0                     # the drop onto the hooks, along gravity (-X)
HOOK_Y = 22.0
X_SHANK = -(STRUT_IN - 0.3)     # hook shank bottom face 0.3 mm above the strut top face
HINGE = (-(STRUT_OUT + 3.9), 0.0)   # pad corner on the strut front face: the swing axis (along Y)
PIN_R = 9.0                     # relieved top pin: it enters its bore on the swing arc
CH = 6.0                        # top (+X) wall channel for the Bowden cable
BAY = make_bay(Z_SHEET_TOP + 0.5, {"+x": CH}, top=TOP)
TOP_NAMES = ("Handle base", "Squeeze tab", "Compression springs")
X_HANGER = -(BORE_OFFSET + 10.0 - 4.4)   # Ø8 hanger pin 0.4 mm above the lower wall of the bottom bore


def hook(y0: float):
    """C8 hook moved 3.4 mm down so its shank sits on the strut: pad in front of the strut,
    shank through the window above it, tongue behind it reaching 2.5 mm past its lower face."""
    x_sh0, x_sh1 = X_SHANK, X_SHANK + 6.0
    pad = Pos((HINGE[0] + x_sh1) / 2, y0, 2.3) * Box(x_sh1 - HINGE[0], 10, 3.4)          # Z 0.6..4
    shank = Pos((x_sh0 + x_sh1) / 2, y0, -4.4) * Box(6, 8, 10.8)                         # Z -9.8..1
    x_t = -(STRUT_OUT + 2.5)
    tongue = Pos((x_t + x_sh1) / 2, y0, -8.0) * Box(x_sh1 - x_t, 8, 4)                  # Z -10..-6
    return pad + shank + tongue


def hanger():
    """Ø8 pin hanging from a bracket under the skin into the bottom (-X) bore."""
    arm = Pos((X_HANGER + HINGE[0]) / 2 - 2.0, 0, 3.0) * Box(HINGE[0] - X_HANGER + 8.0, 12, 2.0)
    pin = Pos(X_HANGER, 0, (3.0 - 12.0) / 2) * Cylinder(4.0, 15.0)
    return arm + pin


def top_pin_relieved(z_bot: float = -18.0):
    """C15 dog pin turned down to Ø18 so it can enter the top bore on the swing arc. Rev B: a disc pocket for two
    90° arc dogs (wide bearing on the PLA ring) around a Ø6.4 core post."""
    prof = [(0, 4.0), (7.0, 4.0), (7.0, 0.0), (PIN_R, 0.0), (PIN_R, z_bot + 3.0), (6.5, z_bot), (0, z_bot)]
    p = revolve_profile(prof)
    return arc_slot(p, core_r=3.2)


DOG_T = 5.0                     # arc-dog retraction: retracted dogs stay inside the Ø18 relieved pin envelope (+0.4)
SIDE_ZBOT = -14.6               # short side pins (dogs just behind the ring)
SIDE_PLUNGE = 6.0               # rev B: the ±Y pins are spring plungers: on the raised, tilted approach their tips touch
                                # the boss end faces and push back (<= 6 mm); when the box drops onto the hooks they snap in
SIDE_K = (1, 3)                 # rev B: dog pins in the ±Y bores too (same yoke), against single-pin peel


def pose(dx: float, dz: float, tilt: float):
    hx, hz = HINGE
    return lambda s: Pos(dx, 0, dz) * Pos(hx, 0, hz) * Rot(0, -tilt, 0) * Pos(-hx, 0, -hz) * s


def insert_path() -> list:
    p = [pose(SLIDE, 30 * (1 - i / 6), TILT) for i in range(7)]           # in, tilted, 9 mm high
    p += [pose(SLIDE * (1 - i / 4), 0, TILT) for i in range(1, 5)]        # drop 9 mm onto the hooks
    p += [pose(0, 0, TILT * (1 - i / 6)) for i in range(1, 7)]            # swing the top in
    return p


def build_parts(locked: bool) -> list[Part]:
    holes = [(HINGE[0] + 6 + dx, s * HOOK_Y, 3.4) for s in (1, -1) for dx in (0, 8)]
    parts = common_parts(feet=False, handle=False, tag=False, skip_flanges=(2,), extra_holes=holes)
    parts = [p for p in parts if not p.name.startswith("M3 button screw")]          # flush M3s in a box floor
    parts.append(Part("Standoff foot (top) 1", foot(0) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 6), 0), "PETG (FDM)",
                      "fdm", C_FDM2))
    parts.append(Part("Top dog pin (relieved) 1", at_bore(top_pin_relieved(), 0), "Al 6061-T6", "machined", C_MACH,
                      explode=-15))
    parts.append(Part("Top pin dogs 1", at_bore(arc_dogs(locked, bevel=0.5, t=DOG_T), 0), "Steel", "machined", "#c0392b",
                      explode=-15))
    side_cab = None
    for k in SIDE_K:
        parts.append(Part(f"Locating foot (relieved) {k+1}", foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 6), k),
                          "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"Side dog pin (relieved) {k+1}", at_bore(top_pin_relieved(SIDE_ZBOT), k), "Al 6061-T6", "machined",
                          C_MACH, explode=-15, rigid=False))      # spring plunger (axial), see SIDE_PLUNGE
        parts.append(Part(f"Side pin dogs {k+1}", at_bore(arc_dogs(locked, bevel=0.5, t=DOG_T), k), "Steel", "machined",
                          "#c0392b", explode=-15, rigid=False))
        parts.append(Part(f"Side pin plunger spring {k+1} ({SIDE_PLUNGE:.0f} mm)", at_bore(Pos(0, 0, 2.0) *
                          (Cylinder(6.5, 3.6) - Cylinder(4.0, 4.0)), k), "Steel", "cots", "#6b6f75", explode=-5, rigid=False))
        bx, by = BORES[k]
        L = (BORES[0][0] ** 2 + by ** 2) ** 0.5 - 28.0
        import math as _m
        a = _m.degrees(_m.atan2(by - BORES[0][1], bx - BORES[0][0]))
        c = Pos(BORES[0][0], 0, 2.0) * Rot(0, 0, a) * Pos(14.0 + L / 2, 0, 0) * Box(L, 2.5, 2.0)
        side_cab = c if side_cab is None else side_cab + c
    parts.append(Part("Side pin cables (top-pin yoke to the ±Y pins)", side_cab, "Steel", "cots", "#2b2b2b", explode=-8))
    for i, s in enumerate((1, -1)):
        parts.append(Part(f"Bottom hook {i+1}", hook(s * HOOK_Y), "Al 6061-T6", "machined", "#c0392b", explode=-25))
    parts.append(Part("Hanger pin (bottom bore)", hanger(), "Steel", "machined", "#c0392b", explode=-25))
    x_w = X_IN - CH / 2
    run = Pos(x_w, 0, (2.0 + LID_IN) / 2) * Cylinder(2.5, LID_IN - 2.0)
    gap = Pos((BORES[0][0] + 12 + x_w) / 2, 0, 2.0) * Box(x_w - BORES[0][0] - 12, 3.0, 2.0)
    parts += [Part("Bowden run (in the top wall channel)", run + gap, "Steel", "cots", "#2b2b2b", explode=60),
              Part("Wall channel (top, 6 mm)", wall_channel("+x", CH, top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=140),
              Part("Lid cable cover", lid_strip("+x", top=TOP + DOUBLER_T), "PETG (FDM)", "fdm", "#9fb0c2", explode=230)]
    parts += metal(lifted([tab_block()] + c15.tabs(locked), DZ + DOUBLER_T, TOP_NAMES), ("Squeeze tab",)) + \
        [front_rails(DZ + DOUBLER_T), carry_bracket(TOP), fixed_key(TOP)]
    parts += box_parts(top=TOP)
    return parts


def build() -> Concept:
    locked, insert = build_parts(True), build_parts(False)
    peel_a = wall_check([(BORES[0][0], 0.0, BOSS_CAP_N)], bottom_x=HINGE[0])
    peel = wall_check([(BORES[k][0], BORES[k][1], BOSS_CAP_N) for k in (0,) + SIDE_K], bottom_x=HINGE[0])
    hook_cap = 2 * strut_capacity(12.0)          # hooks 12 mm from the strut nodes
    bay = bay_metrics(BAY)
    carry = carry_calc()
    creep = dict(dog_area_revA_mm2=18.0, dog_area_revB_mm2=round(2 * arc_dog_area()),
                 top_static_N=round(peel["top_static_N"]),
                 stress_revA_MPa=round(peel_a["top_static_N"] / 18.0, 2),
                 stress_revB_MPa=round(peel["top_static_N"] / (2 * arc_dog_area()), 2))
    info = dict(
        revision=("Rev B: dog pins in the ±Y bores join the top pin (three boss locks on one yoke), all with two 90° arc "
                  "dogs instead of narrow blocks, and the squeeze tabs (6061) bottom on a 6061 slide block with a fixed "
                  "6061 carry key on a 3 mm lid bracket; against F9 single-pin peel, F7 ring creep and F3 grasp overload."),
        short="Hang-on, squeeze-release top pin",
        family="Hang-on placement (gravity seats the bottom) + one grasp-released dog pin at the top",
        derived_from="C8 + C15",
        tagline="Hang it like a cabinet: hooks drop behind the bottom strut and a pin settles in the bottom bore; the top swings in and the grasp lets a dog pin lock it.",
        principle=(
            "On the wall (up = face +X) this is C8's hook-and-swing done the way you hang a cabinet. The robot carries "
            f"the box by C15 squeeze tabs on its front face, comes in tilted {TILT:.0f}° (top away from the wall) and "
            f"{SLIDE:.0f} mm high, and moves {SLIDE:.0f} mm down. Two C8-style hooks drop behind the bottom corner strut "
            "and hold the bottom edge to the wall, and a Ø8 hanger pin settles on the lower wall of the bottom boss bore, "
            "carrying the weight into the stiffest node. Gravity keeps both seated. The top then swings in about the "
            "bottom edge, and a C15 dog pin, turned down to Ø18 so it can enter on the arc, drops into the top bore "
            "with its dogs held in by the squeeze. Opening the gripper lets them spring out behind the top boss ring, "
            "which takes the constant peel moment. The single Bowden cable from the tabs runs along a lid cover and "
            "down a 6 mm channel inside the top wall, so the whole interior is payload. Rev B: the ±Y bores (which "
            "only held relieved noses) now take two more relieved dog pins on the same yoke, so three boss rings share "
            "the peel. They are short spring plungers (6 mm axial travel): on the raised, tilted approach their tips "
            "touch the boss end faces and push back, and when the box drops onto the hooks they snap into the bores; every pin throws two 90° arc dogs that bear on half the ring (~4× less PLA bearing stress than "
            "the narrow dogs). The tabs only actuate: 6061 tabs slide on a 6061 block and bottom on it when squeezed, "
            "on a 3 mm lid bracket tied to the walls, with a fixed 6061 key beside them for transport."),
        actuation="One arm, grasp-only: squeeze-carry → drop 9 mm onto the hooks → swing the top in → open the gripper. Remove in reverse.",
        install=["Grasp the front squeeze tabs (peg-lock fingertips in their key faces; top dogs retract); approach the wall with the top tilted 6° out and the "
                 "box 9 mm high.",
                 "Move in until the hooks are behind the strut plane, then lower 9 mm: hooks behind the bottom strut, "
                 "hanger pin in the bottom bore (the box now hangs on the voxel); the ±Y plunger pins slide over their "
                 "boss faces and snap into the ±Y bores.",
                 "Swing the top in about the bottom edge; the top pin enters its bore.",
                 "Open the gripper: the dogs spring out behind the top boss ring. Retract."],
        remove=["Squeeze the tabs (dogs in), swing the top out 6°, lift 9 mm, pull away."],
        arms="1",
        parts_note="2 bottom hooks, hanger pin, 3 relieved dog pins (top, ±Y) with 6 arc dogs, Bowden cable in a 6 mm top-wall channel, 6061 squeeze tabs on a 6061 block + fixed 6061 key on a lid bracket, box.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, peel_rev_a=peel_a, boss_cap_N=BOSS_CAP_N, hook_cap_N=hook_cap,
                  push_N=0.0, retain_N=3 * BOSS_CAP_N, bay=bay, carry=carry, creep=creep),
        calc_text=(wall_text(peel, "top dog pin (the ±Y pins share the rest)") +
                   f" Rev A had the top pin alone (safety ~{peel_a['safety']:.1f} at 3 g, ~{peel_a['top_static_N']:.0f} N static "
                   f"on ~18 mm² of dog = ~{creep['stress_revA_MPa']} MPa on PLA); rev B's arc dogs bear on "
                   f"~{creep['dog_area_revB_mm2']} mm², ~{creep['stress_revB_MPa']} MPa static." +
                   f" The weight sits on the hanger pin in the bottom boss bore (PLA bearing, kN class); the two "
                   f"hooks (~{hook_cap:.0f} N together in the strut) hold the bottom edge to the wall. "
                   f"Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site)."
                   + carry_text(carry, "tab block (and the fixed key beside it)")),
        capture="About ±3 mm in height (the hooks drop onto the strut under gravity); final location about ±1 mm (relieved pins entering on an arc).",
        pros=["Gravity does the locating, and the voxel carries the box during the swing.",
              "Grasp-only robot program (no twist, no electronics); the weight goes into the bottom boss.",
              "Whole interior is payload: one 6 mm channel in the top wall."],
        cons=["The tilt swings the top edge ~30 mm out and the box must start 9 mm high: needs free space above "
              "(or fill the wall top row first).",
              f"Three boss locks, the ±Y pins at mid-height: peel safety ~{peel['safety']:.1f} at 3 g (vs ~3 with four).",
              "Pins entering on an arc must be relieved (±1 mm location)."],
        variants=["Top pin only (rev A) for ≤3 kg boxes.",
                  "SMA-wire release in the wall channel instead of the squeeze tabs (B3-style).",
                  "Leave it hanging with the top unlocked as a service hatch."],
        tests=["Hang-on path on printed voxels in a wall (neighbours present).",
               "Hook and hanger seating versus approach height error.", "Peel test at 25 N·m on the top boss; creep at 7 N·m.",
               "Arc-dog creep on a printed boss at the static load (1,000 h).", "All three pins entering on the swing arc."],
        ratings=dict(robot_simplicity=4, moment_capacity=5, removability=5, handling=5, tolerance=4,
                     robustness=4, modularity=3, insertion_force=5, parts=2,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Tilt, slide and swing", retention="Hook + spring-held positive lock",
                      feature="Struts + bores", removal="Reverse the lock motion",
                      carry="One arm, hang-on (hooks take the weight)", registration="Voxel-centred"),
        summary=dict(push_N=0.0, retain_N=3 * BOSS_CAP_N, force_note="(top + ±Y bosses; weight on the bottom boss)",
                     actions="1 arm · squeeze-carry, drop onto hooks, swing in, release",
                     robot_if="Two 6061 squeeze tabs on a 6061 block (19 mm proud) + fixed 6061 key, on a lid bracket; peg-lock fingertips; hang-on path",
                     voxel_if="Bottom strut (2 hooks) + bottom bore (hanger) + top and ±Y bores (dog pins)",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Squeeze, swing out, lift 9 mm, pull away", actions=3, voxel_load_N=0.0,
                           life="~5,000 (cable)", wear="Hook pads, dog springs, cable",
                           verify="Tab gap (D415); hang force at the drop",
                           fallback="Pull the cable loop in the top wall channel by hand", score=5),
        bay=BAY,
    )
    grasp = [dict(jaw=2 * c7.TAB_OUT - 2 * c7.TRAVEL, center=(0, 0, TAB_GRIP_Z + DZ + DOUBLER_T), yaw=0)]
    return Concept("B4", "B4 · Hang-on, squeeze release", locked, states={"insert": insert}, info=info,
                   section=("Y", (0.0, 0.0), 160.0), grasp=grasp, sweep_state="insert", path=insert_path())
