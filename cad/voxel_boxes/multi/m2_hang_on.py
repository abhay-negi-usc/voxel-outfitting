"""M2 - Spring-hook hang-on box: push it on and a sprung saddle hook drops behind the bottom-centre boss;
the box hangs on it, 22 push-in dogs lock the rest. One pull on the release handle frees everything.

The wall version of C8's 'hang it on the bottom edge'. On a vertical wall the weight must go into a stiff
node, not the slender bottom strut, so the hook is a steel saddle on a sprung carriage in the bottom-centre
voxel's lowest (-X) boss bore. Pushing the box straight on, the bore edge cams the hook's bevelled toe up;
behind the boss end the spring drops it 2.5 mm, the saddle settles on the bottom of the bore and the toe
sits behind the boss end, so the box hangs on that boss by its own weight (no robot drop motion). A diamond
pin in the same voxel's +X bore sets the angle; the 22 dog pins in the other bores float. The +Y handle sits
on a stiffly sprung release plunger: one Bowden cable runs across the outside of the lid, down a 6 mm
channel in the +Y wall and into the back layer, where it pulls the hook carriage up and every dog in."""
from __future__ import annotations

from build123d import Box, Cylinder, Plane, Polygon, Pos, extrude

from voxel_panels.common import C_FDM, C_MACH, Concept, HANDLE_JAW, Part, grasp_handle
from .common import (BRACKET_T, STEP, carry_calc, carry_text, BORES_ALL, CAP_DOG_PIN, DATUM_V, HANDLES, VOXELS, XC, Y_EDGE, Z_BASE_BOT, Z_BASE_TOP, Z_TOP, bore,
                     centre, common_box_parts, datum_nose, dog_pin_parts, finish_box, floor_cable, handle_z, lid_cover,
                     move_bore_foot, tag, wall_channel)

LIFT = 2.5                            # hook carriage stroke
HOOK, DIAMOND = (DATUM_V, 2), (DATUM_V, 0)
CAP_HOOK = 60.0
Z_FLOOR = Z_BASE_TOP + 1.5


def hook(raised: bool):
    """Steel saddle (conforms to the bore bottom) + toe behind the boss end (bevelled lead) + carriage."""
    bx, by = bore(*HOOK)
    zt, zb = 4.0, -10.6
    circ = Pos(bx, by, (zt + zb) / 2) * Cylinder(9.9, zt - zb)
    saddle = circ & (Pos(bx - 9.9 + 2.95, by, (zt + zb) / 2) * Box(5.9, 24, zt - zb))
    core = Pos(bx - 4.9, by, (zt + zb) / 2) * Cylinder(5.0, zt - zb)
    x0, x1, z0, z1 = bx - 11.6, bx - 4.0, -13.4, -10.6
    toe = extrude(Plane.XZ * Polygon((x0 + 2.4, z0), (x1, z0), (x1, z1), (x0, z1), (x0, z0 + 2.4), align=None),
                  amount=3.0, both=True)
    toe = Pos(0, by, 0) * toe
    car = Pos(bx + 6.0, by, Z_BASE_TOP + 3.0) * Box(36, 24, 6.0)
    h = saddle + core + toe + car
    return Pos(LIFT, 0, 0) * h if raised else h


def build_parts(locked: bool) -> tuple[list[Part], dict]:
    names = ["Grasp handle 1 (front lid, fixed)", "Grasp handle 2 (front lid, on release plunger)"]
    parts = common_box_parts(holes=[(x, y, 4.0) for x, y, v, k in BORES_ALL], handle_names=names,
                             bracket_holes={1: [(HANDLES[1][0], HANDLES[1][1], 30.0)]})   # rev B: plunger bush
    hx, hy = HANDLES[1]
    parts += [Part("Release plunger housing (outside the lid)", Pos(hx, hy, Z_TOP + BRACKET_T + 0.25) * (Cylinder(24, 0.5) - Cylinder(22.5, 4)),
                   "Al 6061-T6", "machined", C_MACH, explode=230),
              Part("Standoff foot (hook) " + tag(*HOOK), move_bore_foot(*HOOK) -
                   Pos(*bore(*HOOK), 2) * Box(30, 26, 6), "PETG (FDM)", "fdm", "#4fa3a5"),
              Part("Sprung saddle hook (weight) " + tag(*HOOK), hook(not locked), "Steel", "machined", "#c0392b",
                   explode=-20, rigid=False),
              Part("Datum foot (diamond) " + tag(*DIAMOND), move_bore_foot(*DIAMOND) + datum_nose(*DIAMOND, "diamond"),
                   "PETG (FDM)", "fdm", "#4fa3a5")]
    for v in VOXELS:
        for k in range(4):
            if (v, k) not in (HOOK, DIAMOND):
                parts += dog_pin_parts(v, k, locked, "Push-in dogs", push_in=True, sprung=True)
    cab = floor_cable(hx, Y_EDGE - 15.0, hx, -(Y_EDGE - 15.0), Z_FLOOR)   # trunk along the back layer
    for v in VOXELS:
        cx, cy = centre(v)
        cab = cab + floor_cable(hx, cy, cx, cy, Z_FLOOR)
        for k in range(4):
            if (v, k) not in (HOOK, DIAMOND):
                cab = cab + floor_cable(cx, cy, *bore(v, k), Z_FLOOR)
    parts += [Part("Release cables (back layer)", cab, "Steel", "cots", "#2b2b2b", explode=80),
              lid_cover(hx, hy, hx, Y_EDGE), wall_channel(hx, 1.0, "cable")]
    return finish_box(parts, {"+y": 6.0})


def build() -> Concept:
    (locked, spec), (released, _) = build_parts(True), build_parts(False)
    bx, by = bore(*HOOK)
    elements = [(bx, by, CAP_HOOK)] + [(x, y, CAP_DOG_PIN) for x, y, v, k in BORES_ALL if (v, k) not in (HOOK, DIAMOND)]
    carry = carry_calc()
    info = dict(
        revision=('Rev B: every floating dog pin rides a 2 mm sprung carrier that lands on its own boss face (±1 mm out-of-plane steps now pass the lattice check; rev A left 20 of 23 latches open) and both keys are machined 6061 on lid brackets tied to the walls, the plunger key running in a bush in its bracket; against F4 and F3.'),
        short="Spring-hook hang-on box",
        family="Hang on the bottom-centre boss, latch the rest (C8 idea on a wall + C16/C20 dogs)",
        tagline="Push it on: a sprung saddle hook drops behind the bottom-centre boss and takes the weight; 22 spring dogs lock. One handle pull releases all.",
        principle=(
            "The wall version of C8's 'hang it on the bottom edge'. The weight must go into a stiff node, not the slender "
            "bottom strut (20 kg would put ~80 MPa into a 5 × 5 PLA strut), so the hook is a steel saddle on a sprung "
            "carriage in the bottom-centre voxel's lowest (−X) boss bore. Pushing the box straight on, the bore edge cams "
            "the hook's bevelled toe up; behind the boss end the spring drops it 2.5 mm. The saddle then settles on the "
            "bottom of the bore and the toe sits behind the boss end, so the box hangs on that boss by its own weight "
            "with no robot drop motion. A diamond pin in the same voxel's +X bore sets the angle, and the 22 dog pins "
            "in the other bores float (≤2.8 mm per voxel). The +Y handle sits on a stiffly sprung release plunger: one "
            "Bowden cable crosses the outside of the lid, runs down a 6 mm channel in the +Y wall and into the back "
            "layer, where pulling it lifts the hook carriage and draws every dog in. Rev B: each floating pin, its foot and its dogs form one carrier on a soft wave-spring cartridge (2 mm travel, ~1 mm pre-compressed), so every carrier seats on its own voxel's boss face and its dogs sit under that voxel's ring even with the voxel ±1 mm out of plane. Both keys are machined 6061 on 3 mm lid brackets riveted to the top and bottom walls; the release plunger slides in a bronze bush in its bracket, so neither key hangs 10 kg on the 2 mm lid (carry jaw-vertical)."),
        actuation="Two-arm push (~310 N, everything clicks). Remove: pull the +Y handle (>150 N), then pull off.",
        install=["Both arms carry the box by the two front-lid handles (the +Y one on the release plunger).",
                 "Push straight onto the wall: the hook toe and the 22 dogs cam in and click behind the boss ends.",
                 "Release: the box settles ~0.2 mm onto the saddle in the bottom-centre boss (weight)."],
        remove=["Arm 2 pulls the +Y handle (>150 N): the cable lifts the hook carriage and retracts all dogs.",
                "Both arms pull the box straight off the wall."],
        arms="2 (coordinated)",
        parts_note="Sprung saddle hook + carriage, diamond pin, 22 floating dog pins with springs, release plunger + Bowden cable (lid cover, +Y wall channel, back-layer yokes), ribbed back plate, shell, 2 handles.",
        calc=dict(total_insert_N=310.0, retain_N=1710.0, release_N=150.0, carry=carry, step_mm=STEP),
        calc_text=("Rough sizing: 22 dog pins × ~75 N + the hook toe ~60 N ≈ 1710 N pull capacity. Wall case: the 196 N weight "
                   "(589 N at 3 g) bears on the bottom-centre boss bore through the steel saddle (~2–5 MPa in the PLA). The "
                   "constant 29 N·m peel (88 N·m at 3 g) about the bottom edge is spread over the upper-row dogs ~0.45 m above the bottom edge. "
                   "The release plunger preload (~150 N) is above one handle's share of the carry load (~100 N), so carrying "
                   "never unlatches it."
                   + f" Out of plane (rev B): with the five non-datum voxels ±{STEP:.0f} mm off the datum plane, rigid pins left 20 of 23 latches open in the lattice check; on sprung carriers all latch (step cases); the carrier springs add ~80 N of push." + carry_text(carry, "fixed key and plunger key")),
        capture="Datum: diamond pin ±3 mm, saddle self-centres; floating pins ±1.5 mm, ±0.3° per voxel.",
        pros=["The box hangs on a boss node by gravity as soon as it is pushed on: safe hand-over, straight push path.",
              "Weight path in bearing into the stiffest voxel feature; payload bay clear (one 6 mm wall channel).",
              "One deliberate pull releases everything; no electronics."],
        cons=["One long Bowden cable to 23 latches: friction and adjustment; the release pull is high.",
              "Only one boss carries the weight (shear capacity limited by one PLA bore).",
              "~310 N push to cam 22 dogs in and set 20 carrier springs.",
              'Rev B carriers add 20 spring cartridges and ~80 N of push; the upper carriers settle onto their stops under the constant peel (≤1 mm).'],
        variants=["Two sprung saddles in the bottom row's side voxels (more shear capacity, tighter print tolerance).",
                  "Gravity-set: the box's own weight on the hook carriage drives the dogs out (no springs)."],
        tests=["Hook drop and saddle seating under 20 kg.", "Release pull with 23 latches on one cable.",
               "Float with five voxels offset ±1.5 mm.",
              'Install with five voxels ±1 mm out of plane: all 22 dogs and the hook latch.',
              'Carry: 10 kg per key jaw-vertical, plunger key in its bush under the side load.'],
        ratings=dict(robot_simplicity=4, insertion_force=3, retention=5, removability=4, tolerance=4,
                     cross_voxel=5, moment=5, handling=4, robustness=3, parts=3, bar_loading=5, scalability=4),
        derived_from="C8 (hang on the bottom edge) + C16/C20",
        taxonomy=dict(actuation="Push only", retention="Hook + snap (hybrid)", feature="Boss bores",
                      removal="Separate release trigger", carry="Two arms, coordinated",
                      datum="Sprung saddle (weight) + diamond pin in the bottom-centre voxel; 22 floating pins",
                      registration="Voxel-centred"),
        summary=dict(push_N=310.0, retain_N=1710.0, force_note=" (boss-limited, est.)",
                     actions="2 arms · carry, push (pull the release handle to remove)",
                     robot_if="Fixed 6061 −Y key + 6061 +Y key on a sprung release plunger, both on 3 mm lid brackets (15 mm proud)",
                     voxel_if="Centre-bottom voxel: lowest bore (saddle hook: weight) + +X bore (diamond); 22 bores (push-in dogs)"),
        reversibility=dict(steps="Pull the release handle (>150 N), pull off", actions=2, voxel_load_N=20, life="1,000+",
                           wear="Release cable (adjust), dog springs", verify="Plunger travel + lid tags (D415)",
                           fallback="Pull-ring on the cable at the lid cover", score=4),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(x, y, handle_z()), yaw=0) for x, y in HANDLES]
    c = Concept("M2", "M2 · Spring-hook hang-on box", locked, states={"insert": released}, info=info,
                section=("Y", (bx + 6.0, by), 24.0), grasp=grasp)
    c.bay_spec = spec
    c.retention = [(("Push-in dogs",), 1.0), (("Sprung saddle hook",), 1.0)]
    c.elements = elements
    return c
