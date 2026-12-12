"""M6 - Seam-registered box: shifted half a pitch up, so it clamps across the horizontal voxel joins.

The same 2 x 3 box (3 voxels wide x 2 high) registered on the lattice JOINS instead of on voxel
boundaries: shifted half a pitch (154 mm) up, its top and bottom edges fall on voxel centre lines and its
back layer sits over the two horizontal seams. At every seam, in every column, two bosses (one from each
voxel) straddle the joint 43.6 mm apart; a steel seam clamp spans each pair with a dog pin in each boss, so
the six clamps hold nine voxels and tie three voxel rows together across both joints. The middle row is now
whole, so the box's centre voxel voxel_at(1, 1) is a full voxel at the box centre and carries the whole
datum (a round pin in its lowest bore for the weight, a diamond pin in its +X bore for the angle): lattice
error accumulates symmetrically from the box centre in both directions. Push-in dogs; one pull on the +Y
handle releases all of them through a Bowden cable in a 6 mm side-wall channel. Tiling consequence: boxes
on this half-pitch grid leave half-voxel strips at the wall's top and bottom edges (half-height panels or
voxel-registered boxes fill them)."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos

from voxel_panels.common import C_MACH, Concept, HANDLE_JAW, Part
from .common import (BRACKET_T, STEP, carry_calc, carry_text, CAP_DOG_PIN, HANDLES, P, SEAM, Y_EDGE, Z_BASE_TOP, Z_TOP, bore, bores_under, common_box_parts,
                     datum_nose, dog_pin_parts, finish_box, floor_cable, handle_z, lid_cover, move_bore_foot, tag,
                     wall_channel)

LAY = SEAM
ROUND, DIAMOND = (LAY.datum, 2), (LAY.datum, 0)
Z_FLOOR = Z_BASE_TOP + 1.5
SEAMS_X = (0.0, P)                      # the two horizontal seams under the box (this frame)


def bridges() -> Part:
    b = None
    for j in (-1, 0, 1):
        for xs in SEAMS_X:
            s = Pos(xs, j * P, Z_BASE_TOP + 1.5) * Box(72, 28, 3.0)
            b = s if b is None else b + s
    return Part("Seam clamp bridges (steel, one per seam pair)", b, "Steel", "machined", "#b7522c", explode=60)


def build_parts(locked: bool) -> tuple[list[Part], dict]:
    under = bores_under(LAY)
    names = ["Grasp handle 1 (front lid, fixed)", "Grasp handle 2 (front lid, on release plunger)"]
    parts = common_box_parts(holes=[(x, y, 4.0) for x, y, v, k in under], handle_names=names,
                             bracket_holes={1: [(HANDLES[1][0], HANDLES[1][1], 30.0)]})   # rev B: plunger bush
    hx, hy = HANDLES[1]
    parts += [Part("Release plunger housing (outside the lid)", Pos(hx, hy, Z_TOP + BRACKET_T + 0.25) * (Cylinder(24, 0.5) - Cylinder(22.5, 4)),
                   "Al 6061-T6", "machined", C_MACH, explode=230),
              Part("Datum foot (round, weight) " + tag(*ROUND), move_bore_foot(*ROUND, LAY) + datum_nose(*ROUND, "round", lay=LAY),
                   "PETG (FDM)", "fdm", "#4fa3a5"),
              Part("Datum foot (diamond) " + tag(*DIAMOND), move_bore_foot(*DIAMOND, LAY) + datum_nose(*DIAMOND, "diamond", lay=LAY),
                   "PETG (FDM)", "fdm", "#4fa3a5"),
              bridges()]
    for x, y, v, k in under:
        if (v, k) not in (ROUND, DIAMOND):
            parts += dog_pin_parts(v, k, locked, "Push-in dogs", push_in=True, lay=LAY, sprung=True)
    cab = floor_cable(hx - 60.0, Y_EDGE - 15.0, hx - 60.0, -(Y_EDGE - 15.0), Z_FLOOR)
    for j in (-1, 0, 1):
        for x, y, v, k in under:
            if abs(y - j * P) < 150 and (v, k) not in (ROUND, DIAMOND):
                cab = cab + floor_cable(hx - 60.0, j * P, x, y, Z_FLOOR)
    parts += [Part("Release cables (back layer)", cab, "Steel", "cots", "#2b2b2b", explode=80),
              lid_cover(hx, hy, hx, Y_EDGE), wall_channel(hx, 1.0, "cable")]
    return finish_box(parts, {"+y": 6.0})


def build() -> Concept:
    (locked, spec), (released, _) = build_parts(True), build_parts(False)
    under = bores_under(LAY)
    elements = [(x, y, CAP_DOG_PIN) for x, y, v, k in under if (v, k) not in (ROUND, DIAMOND)]
    carry = carry_calc()
    info = dict(
        revision=('Rev B: every floating dog pin rides a 2 mm sprung carrier that lands on its own boss face (±1 mm out-of-plane steps across the nine voxels now pass the lattice check; rev A left 14 of 16 open) and both keys are machined 6061 on lid brackets tied to the walls, the plunger key in a bush in its bracket; against F4 and F3.'),
        short="Seam-registered box (seam clamps)",
        family="Registered on the voxel joins: clamps across both horizontal seams (half-pitch offset)",
        tagline="Shift the box half a pitch up: its interface clamps the boss pairs across both horizontal seams, ties three voxel rows together, and puts the whole datum in the box's centre voxel.",
        principle=(
            "The same 2 × 3 box (3 voxels wide × 2 high) registered on the lattice joins instead of on voxel boundaries. "
            "Shifted half a pitch (154 mm) up, its top and bottom edges fall on voxel centre lines and its back layer sits "
            "over the two horizontal seams. At every seam, in every column, two bosses (one from each voxel) straddle the "
            "joint 43.6 mm apart. A steel seam clamp spans each pair with a dog pin in each boss, so the six clamps hold nine "
            "voxels and tie three rows together across both joints. The middle row is now whole, so the box's centre voxel "
            "is a full voxel at the box centre and carries the whole datum: a round pin in its lowest bore takes the weight, "
            "and a diamond pin in its +X bore sets the angle. Lattice error accumulates symmetrically from the box centre in "
            "both directions. The 16 other pins have push-in dogs, and one pull on the +Y handle releases them (Bowden "
            "cable in a 6 mm side-wall channel). Tiling consequence: boxes on this half-pitch grid leave half-voxel strips "
            "at the wall's top and bottom edges, which half-height panels or voxel-registered boxes must fill. Rev B: each floating pin, its foot and its dogs form one carrier on a soft wave-spring cartridge (2 mm travel, ~1 mm pre-compressed), so every carrier seats on its own voxel's boss face even when that voxel stands ±1 mm out of plane. Both keys are machined 6061 on 3 mm lid brackets riveted to the top and bottom walls; the release plunger slides in a bronze bush in its bracket (carry jaw-vertical)."),
        actuation="Two-arm push (~220 N, dogs click). Remove: pull the +Y handle (>150 N), then pull off.",
        install=["Both arms carry the box by its two front-lid handles, half a pitch higher than a voxel-registered box.",
                 "Push straight on: the centre voxel's round and diamond pins locate it, 16 dogs click across the two seams.",
                 "Release; the weight sits on the centre voxel's lowest boss, on the CoM line."],
        remove=["Arm 2 pulls the +Y handle (>150 N): one cable retracts all 16 dogs.", "Pull the box straight off."],
        arms="2 (coordinated)",
        parts_note="6 steel seam-clamp bridges, 16 floating dog pins with springs, round + diamond pins, release plunger + Bowden cable (lid cover, +Y wall channel), ribbed back plate, shell, 2 handles.",
        calc=dict(total_insert_N=220.0, retain_N=1200.0, release_N=150.0, carry=carry, step_mm=STEP),
        calc_text=("Rough sizing: 16 dog pins × ~75 N ≈ 1200 N pull capacity, 2× the 589 N design pull, spread over nine voxels "
                   "(each seam clamp loads two). The peel about the bottom edge is carried by the upper seam clamps ~0.45 m above "
                   "it. The datum is at the box centre, so the farthest floating bore is ~0.5 m away in any direction. Each clamp "
                   "ties two voxels across a seam, about 1200 N of row-to-row tie in total."
                   + f" Out of plane (rev B): with the eight non-datum voxels ±{STEP:.0f} mm off the datum plane, rigid pins left 14 of 16 dog pins unlatched in the lattice check; on sprung carriers all latch (step cases); the carrier springs add ~60 N of push." + carry_text(carry, "fixed key and plunger key")),
        capture="Datum pins ±3 mm; floating pins ±1.5 mm, ±0.3° per voxel.",
        pros=["Ties the lattice: every clamp spans a voxel joint (stiffens the wall across both horizontal seams).",
              "Datum in the box's centre voxel: symmetric error in both directions, load spread over nine voxels.",
              "Payload bay clear; mechanical release, no electronics."],
        cons=["Half-pitch tiling: half-voxel strips at the wall's top and bottom edges need filler panels or voxel-registered boxes.",
              "Mixing with voxel-registered panels needs a rule for which grid each row uses.",
              "One long release cable to 16 latches.",
              'Rev B carriers add 14 spring cartridges and ~60 N of push; the upper carriers settle onto their stops under the constant peel (≤1 mm).'],
        variants=["Corner-registered (half a pitch in both directions): the box centre falls on a vertical seam, so the "
                  "datum becomes a load-sharing rocker across the boss pair below the centre.",
                  "SMA release instead of the cable (as M1)."],
        tests=["Seam clamp load sharing between two voxels.", "Wall stiffness with and without seam clamps.",
               "Float with eight voxels offset ±1.5 mm.",
              'Install with the eight non-datum voxels ±1 mm out of plane: all 16 dog pins latch.',
              'Carry: 10 kg per key jaw-vertical, plunger key in its bush.'],
        ratings=dict(robot_simplicity=4, insertion_force=4, retention=5, removability=4, tolerance=4,
                     cross_voxel=5, moment=5, handling=4, robustness=4, parts=3, bar_loading=5, scalability=3),
        derived_from="C16/C20 dogs, join-registered",
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Separate release trigger", carry="Two arms, coordinated",
                      datum="Round + diamond pins in the box's centre voxel; 16 floating pins in 6 seam clamps",
                      registration="Seam-centred (2 voxels)"),
        summary=dict(push_N=220.0, retain_N=1200.0, force_note=" (boss-limited, est.)",
                     actions="2 arms · carry, push (pull the release handle to remove)",
                     robot_if="Fixed 6061 −Y key + 6061 +Y key on a sprung release plunger, both on 3 mm lid brackets (15 mm proud)",
                     voxel_if="18 bosses of 9 voxels: boss pairs across both horizontal seams in each column + the middle row's ±Y bores"),
        reversibility=dict(steps="Pull the release handle (>150 N), pull off", actions=2, voxel_load_N=20, life="1,000+",
                           wear="Release cable (adjust), dog springs", verify="Plunger travel + lid tags (D415)",
                           fallback="Pull-ring on the cable at the lid cover", score=4),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(x, y, handle_z()), yaw=0) for x, y in HANDLES]
    c = Concept("M6", "M6 · Seam-registered box (seam clamps)", locked, states={"insert": released}, info=info,
                section=("Y", (0.0, P), 40.0), grasp=grasp)
    c.bay_spec = spec
    c.layout = LAY
    c.retention = ("Push-in dogs",)
    c.elements = elements
    return c
