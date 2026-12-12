"""M1 - Standard back-plate modules: one identical interface module per voxel unit, push-in dogs,
SMA release through the grasp (C20 as a module).

Every box size is built from the same module: a set of four floating dog pins with bevelled spring
dogs, four standoff feet, a flat SMA actuator and its Bowden yoke, all inside a 13 mm back layer. The
2 x 3 box carries six modules on one ribbed back plate. Only the bottom-centre module gets the two datum
inserts (a round pin in its lowest bore for the weight, a diamond pin in its +X bore for the angle); the
other five are the floating version, so each only sees its own voxel's lattice error. Wires from the
gold pads on the two front-lid handles run in 3 mm channels in the +/-Y side walls, so the payload bay
is one clear block across all six voxels."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos

from voxel_panels.common import C_FDM2, Concept, HANDLE_JAW, Part
from .common import (contact_pads, BORES_ALL, CAP_DOG_PIN, DATUM_V, HANDLES, VOXELS, XC, Y_EDGE, Z_BASE_TOP, Z_TOP, at_bore, bore,
                     centre, common_box_parts, datum_nose, dog_pin_parts, finish_box, floor_cable, handle_z,
                     lid_cover, move_bore_foot, tag, wall_channel, FLOAT_TRAVEL, STEP, carry_calc, carry_text,
                     module_override)

DATUM = {(DATUM_V, 2): "round", (DATUM_V, 0): "diamond"}
Z_FLOOR = Z_BASE_TOP + 1.5


def override_side(v) -> int:
    """Which side edge a module's override pull key sits on: column 0 + bottom-centre to -Y, the rest to +Y."""
    return -1 if v[1] == 0 or (v[1] == 1 and v[0] == 0) else 1


def override_x(v) -> float:
    return XC + {(0, 0): -150.0, (1, 0): 150.0, (0, 1): 0.0, (0, 2): -150.0, (1, 2): 150.0, (1, 1): 0.0}[v]


def module(v, locked: bool) -> list[Part]:
    cx, cy = centre(v)
    out = []
    for k in range(4):
        if (v, k) in DATUM:
            out.append(Part(f"Datum foot ({DATUM[(v, k)]}) {tag(v, k)}", move_bore_foot(v, k) +
                            datum_nose(v, k, DATUM[(v, k)]), "PETG (FDM)", "fdm", "#4fa3a5"))
        else:
            out += dog_pin_parts(v, k, locked, "Push-in dogs", push_in=True, sprung=True)   # rev B: sprung carriers
    act = Pos(cx, cy + 40.0, Z_BASE_TOP + 4.0) * Box(52, 15, 8)
    frame = Pos(cx, cy, Z_BASE_TOP + 1.0) * (Box(286, 286, 2.0) - Box(266, 266, 4.0))
    cab = Pos(cx, cy, Z_FLOOR) * Cylinder(10, 2.4)
    for k in range(4):
        if (v, k) not in DATUM:
            x, y = bore(v, k)
            cab = cab + floor_cable(cx, cy, x, y, Z_FLOOR)
    out += [Part(f"Module frame {tag(v)}", frame, "PETG (FDM)", "fdm", "#7f8c99", explode=60),
            Part(f"SMA actuator (flat) {tag(v)}", act, "Electronics", "cots", "#3b4a59", explode=80),
            Part(f"Bowden yoke + cables {tag(v)}", cab, "Steel", "cots", "#2b2b2b", explode=80)]
    out += module_override(v, override_x(v), override_side(v), Z_FLOOR)            # rev B: mechanical backup
    return out


def build_parts(locked: bool) -> tuple[list[Part], dict]:
    names = ["Grasp handle 1 (front lid, contact pads)", "Grasp handle 2 (front lid, contact pads)"]
    parts = common_box_parts(holes=[(x, y, 4.0) for x, y, v, k in BORES_ALL], handle_names=names)
    for v in VOXELS:
        parts += module(v, locked)
    pads = contact_pads()
    parts.append(Part("Gold contact pads (handles)", pads, "Stainless", "cots", "#d4af37", explode=240))
    for (x, y), s in zip(HANDLES, (-1, 1)):
        parts.append(lid_cover(x, y, x, s * Y_EDGE, w=8.0))
        parts.append(wall_channel(x, s, "wire"))
        parts.append(Part(f"Wire loom {'+Y' if s > 0 else '-Y'} (back layer)",
                          floor_cable(x, s * (Y_EDGE - 15.0), x, -s * (Y_EDGE - 15.0), Z_FLOOR + 3.0), "Electronics", "cots", "#a35c2a",
                          explode=80))
    return finish_box(parts, {"+y": 3.0, "-y": 3.0})


def build() -> Concept:
    (locked, spec), (released, _) = build_parts(True), build_parts(False)
    elements = [(x, y, CAP_DOG_PIN) for x, y, v, k in BORES_ALL if (v, k) not in DATUM]
    carry = carry_calc()
    info = dict(
        revision=("Rev B: every floating dog pin rides a 2 mm sprung carrier that lands on its own boss face (±1 mm "
                  "out-of-plane steps now pass the lattice check), each module's yoke gets a front pull key on the lid "
                  "as a mechanical release, and the two keys are machined 6061 on lid brackets tied to the walls; "
                  "against F4, F11 and F3."),
        short="Standard back-plate modules (push-in, SMA release)",
        family="One identical interface module per voxel unit (C20 as a module)",
        tagline="Six identical back-plate modules click into all six faces when the box is pushed on; a 1 s pulse through the two handles releases them.",
        principle=(
            "Every box size is assembled from one standard interface module per voxel unit: four floating pins "
            "(Ø14 in the Ø20 bores) with bevelled spring dogs, four standoff feet, a flat SMA actuator and its "
            "Bowden yoke, all in a ~13 mm back layer under a 1 mm bay floor. The 2 × 3 box carries six modules on "
            "one ribbed back plate. Only the bottom-centre module gets the datum inserts: a round pin in its lowest "
            "bore takes the weight, and a diamond pin in its +X bore sets the angle. The other five are the floating "
            "version, so each only sees its own voxel's lattice error (≤2.8 mm at a bore). Pushing the box on cams "
            "every dog in, and they click out behind the boss ends. For removal, both arms grasp the front-lid "
            "handles; their fingertip contacts power all six actuators (~2 A, 1 s) through wires in 3 mm "
            "side-wall channels. Rev B: each floating pin, its foot and its dogs form one carrier on a soft wave-spring "
            "cartridge (2 mm travel, ~1 mm pre-compressed, ~4 N), so every carrier seats on its own voxel's boss "
            "face and its dogs sit 0.6 mm under that voxel's ring even when the voxel stands ±1 mm out of plane. Each "
            "module's yoke also has a steel cable to its own pull key on the lid near the side edge (three per side, "
            "in a guard on a detented slide): gripping it and pulling 12 mm retracts that module's dogs without "
            "current. The two carry keys are machined 6061 on 3 mm lid brackets riveted to the top and bottom walls "
            "(carried jaw-vertical)."),
        actuation="Two-arm push (~300 N, dogs click). Remove: both arms grasp, 1 s pulse, lift.",
        install=["Both arms carry the box by its two front-lid handles (one over each side column).",
                 "Coordinated approach; the datum module's round and diamond pins find the bottom-centre voxel.",
                 "Push ~300 N (22 dog pins × ~10 N + 20 carrier springs × ~4 N): every module clicks.",
                 "Release and retract; the D415 checks the three lid tags."],
        remove=["Both arms grasp (fingertip contacts meet the pads), ~2 A for 1 s: all six modules retract their dogs.",
                "Coordinated lift straight off (~0 N on the voxels).",
                "Backup (no current, or a module that did not fire): one arm pulls that module's override key 12 mm "
                "(a detent holds it out), then both arms regrasp the carry keys and lift."],
        arms="2 (coordinated)",
        parts_note="6 identical modules (4 floating dog pins on sprung carriers, 4 feet, flat SMA actuator, Bowden yoke, override pull key + cable); 2 datum inserts; ribbed back plate; shell; 2 6061 handles with pads on lid brackets; 2 wall wire channels.",
        calc=dict(total_insert_N=300.0, retain_N=1650.0, current_A=2.0, carry=carry, step_mm=STEP,
                  float_travel_mm=FLOAT_TRAVEL, rev_a_step_cases="both ±1 mm step cases fail: 20/22 dogs unlatched"),
        calc_text=("Rough sizing: 22 dog pins × ~75 N ≈ 1650 N pull capacity, ~2.8× the 589 N design pull (20 kg × 3 g). "
                   "The wall moment (29 N·m static, 88 N·m at 3 g) is resisted by the upper-row pins, ~0.45 m above the bottom edge. "
                   "Install needs ~300 N of push (rev B adds ~4 N of wave-spring force on each of 20 carriers), which the "
                   "two arms and the mobile base share. Release: six catalogue SMA actuators (~20 N, 9.5 mm each) at ~2 A "
                   f"for 1 s. Out of plane (rev B): with the five non-datum voxels ±{STEP:.0f} mm off the datum voxel's plane, "
                   "rigid pins leave 20 of 22 dog pins unlatched (proud: the feet hold the box off; recessed: the dogs would "
                   "have to open inside the ring); on the sprung carriers all 22 latch (lattice check, step cases)."
                   + carry_text(carry)),
        capture="Datum pins ±3 mm (chamfers); floating pins accept ±1.5 mm, ±0.3° per voxel (2.8 mm at a bore).",
        pros=["One module part number serves 1 × 1, 1 × 2, 2 × 3 … boxes (and panels): build the box around a standard interface.",
              "Payload bay clear across all six voxels; only 3 mm wire channels in two walls.",
              "Push-only install, zero-force robot-only removal, no battery on the box."],
        cons=["High push force for 22 dog pins and their carriers (~300 N): needs both arms and a braced base.",
              "Six SMA actuators and their wiring; the release current goes through fingertip contacts.",
              "Floating pins are slim (Ø14) to absorb the six-voxel tolerance.",
              "Rev B adds 20 sprung carriers and six override keys and cables (parts, ~0.8 kg) and ~80 N of push.",
              "The upper carriers settle onto their stops under the constant peel (≤1 mm, ~0.1° at the top edge) before the dogs bear."],
        variants=["Push-in dogs only in the four corner voxels (fewer clicks, ~1100 N).",
                  "Module with C19-style cams released by a magnetic key instead of SMA."],
        tests=["Push force and click order across six modules.", "Module release under 20 kg hanging load.",
               "Float with five voxels offset ±1.5 mm and ±1 mm out of plane.",
               "Override pull force per module with 20 kg hanging; detent against bumps.",
               "Carry: 10 kg per key jaw-vertical, 3 g-equivalent, bracket and lid deflection."],
        ratings=dict(robot_simplicity=4, insertion_force=3, retention=5, removability=5, tolerance=4,
                     cross_voxel=5, moment=5, handling=4, robustness=4, parts=3, bar_loading=5, scalability=5),
        derived_from="C20 (as a standard module)",
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Powered release (electric / air)", carry="Two arms, coordinated",
                      datum="Datum module (round + diamond) in the bottom-centre voxel; five floating modules",
                      registration="Voxel-centred"),
        summary=dict(push_N=300.0, retain_N=1650.0, force_note=" (boss-limited, est.)",
                     actions="2 arms · carry, push (1 s pulse to remove)",
                     robot_if="Two 6061 front-lid keys with contact pads on 3 mm lid brackets (15 mm proud) + 6 override pull keys (custom 2F-85 fingertips)",
                     voxel_if="All 24 boss bores: 22 push-in dog pins + round and diamond pins in the bottom-centre voxel"),
        reversibility=dict(steps="Both arms grasp, 1 s pulse, lift", actions=2, voxel_load_N=0, life="10,000+",
                           wear="Dog springs; contact pads", verify="Release current signature + lid tags (D415)",
                           fallback="Override pull key per module on the lid (robot-gripped, no current)", score=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(x, y, handle_z()), yaw=0) for x, y in HANDLES]
    c = Concept("M1", "M1 · Back-plate modules (push-in, SMA)", locked, states={"insert": released}, info=info,
                section=("Y", bore((1, 2), 1), 32.0), grasp=grasp)
    c.bay_spec = spec
    c.retention = ("Push-in dogs",)
    c.elements = elements
    return c
