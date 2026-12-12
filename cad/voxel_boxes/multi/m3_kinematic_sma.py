"""M3 - Kinematic datum in the bottom-centre voxel + compliant pads + push-in dogs with SMA release.

In-plane the box is exactly constrained inside ONE voxel: a Ø25 steel ball seats on the bottom-centre
voxel's lowest (-X) bore edge (x, y, z: the 'cone', which also takes the weight on the wall) and a relieved
ball in the same voxel's +X bore touches the bore edge only at +/-Y (y, z: the 'vee'). Out of plane, four
preload pads (rev B: steel Belleville stacks) on the side columns' bosses carry the dog preload without fighting the in-plane datum. The
22 other bores take floating pins with bevelled spring dogs (C20). Two flat SMA actuators in the back
layer, one per handle, pull the dogs in through Bowden cables; their power comes through fingertip
contacts on the two front-lid handles and wires in 3 mm side-wall channels."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Sphere

from voxel_panels.common import Concept, HANDLE_JAW, Part
from .common import (STEP, carry_calc, carry_text, contact_pads, BORES_ALL, CAP_DOG_PIN, DATUM_V, HANDLES, P, VOXELS, XC, Y_EDGE, Z_BASE_TOP, at_bore, bore, centre,
                     common_box_parts, dog_pin_parts, finish_box, floor_cable, handle_z, lid_cover, move_bore_foot,
                     tag, wall_channel)

CONE, VEE = (DATUM_V, 2), (DATUM_V, 0)
PADS = [((0, 0), 2), ((0, 2), 2), ((1, 0), 0), ((1, 2), 0)]
Z_BALL = 7.55
Z_FLOOR = Z_BASE_TOP + 1.5


def build_parts(locked: bool) -> tuple[list[Part], dict]:
    names = ["Grasp handle 1 (front lid, contact pads)", "Grasp handle 2 (front lid, contact pads)"]
    parts = common_box_parts(holes=[(x, y, 4.0) for x, y, v, k in BORES_ALL], handle_names=names)
    cx, cy = bore(*CONE)
    ball = Pos(cx, cy, Z_BALL) * Sphere(12.5) + Pos(cx, cy, Z_BASE_TOP - 1) * Cylinder(14, 2)
    vx, vy = bore(*VEE)
    vee = (Pos(vx, vy, Z_BALL) * Sphere(12.5)) & at_bore(Pos(0, 0, 5) * Box(6.0, 30, 30), *VEE)
    vee = vee + Pos(vx, vy, Z_BASE_TOP - 1) * Cylinder(14, 2)
    parts += [Part("Kinematic ball (cone, weight) " + tag(*CONE), ball, "Steel", "cots", "#9aa0a6", explode=-20,
                   intended_contact=True),
              Part("Kinematic vee (relieved ball) " + tag(*VEE), vee, "Steel", "cots", "#9aa0a6", explode=-20,
                   intended_contact=True)]
    sx_, sy_ = bore(*CONE)                     # rev B: spherical seat washer pair under the ball (spreads the weight
    seat = Pos(sx_, sy_, 1.05) * (Cylinder(12.4, 1.9) - Cylinder(10.3, 3.0))   # onto the boss end face, no PLA edge)
    parts.append(Part("Spherical seat washer (DIN 6319 pair, steel) " + tag(*CONE), seat, "Steel", "cots", "#6b6f75",
                      explode=-20))
    for v in VOXELS:
        for k in range(4):
            if (v, k) in (CONE, VEE):
                continue
            # rev B: every dog pin is a sprung carrier with its own foot; the four former TPU pads are steel
            # Belleville stacks (the preload reaction), the rest soft wave springs (out-of-plane steps)
            parts += dog_pin_parts(v, k, locked, "Push-in dogs", push_in=True, with_foot=True, sprung=True,
                                   cartridge=("Belleville pad stack (steel, preload)" if (v, k) in PADS
                                              else "Float cartridge (wave spring, 2 mm)"))
    for v in VOXELS:                           # rev B: one ~35 N flat SMA actuator per module (>= 2x its 4-pin load)
        vcx, vcy = centre(v)
        parts.append(Part(f"SMA actuator (flat, 35 N) {tag(v)}", Pos(vcx, vcy + 40.0, Z_BASE_TOP + 4) * Box(52, 15, 8),
                          "Electronics", "cots", "#3b4a59", explode=80))
        cab = Pos(vcx, vcy, Z_FLOOR) * Cylinder(10, 2.4)
        for k in range(4):
            if (v, k) not in (CONE, VEE):
                cab = cab + floor_cable(vcx, vcy, *bore(v, k), Z_FLOOR)
        parts.append(Part(f"Bowden yoke + cables {tag(v)}", cab, "Steel", "cots", "#2b2b2b", explode=80))
    for (hx, hy), s in zip(HANDLES, (-1, 1)):
        parts += [lid_cover(hx, hy, hx, s * Y_EDGE, w=8.0), wall_channel(hx, s, "wire"),
                  Part(f"Wire loom {'+Y' if s > 0 else '-Y'} (back layer, bus to all six actuators)",
                       floor_cable(hx, s * (Y_EDGE - 15.0), hx, -s * (Y_EDGE - 15.0), Z_FLOOR + 3.0),
                       "Electronics", "cots", "#a35c2a", explode=80)]
    pads = contact_pads()
    parts.append(Part("Gold contact pads (handles)", pads, "Stainless", "cots", "#d4af37", explode=240))
    return finish_box(parts, {"+y": 3.0, "-y": 3.0})


def build() -> Concept:
    (locked, spec), (released, _) = build_parts(True), build_parts(False)
    elements = [(x, y, CAP_DOG_PIN) for x, y, v, k in BORES_ALL if (v, k) not in (CONE, VEE)]
    carry = carry_calc()
    info = dict(
        revision=('Rev B: one ~35 N SMA actuator per module (≥2× its four-pin load, both handles on one bus) instead of one 20 N actuator per 11 cables (F11), steel Belleville stacks instead of TPU pads and a spherical seat washer under the ball (F7 creep), sprung carriers on every dog pin (F4 out-of-plane steps) and 6061 keys on lid brackets (F3).'),
        short="Kinematic datum + compliant pads + push-in dogs (SMA)",
        family="Exact in-plane datum in one voxel, compliant out-of-plane pads, C20 dogs",
        tagline="Ball and vee in the bottom-centre voxel fix the box in the wall plane; pads take the preload; 22 spring dogs click in. A 1 s pulse releases them.",
        principle=(
            "In the wall plane the box is exactly constrained inside one voxel. A Ø25 steel ball seats on the bottom-centre "
            "voxel's lowest (−X) bore edge: x, y and z, the 'cone', which also takes the weight. A relieved ball in the same "
            "voxel's +X bore touches the edge only at ±Y: y and z, the 'vee', with a 265 mm lever for the angle. Out of plane, "
            "four preload pads (steel Belleville stacks since rev B) on the side columns' bosses carry the dog preload without fighting the in-plane datum. "
            "Lattice error never wedges the box, and every other voxel only sees its own error. The 22 other bores take "
            "floating pins with bevelled spring dogs (C20). Two flat SMA actuators in the back layer, one per handle, pull "
            "the dogs in for removal, powered through fingertip contacts and wires in 3 mm side-wall channels. On the wall, "
            "the ball's contact angle turns the 196 N weight into ~150 N pushing off the wall, so the dogs carry a "
            "Belleville preload. Rev B: the four TPU pads are now steel Belleville stacks (no compression set), the ball sits in a DIN 6319 spherical washer pair that spreads the weight onto the boss end face instead of the PLA bore edge, and every dog pin, its foot and its dogs form a carrier on a soft wave spring (2 mm travel) that lands on its own boss face, so ±1 mm out-of-plane steps no longer leave dogs open. The release has one ~35 N flat SMA actuator per module pulling only that module's ≤4 pins (≥2× their spring and friction load); both handles' contacts feed all six on one bus, so one missed contact no longer leaves half the box latched. The keys are machined 6061 on 3 mm lid brackets riveted to the top and bottom walls (carry jaw-vertical)."),
        actuation="Two-arm push (~300 N, dogs click). Remove: both arms grasp, 1 s pulse, lift.",
        install=["Both arms carry the box by its two front-lid handles; the D415 reads the three lid tags.",
                 "Coordinated push: the ball finds the bottom-centre voxel's lowest bore edge, the vee its +X bore.",
                 "~300 N: 22 clicks; the box sits on ball + vee + four Belleville stacks (the other carriers are soft).",
                 "Release and retract."],
        remove=["Both arms grasp (contacts meet the pads), ~2 A for 1 s: all six module actuators pull their dogs in.",
                "Coordinated lift (~0 N on the voxels)."],
        arms="2 (coordinated)",
        parts_note="Ball (on a spherical seat washer pair) + relieved ball (vee), 22 floating dog pins on sprung carriers (4 with steel Belleville preload stacks), 6 flat SMA actuators (one per module) + short Bowden cables, wires in 2 wall channels, ribbed back plate, shell, 2 6061 keys with pads on lid brackets.",
        calc=dict(total_insert_N=300.0, retain_N=1650.0, current_A=2.0, carry=carry, step_mm=STEP, actuator_N=35.0, actuator_load_N=15.0),
        calc_text=("Rough sizing: 22 dog pins × ~75 N ≈ 1650 N pull capacity (2.8× the 589 N design pull). In-plane datum: "
                   "3 (cone) + 2 (vee) constraints in one voxel; out of plane, the pads' compliance absorbs the redundant z "
                   "supports. The ball reaction (~0.75 × weight off the wall) needs ~450 N of dog preload at 3 g, well inside "
                   "the dogs' capacity."
                   + f" Rev B: per module ≤4 dog pins × (2 × ~1.5 N springs + cable friction) ≈ 15 N against a ~35 N actuator (2.3×; rev A: 20 N for 11 cables, ~1×). Ball weight through the seat washer onto ~170 mm² of boss face: ~1.2 MPa static. Out of plane: with the five non-datum voxels ±{STEP:.0f} mm off the datum plane, rev A left 20 of 22 dog pins unlatched; on sprung carriers all latch (step cases)." + carry_text(carry)),
        capture="Ball ±6 mm onto the bore edge; vee ±3 mm; floating pins ±1.5 mm, ±0.3° per voxel.",
        pros=["Exact, repeatable in-plane seat: good for blind-mate connectors in the back plate.",
              "Push-only install, zero-force robot-only removal, no battery; payload bay clear.",
              "Weight into one boss node through a steel ball."],
        cons=["Needs a preload spring stack in the dogs (ball pushes the seat off the wall).",
              "Still no robot-reachable mechanical backup if the SMA bus fails (an override key per module as M1 would add one).",
              "Custom fingertips with contacts on both arms.",
              'Six actuators (rev A two) and a 6-way power bus: more parts, more current (~6 × 2 A, or fired in sequence).',
              'Twenty-two sprung carriers with feet: the out-of-plane support is no longer only ball + vee + 4 pads (soft springs keep it close).'],
        variants=["Three balls in three bores of the bottom row (wider in-plane base).",
                  "C19-style cams instead of push-in dogs (needs a drive: rejected for the payload bay)."],
        tests=["Seat repeatability with five voxels offset.", "Release reliability with 11 cables per actuator.",
               "Peel test with and without preload.",
              'Per-module release force margin at -20 °C and after 1,000 cycles.',
              'Ball seat creep on a printed boss with the washer pair (1,000 h at the static weight).',
              'Install with five voxels ±1 mm out of plane: all 22 dog pins latch.'],
        ratings=dict(robot_simplicity=4, insertion_force=3, retention=5, removability=5, tolerance=5,
                     cross_voxel=5, moment=5, handling=4, robustness=3, parts=3, bar_loading=5, scalability=4),
        derived_from="C20 + kinematic coupling",
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Powered release (electric / air)", carry="Two arms, coordinated",
                      datum="Kinematic ball + vee in the bottom-centre voxel; compliant pads; 22 floating pins",
                      registration="Voxel-centred"),
        summary=dict(push_N=300.0, retain_N=1650.0, force_note=" (boss-limited, est.)",
                     actions="2 arms · carry, push (1 s pulse to remove)",
                     robot_if="Two 6061 front-lid keys with contact pads on 3 mm lid brackets (custom 2F-85 fingertips)",
                     voxel_if="Centre-bottom voxel: lowest bore edge (ball: weight) + +X bore edge (vee); 4 pad bosses; 22 bores (dogs)"),
        reversibility=dict(steps="Both arms grasp, 1 s pulse, lift", actions=2, voxel_load_N=0, life="10,000+",
                           wear="Dog springs; contact pads", verify="Release current signature + lid tags (D415)",
                           fallback="Pull-rings on the two cable yokes via lid service ports", score=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(x, y, handle_z()), yaw=0) for x, y in HANDLES]
    c = Concept("M3", "M3 · Kinematic datum + push-in dogs", locked, states={"insert": released}, info=info,
                section=("Y", bore((1, 2), 1), 32.0), grasp=grasp)
    c.bay_spec = spec
    c.retention = ("Push-in dogs",)
    c.elements = elements
    return c
