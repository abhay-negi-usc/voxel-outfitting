"""M4 - Adapter panels + self-latching ball-lock couplings (two-stage, any N x M box).

Stage 1: each of the six voxel faces first gets a standard interface panel from the panel study, C20
(push-in dogs into its four bosses, SMA release), stiffened, with a central coupling receptacle in place
of its grasp handle. Stage 2: the box has one coupling stud per voxel unit under its back plate. Pushing
the box on, each stud's groove snaps past three spring balls in its receptacle (self-latching, like a
quick-connect). The bottom-centre stud is rigid and carries an anti-rotation key (the box's whole datum);
the other five sit in float mounts (rev B: steel ball-cage plates) (+/-3 mm), so each follows its own adapter. Release: the
two front-lid handles' fingertip contacts feed pogo contacts at each coupling (wires in 3 mm side-wall
channels); each adapter's SMA actuator pulls its ball sleeve back and the box lifts off. No drive crosses
the payload bay."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Sphere

from voxel_panels.common import Concept, HANDLE_JAW, Part
from voxel_panels.concepts import c20_sma_release as c20
from voxel_panels.voxel import BORES
from .common import (BRACKET_T, STEP, carry_calc, carry_text, contact_pads, DATUM_V, HANDLES, VOXELS, Y_EDGE, Z_TOP, base_plate, box_body, centre, finish_box, floor_cable,
                     handle_z, lid_cover, tag, wall_channel, common_box_parts)

Z_REC = (6.0, 26.0)
R_BORE, R_STUD, R_GROOVE, Z_GROOVE = 16.0, 15.6, 13.4, (12.2, 17.8)
Z_B0 = Z_REC[1] + 1.5                 # rev B: 1.5 mm over the receptacles (adapters may stand 1 mm proud)
BASE_T = 5.0
Z_B1 = Z_B0 + BASE_T
FLOAT = 3.0
CAP_ADAPTER = 300.0


def receptacle(v, keyed: bool):
    cx, cy = centre(v)
    r = Pos(cx, cy, sum(Z_REC) / 2) * Box(48, 64, Z_REC[1] - Z_REC[0])
    r = r + Pos(cx, cy, Z_REC[0] + 2) * Cylinder(50, 4)
    r = r - Pos(cx, cy, sum(Z_REC) / 2 + 1) * Cylinder(R_BORE, Z_REC[1] - Z_REC[0])
    r = r - Pos(cx, cy, sum(Z_GROOVE) / 2) * Cylinder(21.0, Z_GROOVE[1] - Z_GROOVE[0] - 0.4)
    if keyed:
        r = r - Pos(cx + 17.0, cy, sum(Z_REC) / 2 + 1) * Box(7.0, 6.4, Z_REC[1] - Z_REC[0])
    return r


def balls(v, locked: bool):
    cx, cy = centre(v)
    rb = 15.6 if locked else 18.4
    out = None
    for i in range(3):
        a = math.radians(90 + 120 * i)
        b = Pos(cx + rb * math.cos(a), cy + rb * math.sin(a), sum(Z_GROOVE) / 2) * Sphere(2.4)
        out = b if out is None else out + b
    return out


def adapter(v, locked: bool) -> list[Part]:
    drop = ("Grasp handle", "Gold contact pads", "SMA linear actuator", "Actuator mount", "Fiducial", "Override")
    cx, cy = centre(v)
    out = []
    for p in c20.build_parts(True):
        if p.name.startswith(drop):
            continue
        out.append(Part(f"Adapter {tag(v)}: {p.name}", Pos(cx, cy, 0) * p.shape, p.material, p.kind, p.color,
                        explode=p.explode - 40, rigid=p.rigid, intended_contact=p.intended_contact))
    out += [Part(f"Adapter {tag(v)}: coupling receptacle", receptacle(v, v == DATUM_V), "Al 6061-T6", "machined",
                 "#6d8fa8", explode=-40),
            Part(f"Adapter {tag(v)}: coupling balls (spring, sleeve-locked)", balls(v, locked), "Steel", "cots",
                 "#c0392b", explode=-40, rigid=False),
            Part(f"Adapter {tag(v)}: SMA actuator (sleeve release)", Pos(cx, cy + 60.0, 13.0) * Box(52, 15, 14),
                 "Electronics", "cots", "#3b4a59", explode=-40)]
    return out


def stud(v):
    cx, cy = centre(v)
    s = Pos(cx, cy, (Z_REC[0] + 4 + Z_B0) / 2) * Cylinder(R_STUD, Z_B0 - Z_REC[0] - 4)
    s = s - Pos(cx, cy, sum(Z_GROOVE) / 2) * (Cylinder(R_STUD + 1, Z_GROOVE[1] - Z_GROOVE[0]) -
                                               Cylinder(R_GROOVE, Z_GROOVE[1] - Z_GROOVE[0]))
    if v == DATUM_V:
        s = s + Pos(cx + 17.0, cy, (Z_REC[0] + 6 + Z_B0) / 2) * Box(6.0, 6.0, Z_B0 - Z_REC[0] - 6)
    return s


def box_parts() -> list[Part]:
    holes = [(centre(v)[0], centre(v)[1], 2 * (R_STUD + (0.2 if v == DATUM_V else FLOAT + 1.5))) for v in VOXELS]
    names = ["Grasp handle 1 (front lid, contact pads)", "Grasp handle 2 (front lid, contact pads)"]
    hx, hy = HANDLES[1]
    parts = [p for p in common_box_parts(handle_names=names, base_z0=Z_B0, body_z0=Z_B1,
                                         bracket_holes={1: [(hx, hy, 30.0)]})]   # rev B: plunger bush
    parts[0] = Part("Base plate (5 mm 6061, ribbed)", base_plate(holes, z0=Z_B0), "Al 6061-T6", "machined", "#8fa3b8",
                    explode=60)
    loom = None
    for v in VOXELS:
        cx, cy = centre(v)
        kind = "datum: rigid + key" if v == DATUM_V else f"floating ±{FLOAT:.0f} mm"
        parts += [Part(f"Coupling stud {tag(v)} ({kind})", stud(v), "Steel", "machined", "#9aa0a6", explode=40,
                       rigid=(v == DATUM_V)),
                  Part(f"Pogo contact block {tag(v)}", Pos(cx - 30.0, cy, Z_B1 + 3.0) * Box(14, 20, 6), "Electronics",
                       "cots", "#d4af37", explode=60)]
        if v != DATUM_V:          # rev B: steel ball-cage float plate instead of the elastomer bushing
            parts.append(Part(f"Float plate {tag(v)} (steel ball cage, ±{FLOAT:.0f} mm, ±1 mm axial)", Pos(cx, cy, (Z_B0 + Z_B1) / 2) *
                              (Cylinder(R_STUD + FLOAT + 1.5, BASE_T) - Cylinder(R_STUD + 0.1, BASE_T)), "Steel", "cots",
                              "#6b6f75", explode=60))
        parts.append(Part(f"Sleeve pusher {tag(v)} (in the stud)", Pos(cx, cy, (Z_REC[0] + 5.0 + Z_B1 + 2.0) / 2) *
                          Cylinder(2.5, Z_B1 + 2.0 - Z_REC[0] - 5.0), "Steel", "machined", "#5a5a5a", explode=40,
                          rigid=(v == DATUM_V)))
        s = 1 if cy > 0 else -1
        c = floor_cable(cx - 30.0, cy, cx - 30.0, s * (Y_EDGE - 15.0), Z_B1 + 2.0)
        loom = c if loom is None else loom + c
    parts.append(Part("Wire looms (back layer)", loom, "Electronics", "cots", "#a35c2a", explode=60))
    pads = contact_pads()
    parts.append(Part("Gold contact pads (handles)", pads, "Stainless", "cots", "#d4af37", explode=240))
    for (hx, hy), s in zip(HANDLES, (-1, 1)):
        parts += [lid_cover(hx, hy, hx, s * Y_EDGE, w=8.0), wall_channel(hx, s, "wire", z0=Z_B1)]
    # rev B: mechanical sleeve release: +Y key on a plunger -> Bowden in a +Y wall channel -> cable tree -> pushers
    hx, hy = HANDLES[1]
    dx, dy = centre(DATUM_V)
    tree = floor_cable(hx + 60.0, Y_EDGE - 10.0, hx + 60.0, dy, Z_B1 + 2.0)
    for v in VOXELS:
        cx, cy = centre(v)
        tree = tree + floor_cable(hx + 60.0, cy, cx, cy, Z_B1 + 2.0)
    yw = Y_EDGE - 2.0                          # centre of the 6 mm +Y wall zone
    run = Pos(hx + 60.0, yw, (Z_B1 + Z_TOP) / 2) * Cylinder(2.5, Z_TOP - 2.0 - Z_B1)
    parts += [Part("Release plunger housing (outside the lid)", Pos(hx, hy, Z_TOP + BRACKET_T + 0.25) *
                   (Cylinder(24, 0.5) - Cylinder(22.5, 4)), "Al 6061-T6", "machined", "#c8c8cc", explode=230),
              Part("Sleeve release cable tree (back layer)", tree, "Steel", "cots", "#2b2b2b", explode=60),
              Part("Sleeve release Bowden (+Y wall channel)", run, "Steel", "cots", "#2b2b2b", explode=200),
              wall_channel(hx + 60.0, 1, "cable", z0=Z_B1),
              lid_cover(hx + 60.0, hy + 40.0, hx + 60.0, Y_EDGE, w=10.0)]
    return parts


def build_parts(locked: bool) -> tuple[list[Part], dict]:
    ad = []
    for v in VOXELS:
        ad += adapter(v, locked)
    bx, spec = finish_box(box_parts(), {"+y": 6.0, "-y": 3.0})      # rev B: +Y cable channel (release Bowden)
    return ad + bx, spec


def build() -> Concept:
    (locked, spec), (released, _) = build_parts(True), build_parts(False)
    carry = carry_calc()
    info = dict(
        revision=('Rev B: a mechanical sleeve-release linkage (the +Y key on a plunger, a Bowden cable in the +Y wall and a back-layer cable tree to a pusher in every stud) backs up the six SMA sleeves (F11); the elastomer float bushings became steel ball-cage float plates (F7 creep); the keys are machined 6061 on lid brackets tied to the walls (F3).'),
        short="Adapter panels + self-latching couplings",
        family="Two-stage: interface panels on each face, box clicks onto them (ball-lock couplings)",
        tagline="Every face carries a standard adapter panel; the box clicks onto six ball-lock couplings (one rigid, five floating) and is released by a 1 s pulse.",
        principle=(
            "Two stages. First, each of the six voxel faces gets a standard interface panel from the panel study, C20: "
            "push-in dogs into its four bosses, SMA release, with a central coupling receptacle in place of its "
            "grasp handle. Then the box, which has one coupling stud per voxel unit under its back plate, is pushed on. "
            "Each stud's groove snaps past three spring balls in its receptacle, self-latching like a quick-connect. "
            "The bottom-centre stud is rigid and carries an anti-rotation key, so it is the box's whole datum and takes "
            "the weight. The other five sit in float mounts (±3 mm), so each follows its own adapter. "
            "Release: fingertip contacts on the two front-lid handles feed pogo contacts at every coupling (wires in "
            "3 mm side-wall channels), each adapter's SMA actuator pulls its ball sleeve back, and the box lifts off. "
            "The adapters stay as reusable wall infrastructure. Rev B: the +Y key rides a plunger in a bush in its lid bracket; pulling it 12 mm draws a Bowden cable down a 6 mm channel in the +Y wall to a cable tree in the back layer, whose six pushers (one down each hollow stud) push the adapters' ball sleeves open, a mechanical release that needs no current and no adapter electronics. The floating studs sit in steel ball-cage float plates (±3 mm in plane on caged balls between hardened plates, ±1 mm axial on a wave spring) instead of elastomer bushings, so the peel tension no longer creeps a polymer. Both keys are machined 6061 on 3 mm lid brackets riveted to the top and bottom walls (carry jaw-vertical)."),
        actuation="Stage 1: push each adapter on (C20). Stage 2: two-arm push of the box (~60 N, six clicks). Remove: both arms grasp, 1 s pulse, lift.",
        install=["(Once per face) push the adapter panel on: four dogs click (C20).",
                 "Both arms carry the box by its two front-lid handles; studs over the six receptacles.",
                 "Push: the keyed datum stud enters the bottom-centre receptacle, the floating studs centre in theirs, six clicks.",
                 "Release and retract."],
        remove=["Both arms grasp (contacts → pogo pins → adapter SMAs), 1 s pulse: all ball sleeves open.",
                "Backup (no current): pull the +Y key 12 mm on its plunger: the cable tree pushes all six sleeves open.",
                "Lift the box off (~0 N); the adapters stay (each removable later by its own C20 pulse)."],
        arms="2 (coordinated)",
        parts_note="Per face: C20 adapter (receptacle, spring balls + SMA sleeve release). Box: 6 studs (1 keyed rigid, 5 in steel ball-cage float plates) with sleeve pushers, back-layer cable tree + Bowden to the +Y plunger key, 6 pogo blocks, wire looms, wall channels, ribbed back plate, shell, 2 6061 keys with pads on lid brackets.",
        calc=dict(seat_N=60.0, retain_N=1800.0, coupling_N=1500.0, carry=carry, release_pull_N=120.0),
        calc_text=("Rough sizing: each adapter holds ~300 N (4 C20 dog pins), so the box gets ~1800 N through six couplings, "
                   "3× the 589 N design pull. Peel goes through six central couplings, about 0.3 m apart in each direction, "
                   "into stiff adapter plates. Float needed at a coupling ≤2.1 mm (voxel centre error); the float plates give "
                   "±3 mm. Cost: the adapters add ~22 mm of depth behind the box, so the bay is shallower."
                   + " Rev B: the float plates carry the stud tension in steel (no TPU creep); the release pull is ~6 × ~15 N sleeve springs + cable friction ≈ 120 N on the +Y key (within an iiwa pull, reacted by the box weight on the other key)." + carry_text(carry)),
        capture="Receptacle lead-in ±4 mm; floating studs ±3 mm on top of that.",
        pros=["One interface standard for the whole wall: panels, 1 × 1 and N × M boxes all dock on the same adapters.",
              "Lattice error is taken in designed steel float plates, never at the voxel.",
              "Box removal is a pulse and a lift; adapters stay."],
        cons=["Two stages: an adapter per face before any box.",
              "Adapters cost ~22 mm of depth: the smallest payload bay of the set.",
              "Two electrical paths (box → pogo → adapter).",
              'Rev B release pull (~120 N on the plunger key) loads that key in tension: the 6061 key, bush and bracket take it, but the arm must react it while the other arm holds the box.',
              'The back-layer cable tree and six pushers add parts and ~1 mm of depth (float clearance).'],
        variants=["Push-to-release couplings (no electronics; one more robot motion).",
                  "C19 cam adapters (no electronics at the wall)."],
        tests=["Coupling self-latch force and float.", "Release through pogo contacts at 20 kg hanging load.",
               "Adapter plate stiffness under peel.",
              'Mechanical sleeve release through the cable tree at 20 kg hanging (force, sequence).',
              'Float plate stiffness and creep under the static stud tension.',
              'Install with five adapters ±1 mm out of plane.'],
        ratings=dict(robot_simplicity=3, insertion_force=5, retention=5, removability=5, tolerance=5,
                     cross_voxel=5, moment=4, handling=4, robustness=4, parts=2, bar_loading=5, scalability=5),
        derived_from="C20 (adapter) + robot tool-changer coupling",
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Powered release (electric / air)", carry="Two arms, coordinated",
                      datum="Keyed rigid coupling in the bottom-centre voxel; five floating couplings",
                      registration="Voxel-centred"),
        summary=dict(push_N=60.0, retain_N=1800.0, force_note=" (adapter-limited, est.)",
                     actions="Adapters: 1 push each; box: 2 arms · push (1 s pulse to remove)",
                     robot_if="Adapter receptacles; two 6061 front-lid keys with contact pads on lid brackets, the +Y key on a release plunger",
                     voxel_if="Via the adapters: all 24 boss bores (C20 dogs)"),
        reversibility=dict(steps="Both arms grasp, 1 s pulse, lift; adapters stay", actions=2, voxel_load_N=0,
                           life="10,000+", wear="Coupling balls/groove (hardened)", verify="Release current + lid tags (D415)",
                           fallback="Pull the +Y key on its plunger: mechanical sleeve release (robot, no current)", score=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(x, y, handle_z()), yaw=0) for x, y in HANDLES]
    c = Concept("M4", "M4 · Adapter panels + self-latching couplings", locked, states={"insert": released}, info=info,
                section=("Y", (centre((1, 2))[0], centre((1, 2))[1]), 60.0), grasp=grasp)
    c.bay_spec = spec
    c.adapter_prefix = "Adapter"
    c.retention = [(tuple(f"Adapter {tag(v)}: Bevelled" for v in VOXELS), 1.0)]
    c.box_retention = ("Coupling stud",)
    c.elements = [(centre(v)[0] + bx, centre(v)[1] + by, 75.0) for v in VOXELS for bx, by in BORES]
    return c
