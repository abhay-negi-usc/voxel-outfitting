"""B6 - Seam-centred box: one voxel unit of box, centred on the seam between two voxels.

The box is shifted half a pitch (154.125 mm) up the wall, so its footprint straddles the top half
of one voxel face and the bottom half of the one above. Fully under its middle are the two seam
bosses, one per voxel, 43.6 mm apart (±21.8 mm from the box centre). Two C20 dog pins sit in them,
with bevelled dogs that click behind both boss rings when the box is pushed on, so one box ties
the two voxels together across their joint. The box's corners land on the partial bosses at the
voxels' sides (D-shaped pads, shared with the neighbouring boxes). Release: SMA wires in a 4 mm
wall channel, through contact pads on the front key (as B3). Back layer = the 2 mm floor.
Tiling: rows offset by half a pitch, with half-height boxes at the wall's top and bottom edges."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot

from voxel_panels.common import (C_FDM2, C_MACH, C_SHEET, HANDLE_JAW, STANDOFF, Z_SHEET_TOP, Concept, Part,
                                 handle_center_z, sheet_panel)
from voxel_panels.concepts import c15_squeeze_bore_pins as c15
from voxel_panels.concepts import c20_sma_release as c20
from voxel_panels.voxel import BORE_OFFSET

from .common import (BOSS_CAP_N, BOX_TOP, DZ_FRONT, H_CG, HALF_PITCH, MASS_KG, X_IN, Z_LID_IN, bay_metrics,
                     box_parts, lid_strip, lifted, make_bay, payload_rating, voxels_in_box_frame, wall_channel,
                     wall_check, wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     DOUBLER_T, FLOAT_TRAVEL, arc_dog_area, arc_dogs, arc_slot, carrier_foot, carry_bracket, carry_calc,
                     carry_text, float_spring, metal, override_parts, override_text)
from .b7_corner_dpins import D1_FLOAT, DPIN_CAP_N, dog_local as dpin_dogs, dpin_local, _frame

TOP = front_top(KEY_PROTRUSION + DOUBLER_T + 0.5)   # rev B: key on a 3 mm lid bracket, still inside one pitch             # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

XS = HALF_PITCH - BORE_OFFSET                       # 21.8: seam bosses at x = -XS (lower voxel), +XS (upper)
PINS = [(-XS, 0.0, 0.0), (XS, 0.0, 180.0)]          # (x, y, yaw): local +x of a pin = away from its voxel centre
CORNERS = [(sx * HALF_PITCH, sy * BORE_OFFSET) for sx in (-1, 1) for sy in (-1, 1)]   # partial side bosses
# rev B: a D-pin (B7's, radially relieved and sprung) with two dogs in the box-side half of every shared corner boss
CPINS = [((x, y), (-1.0 if x > 0 else 1.0, 0.0)) for x, y in CORNERS]
CH = 4.0
BAY = make_bay(Z_SHEET_TOP + 0.5, {"+y": CH}, top=TOP)


def solids():
    """Voxels around the box, in the box frame (box centre on the seam between rows 0 and 1)."""
    return voxels_in_box_frame(HALF_PITCH, 0.0, rows=(-1, 0, 1, 2), cols=(-1, 0, 1))


def foot_at(x, y, yaw):
    f = Pos(x, y, STANDOFF / 2) * Cylinder(16.0, STANDOFF)
    return f - Pos(x, y, 2) * Cylinder(7.1, 6)


def corner_pad(x, y):
    """D-shaped pad on the part of a side boss that lies under this box (the rest is the neighbour's)."""
    pad = Pos(x, y, STANDOFF / 2) * Cylinder(13.0, STANDOFF)
    keep = Pos(0, 0, STANDOFF / 2) * Box(2 * (X_IN - 1.0), 2 * (X_IN - 1.0), STANDOFF + 1)
    return pad & keep


def build_parts(locked: bool) -> list[Part]:
    parts = [Part("Panel skin (flat, no flanges)", sheet_panel(skip_flanges=(0, 1, 2, 3)), "Al 5052-H32 sheet",
                  "sheet", C_SHEET, explode=40)]
    pin, dogs = arc_slot(c15.pin_body()), arc_dogs(locked)          # rev B: two 90° arc dogs per pin (creep)
    for i, (x, y, yaw) in enumerate(PINS):
        parts.append(Part(f"Seam foot {i+1}", carrier_foot(x, y), "PETG (FDM)", "fdm", C_FDM2))   # carrier shoulder
        parts.append(Part(f"Seam float spring {i+1} (axial, {FLOAT_TRAVEL:.0f} mm)", float_spring(x, y), "Steel", "cots",
                          "#6b6f75", explode=-5, rigid=False))
        parts.append(Part(f"Seam dog pin {i+1}", Pos(x, y, 0) * Rot(0, 0, yaw) * pin, "Al 6061-T6", "machined",
                          C_MACH, explode=-15))
        parts.append(Part(f"Seam dogs {i+1}", Pos(x, y, 0) * Rot(0, 0, yaw) * dogs, "Steel", "machined", "#c0392b",
                          explode=-15, rigid=False))
    ccab = None
    for i, ((x, y), n) in enumerate(CPINS):
        f = _frame((x, y), n)
        clear = f(Pos(9.0, 0, 2.0) * Box(13.0, 19.0, 6.0))
        parts.append(Part(f"Corner pad (shared boss) {i+1}", corner_pad(x, y) - clear, "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"Corner D-pin {i+1}", f(dpin_local(D1_FLOAT)), "Steel", "machined", C_MACH, explode=-15))
        parts.append(Part(f"Corner D-pin dogs {i+1}", f(dpin_dogs(locked)), "Steel", "machined", "#c0392b", explode=-15,
                          rigid=False))
        parts.append(Part(f"Corner D-pin springs {i+1} (axial + radial float)",
                          f(Pos(8.75, 0, 3.0) * Box(9.5, 14.0, 1.6)) + f(Pos(14.5, 0, 1.0) * Box(1.0, 12.0, 2.0)),
                          "Steel", "cots", "#6b6f75", explode=-5, rigid=False))
        L = ((x * 0.93) ** 2 + (y * 0.93 - 40) ** 2) ** 0.5
        import math as _m
        a = _m.degrees(_m.atan2(y * 0.93 - 40, x * 0.93))
        k = Pos(0, 40, 2.0) * Rot(0, 0, a) * Pos(L / 2, 0, 0) * Box(L - 20, 2.0, 1.6)
        ccab = k if ccab is None else ccab + k
    parts.append(Part("Corner D-pin cables (to the yoke)", ccab, "Steel", "cots", "#2b2b2b", explode=-8))
    y_w = X_IN - CH / 2
    yoke = Pos(0, 40, 2.0) * Cylinder(10, 2.4)
    cab = None
    for x, y, _ in PINS:
        c = Pos(x / 2, 20, 2.0) * Rot(0, 0, -60 if x < 0 else 60) * Box(46, 2.5, 2.0)
        cab = c if cab is None else cab + c
    parts.append(Part("Bowden cables + yoke", yoke + cab, "Steel", "cots", "#2b2b2b", explode=-8))
    sma = None
    for dx in (-4.0, 4.0):
        w = Pos(dx, y_w, (2.0 + LID_IN) / 2) * Cylinder(0.6, LID_IN - 2.0)
        sma = w if sma is None else sma + w
    link = Pos(0, (50 + y_w) / 2, 2.0) * Box(3.0, y_w - 50, 1.6)
    h, pads = c20.handle_with_pads()
    parts += [carry_bracket(TOP)] + override_parts(TOP, x_ch=8.0, y_w=y_w, yoke=(0.0, 40.0, 10.0))
    parts += [Part("SMA wires (2 × Ø0.5, in the +Y wall channel)", sma + link, "Stainless", "cots", "#8a5a2b",
                   explode=60),
              Part("Wall channel (+Y, 4 mm)", wall_channel("+y", CH, top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=140),
              Part("Lid wire cover", lid_strip("+y", top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=230)]
    parts += lifted([Part("Grasp handle (contact pads, front)", h, "PETG (FDM)", "fdm", "#f0a030"),
                     Part("Gold contact pads", pads, "Stainless", "cots", "#d4af37")], DZ + DOUBLER_T,
                    ("Grasp handle", "Gold contact pads"))
    parts = metal(parts, ("Grasp handle",))
    parts += box_parts(top=TOP)
    return parts


def build() -> Concept:
    locked, released = build_parts(True), build_parts(False)
    peel_a = wall_check([(x, y, BOSS_CAP_N) for x, y, _ in PINS], bottom_x=-(X_IN + 1.5))
    peel = wall_check([(x, y, BOSS_CAP_N) for x, y, _ in PINS] +
                      [(c[0] + n[0] * 9.0, c[1], DPIN_CAP_N) for c, n in CPINS], bottom_x=-(X_IN + 1.5))
    bay = bay_metrics(BAY)
    carry = carry_calc()
    creep = dict(dog_area_revA_mm2=18.0, dog_area_revB_mm2=round(2 * arc_dog_area()),
                 top_static_N=round(peel_a["top_static_N"]), stress_revB_MPa=round(peel_a["top_static_N"] / (2 * arc_dog_area()), 2))
    info = dict(
        revision=("Rev B: D-pins with two dogs in the four shared corner bosses (peel), 90° arc dogs on the seam pins "
                  "(ring creep), 2 mm axial spring carriers on every pin (out-of-plane steps), a 6061 key on a lid "
                  "bracket (carry) and a front pull key on the yoke cable (SMA backup); against F9, F7, F4, F3 and F11."),
        short="Seam-centred box, two seam pins",
        family="Seam-registered box (2 voxels), push in, electrical release",
        derived_from="C20",
        tagline="Shift the box half a pitch so it sits on the joint between two voxels: two pins lock into the facing seam bosses and tie the voxels together.",
        principle=(
            "Shift a voxel-sized box half a pitch (154 mm) up the wall and it straddles the top of one voxel face and the "
            "bottom of the one above. Fully under its middle are the two seam bosses, one per voxel, 43.6 mm apart "
            "(±21.8 mm from the box centre). Two C20 dog pins sit in them (one round, one relieved), with bevelled "
            "dogs that click behind both boss rings as the box is pushed on. One box locks to two voxels and ties "
            "their joint, and the box weight and peel are shared by two nodes in two voxels. The box corners land on "
            "the partial bosses at the voxels' sides through D-shaped pads (the rest of each boss belongs to the "
            "neighbouring box). Release is B3's: two SMA wires in a 4 mm wall channel, powered through pads on the "
            "front key. Nothing sits above the 2 mm floor. Tiling: rows offset half a pitch, with half-height boxes "
            "at the wall's top and bottom edges. Rev B: the box-side half of each shared corner boss takes a B7 D-pin "
            "(radially relieved and sprung, so the seam pins alone locate) with two dogs, which moves most of the peel "
            "to the box's top and bottom edges. The seam-pin dogs are two 90° arcs (half the ring) instead of two narrow "
            "blocks, cutting the PLA bearing stress ~4×. Every pin rides a 2 mm-travel spring carrier whose shoulder "
            "lands on its own boss face, so a voxel standing ±1 mm out of plane still gets its dogs behind its ring. "
            "The key is machined 6061 on a 3 mm lid bracket (carried jaw-vertical) and a front pull key on the yoke "
            "cable releases everything without current."),
        actuation="Install: carry by the front key (form-closed grasp), push (~30 N). Remove: grasp, 1 s pulse, pull off.",
        install=["Grasp the front key; approach the wall at the seam; the two pins self-locate in the seam bores.",
                 "Push (~30 N): twelve clicks as the dogs pass behind both seam bosses and the four corner bosses.",
                 "Release and retract."],
        remove=["Grasp (contacts meet the pads), ~2 A for 1 s: dogs retract.", "Pull straight off (~0 N on the voxels)."],
        arms="1",
        parts_note="2 seam pins with 4 arc dogs + 4 corner D-pins with 8 dogs, all on axial spring carriers, 4 D-shaped corner pads, cables + yoke, 2 SMA wires in a wall channel, 6061 front key with pads on a lid bracket, override pull key, box.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, peel_rev_a=peel_a, boss_cap_N=BOSS_CAP_N, dpin_cap_N=DPIN_CAP_N,
                  push_N=30.0, retain_N=2 * BOSS_CAP_N + 4 * DPIN_CAP_N, bay=bay, voxels_engaged=2, carry=carry,
                  creep=creep, float_travel_mm=FLOAT_TRAVEL),
        calc_text=(wall_text(peel, "top corner D-pins") + f" Rev A had only the two seam pins near the centre "
                   f"(short lever, safety ~{peel_a['safety']:.1f} at 3 g); the corner D-pins (~{DPIN_CAP_N:.0f} N each, est.) "
                   f"sit at the box's top and bottom edges. Seam-pin arc dogs bear on ~{creep['dog_area_revB_mm2']} mm² of "
                   f"ring instead of ~18 mm²: ≤~{creep['stress_revB_MPa']} MPa static even at the rev A load, low enough for PLA creep. Carriers: "
                   f"{FLOAT_TRAVEL:.0f} mm stack travel, ~1 mm pre-compressed, preload above the static per-pin peel. "
                   f"Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site)." + carry_text(carry)
                   + override_text("all twelve dogs")),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm on the round pin; the second pin is relieved across the seam (lattice pitch error).",
        pros=["Ties two voxels together across their joint and shares the box load between them.",
              "The two seam pins sit 43.6 mm apart under the middle: compact, precise location.",
              "Clear payload bay (one 4 mm channel); same push / pulse robot skill as B3."],
        cons=[f"Corner D-pins use only the box-side half of shared bosses: safety ~{peel['safety']:.1f} at 3 g, rests on the "
              "two-dog D-pin estimate (to test).",
              "Rev B part count: 6 pins, 12 dogs, 6 spring carriers, bracket, override key and cable.",
              "Tiling is offset: half-height boxes (or panels) at the wall's top and bottom edges.",
              "The corner pads bear on only part of each side boss (the rest is the neighbour's)."],
        variants=["Rev A (seam pins only, rigid) for light (≤3 kg) boxes on a flat lattice.",
                  "Seam-centred along Y instead (side-by-side voxels) for horizontal rows of boxes."],
        tests=["Two-voxel pull-out and peel with a real seam (pitch error).",
               "Lattice stiffness gain across the seam with the box fitted.",
               "Install across a seam with the upper voxel ±1 mm out of plane: all dogs seat.",
               "Arc-dog creep on a printed boss at the static peel (1,000 h)."],
        ratings=dict(robot_simplicity=5, moment_capacity=5, removability=5, handling=4, tolerance=5,
                     robustness=4, modularity=3, insertion_force=4, parts=2,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Powered release (electric / air)", carry="One arm, front grasp key",
                      registration="Seam-centred (2 voxels)"),
        summary=dict(push_N=30.0, retain_N=2 * BOSS_CAP_N + 4 * DPIN_CAP_N, force_note="(2 seam bosses + 4 half corner bosses, est.)",
                     actions="1 arm · push at the seam (grasp + 1 s pulse to remove)",
                     robot_if="6061 grasp key (31 × 31 × 12 mm) with 2 contact pads on a 3 mm lid bracket (15 mm proud) + override pull key; peg-lock fingertips with spring contacts",
                     voxel_if="2 seam bosses (one per voxel) + 4 shared side bosses (D-pins with two dogs + pads)",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Grasp, 1 s pulse, pull off", actions=1, voxel_load_N=0.0, life="10,000+",
                           wear="Contacts; dog springs", verify="SMA current; pull force ~0",
                           fallback="Override pull key on the yoke cable (front, robot-gripped, no current)", score=5),
        bay=BAY, registration=dict(dx=HALF_PITCH, dy=0.0),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(TOP + DOUBLER_T)), yaw=0)]
    return Concept("B6", "B6 · Seam-centred, seam pins", locked, states={"insert": released}, info=info,
                   section=("Y", (0.0, 0.0), 60.0), grasp=grasp)
