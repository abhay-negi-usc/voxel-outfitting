"""B7 - Corner-centred box: one voxel unit of box, centred where four voxels meet.

Shifted half a pitch in both directions, the footprint has a large open window at its centre (the
four voxels' corner windows, bounded by one diamond bar from each voxel about 110 mm out) and,
at each edge midpoint, a pair of bosses straddling the box boundary (centres 3 mm outside it),
one from each of the two voxels on that edge. Each boss pair is shared with the neighbouring
box: this box takes one boss per edge in a pinwheel (one per voxel), the neighbour takes the
other. A D-shaped half-pin drops into the box-side part of each chosen bore (it never crosses
the box boundary, so neighbours can already be in place) and a single bevelled dog snaps
tangentially behind the boss ring. One box ties four voxels together. Release: SMA wires in a
wall channel through the front key's contacts (as B3). Back layer = the 2 mm floor; the
central window stays open as a pass-through into the lattice."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, extrude

from voxel_panels.common import (C_FDM2, C_MACH, C_SHEET, HANDLE_JAW, STANDOFF, Z_SHEET_TOP, Concept, Part,
                                 handle_center_z, sheet_panel)
from voxel_panels.concepts import c20_sma_release as c20
from voxel_panels.voxel import BORE_OFFSET

from .common import (BOX_TOP, DZ_FRONT, H_CG, HALF_PITCH, MASS_KG, X_IN, Z_LID_IN, bay_metrics, box_parts,
                     lid_strip, lifted, make_bay, payload_rating, voxels_in_box_frame, wall_channel, wall_check,
                     wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     DOUBLER_T, FLOAT_TRAVEL, carry_bracket, carry_calc, carry_text, float_spring, metal,
                     override_parts, override_text)

TOP = front_top(KEY_PROTRUSION + DOUBLER_T + 0.5)   # rev B: key on a 3 mm lid bracket, still inside one pitch             # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

S = HALF_PITCH - BORE_OFFSET                # 21.8
E = HALF_PITCH                              # 154.1: boss centres on the edge lines, 3 mm outside the box
# pinwheel: (bore centre, inward unit vector toward the box centre = the boss's tangential direction)
DPINS = [((E, S), (-1.0, 0.0)), ((-S, E), (0.0, -1.0)), ((-E, -S), (1.0, 0.0)), ((S, -E), (0.0, 1.0))]
ALL_BOSSES = [(sx * E, sy * S) for sx in (-1, 1) for sy in (-1, 1)] + [(sx * S, sy * E) for sx in (-1, 1) for sy in (-1, 1)]
DPIN_CAP_N = 120.0                          # rev B: two dogs on a D-pin (one each side, ~2 x 60 N on part of a ring), est.
D0, D1 = 3.5, 9.8                            # D-pin: the part of the bore circle 3.5..9.8 mm from its centre, box side
D1_FLOAT = 8.3                               # rev B: D-pins 3 and 4 relieved 1.5 mm and sprung outward (radial float)
LOCATE = (0, 1)                              # rev B: D-pins 1 (x) and 2 (y) locate rigidly; 3 and 4 float radially
# rev B: four spring hook latches catch the four central diamond bars (one per voxel), on the diagonals
HOOK_U = (96.0, 110.0)                       # along the diagonal from the box centre (window edge at ~105.5)
HOOK_Z = (-9.5, -5.6)                        # tongue under the bar (bar Z -5..0), 0.6 mm gap like the dogs
HOOK_CAP_N = 25.0                            # diamond bar near mid-span, est.
DOG_Z = (-13.2, -10.6)
CH = 4.0
BAY = make_bay(Z_SHEET_TOP + 0.5, {"+y": CH}, top=TOP)


def solids():
    return voxels_in_box_frame(HALF_PITCH, HALF_PITCH, rows=(-1, 0, 1, 2), cols=(-1, 0, 1, 2))


def _frame(c, n):
    """Local frame at a D-pin: u = inward (toward the box centre), v = along the edge."""
    ang = math.degrees(math.atan2(n[1], n[0]))
    return lambda shp: Pos(c[0], c[1], 0) * Rot(0, 0, ang) * shp


def dpin_local(r1: float = D1):
    """D-pin (box-side part of the bore) on its carrier bracket. Rev B: the bracket is only 2 mm tall (Z 0..2, it
    lands on the boss face) and floats axially on a spring stack under the skin; r1 < D1 = radially relieved pin."""
    body = Pos(0, 0, -7.0) * Cylinder(r1, 22.0) & Pos((D0 + r1) / 2 + 0.5, 0, -7.0) * Box(r1 - D0 + 1.0, 2 * r1 + 2, 22.0)
    chamfer = Pos(r1 / 2 + D0 / 2, 0, -17.5) * Box(r1, 2 * r1 + 2, 1.0)
    body = body - chamfer
    slot = Pos(6.0, 0, sum(DOG_Z) / 2) * Box(4.8, 2 * D1 + 4, DOG_Z[1] - DOG_Z[0] + 0.4)   # tangential dog slot
    bracket = Pos((D0 + 14.0) / 2, 0, 1.0) * Box(14.0 - D0, 16.0, 2.0)
    return body - slot + bracket


def dog_local(locked: bool):
    """Rev B: two bevelled dogs per D-pin, sliding tangentially (+/-v) out under the boss ring on both sides."""
    lo, hi = (5.5, 10.5) if locked else (0.8, 5.8)
    z0, z1 = DOG_Z
    d = None
    for s in (-1, 1):
        pts = [(s * lo, z0), (s * (hi - 1.6), z0), (s * hi, z0 + 1.6), (s * hi, z1), (s * lo, z1)]
        if s < 0:
            pts = pts[::-1]
        b = Pos(6.0, 0, 0) * extrude(Plane.YZ * Polygon(*pts, align=None), amount=2.0, both=True)
        d = b if d is None else d + b
    return d


def hook_latch(locked: bool, k: int):
    """Spring hook latch on a diagonal: shank down through the central window, bevelled tongue under one voxel's
    diamond bar. Retracted = 7 mm toward the box centre."""
    u0, u1 = HOOK_U
    z0, z1 = HOOK_Z
    off = 0.0 if locked else -7.0
    shank = Pos(u0 + 2.5 + off, 0, (z0 + 4.0) / 2) * Box(5.0, 8.0, 4.0 - z0)
    prof = Polygon((u0 + off, z0), (u1 - 2.0 + off, z0), (u1 + off, z0 + 2.0), (u1 + off, z1), (u0 + off, z1), align=None)
    tongue = extrude(Plane.XZ * prof, amount=4.0, both=True)
    return Rot(0, 0, 45 + 90 * k) * (shank + tongue)


def pad(c):
    p = Pos(c[0], c[1], STANDOFF / 2) * Cylinder(13.0, STANDOFF)
    keep = Pos(0, 0, STANDOFF / 2) * Box(2 * (X_IN - 1.0), 2 * (X_IN - 1.0), STANDOFF + 1)
    return p & keep


def build_parts(locked: bool) -> list[Part]:
    parts = [Part("Panel skin (flat, no flanges)", sheet_panel(skip_flanges=(0, 1, 2, 3)), "Al 5052-H32 sheet",
                  "sheet", C_SHEET, explode=40)]
    for i, (c, n) in enumerate(DPINS):
        f = _frame(c, n)
        rel = i not in LOCATE
        parts.append(Part(f"D-pin {i+1}", f(dpin_local(D1_FLOAT if rel else D1)), "Steel", "machined", C_MACH, explode=-15))
        parts.append(Part(f"D-pin dog {i+1}", f(dog_local(locked)), "Steel", "machined", "#c0392b", explode=-15,
                          rigid=False))
        parts.append(Part(f"D-pin float spring {i+1} (axial, {FLOAT_TRAVEL:.0f} mm)",
                          f(Pos((D0 + 14.0) / 2, 0, 3.0) * Box(14.0 - D0 - 1.0, 14.0, 1.6)), "Steel", "cots", "#6b6f75",
                          explode=-5, rigid=False))
        if rel:
            parts.append(Part(f"D-pin radial float spring {i+1}", f(Pos(14.5, 0, 1.0) * Box(1.0, 12.0, 2.0)),
                              "Steel", "cots", "#6b6f75", explode=-5, rigid=False))
    for k in range(4):
        parts.append(Part(f"Diamond-bar hook latch {k+1}", hook_latch(locked, k), "Steel", "machined", "#a93226",
                          explode=-15, rigid=False))
    for i, c in enumerate(ALL_BOSSES):
        if any(abs(c[0] - d[0][0]) < 1 and abs(c[1] - d[0][1]) < 1 for d in DPINS):
            continue
        parts.append(Part(f"Edge pad (neighbour's boss) {i+1}", pad(c), "PETG (FDM)", "fdm", C_FDM2))
    yoke = Pos(0, 0, 2.0) * Cylinder(12, 2.4)
    cab = None
    for c, n in DPINS:
        L = math.hypot(*c) - 14 - 12
        a = math.degrees(math.atan2(c[1], c[0]))
        k = Pos(0, 0, 2.0) * Rot(0, 0, a) * Pos(12 + L / 2, 0, 0) * Box(L, 2.5, 2.0)
        cab = k if cab is None else cab + k
    parts.append(Part("Bowden cables + yoke (over the open centre)", yoke + cab, "Steel", "cots", "#2b2b2b", explode=-8))
    y_w = X_IN - CH / 2
    sma = None
    for dx in (-4.0, 4.0):
        w = Pos(dx + 40, y_w, (2.0 + LID_IN) / 2) * Cylinder(0.6, LID_IN - 2.0)
        sma = w if sma is None else sma + w
    link = Pos(20, (12 + y_w) / 2, 2.0) * Rot(0, 0, 15) * Box(3.0, y_w - 12, 1.6)
    h, pads = c20.handle_with_pads()
    parts += [carry_bracket(TOP)] + override_parts(TOP, x_ch=49.0, y_w=y_w, yoke=(0.0, 0.0, 12.0))
    parts += [Part("SMA wires (2 × Ø0.5, in the +Y wall channel)", sma + link, "Stainless", "cots", "#8a5a2b",
                   explode=60),
              Part("Wall channel (+Y, 4 mm)", wall_channel("+y", CH, at=40.0, top=TOP), "PETG (FDM)", "fdm", "#9fb0c2",
                   explode=140),
              Part("Lid wire cover", lid_strip("+y", top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=230)]
    parts += lifted([Part("Grasp handle (contact pads, front)", h, "PETG (FDM)", "fdm", "#f0a030"),
                     Part("Gold contact pads", pads, "Stainless", "cots", "#d4af37")], DZ + DOUBLER_T,
                    ("Grasp handle", "Gold contact pads"))
    parts = metal(parts, ("Grasp handle",))
    parts += box_parts(top=TOP)
    return parts


def build() -> Concept:
    locked, released = build_parts(True), build_parts(False)
    fast = [(c[0] + n[0] * 9.0, c[1] + n[1] * 9.0, DPIN_CAP_N) for c, n in DPINS]
    peel = wall_check(fast, bottom_x=-(X_IN + 1.5))          # hooks: secondary catch, not counted
    peel_a = wall_check([(c[0] + n[0] * 9.0, c[1] + n[1] * 9.0, 75.0) for c, n in DPINS], bottom_x=-(X_IN + 1.5))
    bay = bay_metrics(BAY)
    carry = carry_calc()
    info = dict(
        revision=("Rev B: two dogs per D-pin plus four spring hooks on the central diamond bars (peel), D-pins 1-2 "
                  "locate while 3-4 float radially on springs and every D-pin rides a 2 mm axial spring carrier "
                  "(lattice pitch error and out-of-plane steps), a 6061 key on a lid bracket (carry) and a front pull "
                  "key on the yoke cable (SMA backup); against F9, F4, F3 and F11."),
        short="Corner-centred box, pinwheel D-pins",
        family="Corner-registered box (4 voxels), push in, electrical release",
        derived_from="C20",
        tagline="Centre the box where four voxels meet: four half-pins, one per voxel, snap into a pinwheel of shared edge bosses and tie four voxels together.",
        principle=(
            "Shift the box half a pitch in both directions and its footprint covers four voxel corners. At the centre is "
            "a large open window (the four corner windows, bounded by one diamond bar from each voxel about 110 mm out). "
            "At each edge midpoint is a pair of bosses straddling the box boundary, their centres 3 mm outside it, one "
            "from each voxel on that edge. Each pair is shared with the neighbouring box: this box takes one boss per edge, "
            "in a pinwheel that gives one per voxel, and the neighbour takes the other. A steel D-shaped half-pin drops "
            "into the box-side part of each chosen bore. It never crosses the box boundary, so neighbours can already be "
            "fitted. A single bevelled dog then snaps tangentially behind the boss ring. One box ties four voxels "
            "together and spreads its weight and peel over all of them. Release is B3's (SMA wires in a wall channel, "
            "contacts on the front key), and nothing sits above the 2 mm floor. The central window stays open: a "
            "pass-through for cables or sensors into the lattice. Rev B: each D-pin throws two dogs, one each side "
            "under its boss ring, and four spring hook latches reach through the central window behind the four "
            "diamond bars (one per voxel) on the same yoke. Only D-pins 1 (x) and 2 (y) locate; 3 and 4 are relieved "
            "1.5 mm and sprung outward, so lattice pitch error is taken by springs, not by wedged steel in PLA. Every "
            "D-pin hangs on a 2 mm-travel spring carrier whose bracket lands on its own boss face, so a voxel standing "
            "±1 mm out of plane still gets its dogs behind its ring. The key is machined 6061 on a 3 mm lid bracket "
            "(carried jaw-vertical) and a front pull key on the yoke cable releases everything without current."),
        actuation="Install: carry by the front key (form-closed grasp), push (~20 N). Remove: grasp, 1 s pulse, pull off.",
        install=["Grasp the front key; approach the wall at a 4-voxel corner; the four D-pins self-centre in the "
                 "pinwheel bores (their flats face outward, so they wedge the box onto the corner).",
                 "Push (~20 N): four clicks as the dogs pass behind four boss rings in four voxels.",
                 "Release and retract."],
        remove=["Grasp (contacts meet the pads), ~2 A for 1 s: dogs retract.", "Pull straight off (~0 N on the voxels)."],
        arms="1",
        parts_note="4 steel D-pins (2 locating, 2 radially sprung) on axial spring carriers with 8 bevelled dogs, 4 diamond-bar hook latches, 4 edge pads on the neighbours' bosses, cables + yoke, 2 SMA wires in a wall channel, 6061 front key with pads on a lid bracket, override pull key, box.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, peel_rev_a=peel_a, dpin_cap_N=DPIN_CAP_N, push_N=20.0,
                  hook_cap_N=HOOK_CAP_N, carry=carry, float_travel_mm=FLOAT_TRAVEL,
                  retain_N=4 * DPIN_CAP_N, bay=bay, voxels_engaged=4),
        calc_text=(wall_text(peel, "top D-pin") + f" Rev B: each D-pin has two dogs on parts of its boss ring "
                   f"(~{DPIN_CAP_N:.0f} N, est.; rev A one dog, ~75 N, safety ~{peel_a['safety']:.1f} at 3 g); the four "
                   f"hook latches (~{HOOK_CAP_N:.0f} N each on the diamond bars) are a secondary catch, not counted; four voxels share the load, so no single "
                   f"voxel sees more than ~{peel['peel_max_N']:.0f} N at 3 g. Float: D-pins 3-4 ±1.5 mm radial on springs, "
                   f"all four ±1 mm axial ({FLOAT_TRAVEL:.0f} mm stack travel, ~1 mm pre-compressed). "
                   f"Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site)." + carry_text(carry)
                   + override_text("the eight dogs and four hook latches")),
        capture="About ±4 mm: the four outward-facing D-pin chamfers wedge the box onto the corner; repeatability ±0.5 mm (the pinwheel takes up the lattice pitch error).",
        pros=["Ties four voxels together and spreads the box load over four nodes in four voxels.",
              "Pinwheel sharing: every edge boss pair serves both neighbouring boxes, with no clash.",
              "Open central window gives a pass-through into the lattice; clear payload bay."],
        cons=[f"Only parts of each boss ring are used: ~{DPIN_CAP_N:.0f} N per D-pin; with the hooks, safety ~{peel['safety']:.1f} at 3 g.",
              "Rev B adds parts: 8 dogs, 4 hook latches, 4 spring carriers, 2 radial springs, bracket and override key.",
              "Tiling offset in both directions: half and quarter boxes at the wall's edges and corners.",
              "D-pins are new, small, highly loaded steel parts (detailing and tests needed)."],
        variants=["Rigid D-pins without carriers on a lattice built to ±0.3 mm flatness (fewer parts).",
                  "SMA-free version: the override pull key as the only release (mechanical, robot-gripped)."],
        tests=["D-pin two-dog capacity and creep on a printed boss.", "Install next to already-fitted neighbours (shared pairs).",
               "Four-voxel tie stiffness with the box fitted.",
               "Install on four voxels with ±1 mm out-of-plane steps and ±0.5 mm pitch error (all dogs and hooks seat).",
               "Hook latch pull-out on a diamond bar."],
        ratings=dict(robot_simplicity=5, moment_capacity=4, removability=5, handling=4, tolerance=5,
                     robustness=4, modularity=4, insertion_force=4, parts=2,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock",
                      feature="Shared edge bosses (pinwheel)", removal="Powered release (electric / air)",
                      carry="One arm, front grasp key", registration="Corner-centred (4 voxels)"),
        summary=dict(push_N=20.0, retain_N=4 * DPIN_CAP_N, force_note="(4 half-bosses in 4 voxels, est.)",
                     actions="1 arm · push at a 4-voxel corner (grasp + 1 s pulse to remove)",
                     robot_if="6061 grasp key (31 × 31 × 12 mm) with 2 contact pads on a 3 mm lid bracket (15 mm proud) + override pull key; peg-lock fingertips with spring contacts",
                     voxel_if="4 shared edge bosses (one per voxel, pinwheel, 2 dogs each) + 4 central diamond bars (hook latches) + 4 edge pads",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Grasp, 1 s pulse, pull off", actions=1, voxel_load_N=0.0, life="10,000+",
                           wear="Contacts; dog springs", verify="SMA current; pull force ~0",
                           fallback="Override pull key on the yoke cable (front, robot-gripped, no current)", score=5),
        bay=BAY, registration=dict(dx=HALF_PITCH, dy=HALF_PITCH),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(TOP + DOUBLER_T)), yaw=0)]
    return Concept("B7", "B7 · Corner-centred, D-pins", locked, states={"insert": released}, info=info,
                   section=("Y", (130.0, S), 40.0), grasp=grasp)
