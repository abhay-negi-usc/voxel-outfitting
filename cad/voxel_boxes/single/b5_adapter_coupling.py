"""B5 - Adapter plate + push-in coupling with an electrical release (two-stage, modular).

REDESIGN (payload bay): no twist shaft. Stage 1, once per site: an adapter plate, i.e. the C20 panel
(push-in bore dogs, SMA release) with a low coupling ring on its skin in place of the handle, is
pushed onto the wall. Stage 2, every box swap: the box stands on four short posts (two with dowels)
and its spigot drops into the ring, where two bevelled dogs snap behind the ring's internal groove
lip. A small SMA wire in the spigot, powered through two pads on the box's front key and wires
in a 4 mm wall channel, pulls them in again. Both stages use the same robot skill (push; grasp +
pulse + pull), the box never touches the voxel, and the bay starts 24.5 mm from the wall."""
from __future__ import annotations

from build123d import Box, Cylinder, Plane, Polygon, Pos, extrude

from voxel_panels.common import (C_COTS, C_MACH, HANDLE_JAW, Z_SHEET_TOP, Concept, Part, handle_center_z,
                                 revolve_profile)
from voxel_panels.concepts import c20_sma_release as c20
from voxel_panels.voxel import BORES

from .common import (BOSS_CAP_N, BOX_TOP, DZ_FRONT, H_CG, MASS_KG, X_IN, Z_LID_IN, bay_metrics, box_parts, lid_strip,
                     lifted, make_bay, no_button_screws, no_floor_tag, payload_rating, wall_channel, wall_check,
                     wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     DOUBLER_T, carry_bracket, carry_calc, carry_text, metal)

TOP = front_top(KEY_PROTRUSION + DOUBLER_T + 0.5)   # rev B: key on a 3 mm lid bracket, still inside one pitch             # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

Z_BOX0 = 22.0                      # box floor plate underside (Z 22..24)
POSTS = [(108.0, 108.0), (-108.0, 108.0), (-108.0, -108.0), (108.0, -108.0)]
DOWELS = (0, 2)
GROOVE = (9.0, 13.0)               # ring internal groove (Z)
DOG_Z = (9.5, 12.5)
CH = 4.0
BAY = make_bay(Z_BOX0 + 2.5, {"+y": CH}, top=TOP)
COUPLING_CAP_N = 1000.0            # two hardened dogs on a steel ring lip (est.)
LIP_RAMP_DEG = 8.0                 # rev B: lip underside ramped 8° (below the ~11° dry steel friction angle: still locks)


def ring():
    import math as _m
    lip = GROOVE[1] - 3.0 * _m.tan(_m.radians(LIP_RAMP_DEG))       # rev B: ramped lip (dogs slide in under residual load)
    prof = [(20.0, Z_SHEET_TOP), (30.0, Z_SHEET_TOP), (30.0, 20.0), (20.0, 20.0), (20.0, GROOVE[1]),
            (23.0, lip), (23.0, GROOVE[0]), (20.0, GROOVE[0])]
    r = revolve_profile(prof)
    for s in (-1, 1):                                       # flats: the adapter's own grasp feature
        r = r - Pos(s * (22.0 + 10), 0, 13) * Box(20, 80, 20)
    return r


def spigot_dogs(locked: bool):
    lo, hi = (16.5, 22.5) if locked else (13.5, 19.4)
    z0, z1 = DOG_Z
    d = None
    for s in (-1, 1):
        pts = [(lo, z0), (hi - 2.0, z0), (hi, z0 + 2.0), (hi, z1), (lo, z1)]
        b = extrude(Plane.YZ * Polygon(*[(s * y, z) for y, z in pts], align=None), amount=3.0, both=True)
        d = b if d is None else d + b
    return d


def adapter_parts() -> list[Part]:
    base = [p for p in no_floor_tag(c20.build_parts(True))
            if not p.name.startswith(("SMA linear actuator", "Actuator mount", "Grasp handle", "Gold contact",
                                      "Override"))]       # C20's skin-level override would sit under the coupling ring
    pads = None
    for s in (-1, 1):
        p = Pos(s * 22.3, 0, 13) * Box(0.6, 14, 8)
        pads = p if pads is None else pads + p
    bushes = None
    for i in DOWELS:
        x, y = POSTS[i]
        b = Pos(x, y, Z_SHEET_TOP + 2) * (Cylinder(7, 4) - Pos(0, 0, 1) * Cylinder(4.1, 4))
        bushes = b if bushes is None else bushes + b
    sma = Pos(0, -70, Z_SHEET_TOP + 2) * Box(80, 20, 4)
    out = [Part(f"Adapter: {p.name}", p.shape, p.material, p.kind, p.color, p.explode, p.rigid, p.intended_contact,
                p.qty) for p in base]
    out += [Part("Adapter: coupling ring (flats = adapter grasp)", ring(), "Steel", "machined", "#7f8c99", explode=40),
            Part("Adapter: ring contact pads", pads, "Stainless", "cots", "#d4af37", explode=40),
            Part("Adapter: dowel bushes", bushes, "Steel", "cots", C_COTS, explode=30),
            Part("Adapter: SMA wire pack (under cover)", sma, "Electronics", "cots", "#3b4a59", explode=30)]
    return out


def box_side(locked: bool) -> list[Part]:
    posts = dowels = None
    for i, (x, y) in enumerate(POSTS):
        z0 = Z_SHEET_TOP + 4 if i in DOWELS else Z_SHEET_TOP
        p = Pos(x, y, (z0 + Z_BOX0) / 2) * Cylinder(8, Z_BOX0 - z0)
        posts = p if posts is None else posts + p
        if i in DOWELS:
            d = Pos(x, y, z0 - 1.5) * Cylinder(4.0, 3.0)
            dowels = d if dowels is None else dowels + d
    floor = Pos(0, 0, Z_BOX0 + 1) * Box(2 * X_IN + 2.9, 2 * X_IN + 2.9, 2)
    zs0 = 7.5
    spigot = Pos(0, 0, (zs0 + Z_BOX0) / 2) * Cylinder(19.6, Z_BOX0 - zs0)
    spigot = spigot - Pos(0, 0, sum(DOG_Z) / 2) * Box(6.4, 50, DOG_Z[1] - DOG_Z[0] + 0.4)
    y_w = X_IN - CH / 2
    wires = Pos(0, (20 + y_w) / 2, 21.0) * Box(3, y_w - 20, 1.0) + \
        Pos(0, y_w, (21.0 + LID_IN) / 2) * Cylinder(1.5, LID_IN - 21.0)
    parts = [Part("Box posts", posts, "Al 6061-T6", "machined", C_MACH, explode=150),
             Part("Box dowel pins", dowels, "Steel", "cots", C_COTS, explode=150),
             Part("Box floor plate", floor, "Al 5052-H32 sheet", "sheet", "#9fb0c2", explode=150),
             Part("Coupling spigot (box side, SMA wire inside)", spigot, "Steel", "machined", "#5d6d7e", explode=150),
             Part("Spigot dogs", spigot_dogs(locked), "Steel", "machined", "#c0392b", explode=150, rigid=False),
             Part("Pad wires (in the +Y wall channel)", wires, "Steel", "cots", "#8a5a2b", explode=160),
             Part("Wall channel (+Y, 4 mm)", wall_channel("+y", CH, z0=Z_BOX0 + 2, top=TOP), "PETG (FDM)", "fdm", "#9fb0c2",
                  explode=170),
             Part("Lid wire cover", lid_strip("+y", top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=230)]
    h, pads = c20.handle_with_pads()
    parts += metal(lifted([Part("Grasp handle (contact pads, front)", h, "PETG (FDM)", "fdm", "#f0a030"),
                           Part("Gold contact pads", pads, "Stainless", "cots", "#d4af37")], DZ + DOUBLER_T,
                          ("Grasp handle", "Gold contact pads")), ("Grasp handle",))
    parts.append(carry_bracket(TOP))
    for p in box_parts(z0=Z_BOX0 + 2, top=TOP):
        parts.append(Part(p.name, p.shape, p.material, p.kind, p.color, p.explode + 40, p.rigid, p.intended_contact,
                          p.qty))
    return parts


def adapter_open() -> list[Part]:
    """The adapter alone, as the robot pushes it onto the voxel in stage 1 (dogs compliant)."""
    return adapter_parts()


def docking():
    """(adapter, box open, box locked, retention prefix) for the box-on-adapter checks."""
    return adapter_parts(), box_side(False), box_side(True), ("Spigot dogs",)


def build() -> Concept:
    adapter = adapter_parts()
    locked, released = adapter + box_side(True), adapter + box_side(False)
    peel = wall_check([(x, y, BOSS_CAP_N) for x, y in BORES])
    T_c = peel["W_N"] * H_CG / (POSTS[0][0])               # coupling tension, box pivoting on its bottom posts
    T_1 = T_c / 3.0                                          # static (1 g)
    push_rel = 1.3 * T_1                                     # robot push during the pulse: unloads the dogs
    bay = bay_metrics(BAY)
    carry = carry_calc()
    info = dict(
        revision=("Rev B: the ring lip is ramped 8° and the robot pushes the box ~1 mm in during the release pulse, so the "
                  "spigot dogs are unloaded when the SMA pulls them (F11, dogs pinned by the constant peel); the front key "
                  "is machined 6061 on a 3 mm lid bracket tied to the walls (F3)."),
        short="Adapter + push-in coupling",
        family="Two-stage: standard interface panel + self-latching coupling",
        derived_from="C20 (adapter)",
        tagline="Push a C20 adapter onto the wall once; boxes then push onto its coupling ring and release with a 1 s pulse through the front key.",
        principle=(
            "This splits the problem in two. Stage 1, once per site: an adapter plate, the C20 panel with a low steel "
            "coupling ring on its skin where its handle was, is pushed onto the wall; its bevelled dogs click behind the "
            "four boss rings. The ring's two flats carry contact pads, so the adapter itself can be released by grasp + "
            "pulse. Stage 2, every box swap: the box stands on four short posts (two with dowels into bushes on the "
            "adapter) and its spigot drops into the ring. Two bevelled dogs snap behind the ring's internal groove lip, "
            "a self-latching coupling. A short SMA wire inside the spigot, powered through the pads on the box's front "
            "handle and two wires in a 4 mm wall channel, pulls them in again. Both stages use the same robot skill "
            "(push; grasp + pulse + pull). The box never touches the voxel, and the coupling sits in a 24.5 mm back "
            "layer, so the payload bay is clear. Rev B: on the wall the constant peel pins the spigot dogs against the "
            "lip, so the release is now 'push, pulse, pull': the robot pushes the box ~1 mm toward the wall (the dogs "
            "come off the lip) while the SMA fires, and the lip's underside is ramped 8° (below the friction angle, so "
            "it still locks) so any residual load helps the dogs in. The key is machined 6061 on a 3 mm lid bracket."),
        actuation="Once per site: push the adapter on (C20). Each box: carry by the front key (form-closed grasp), push onto the ring. Remove: grasp, pulse, pull.",
        install=["(Once) Push the adapter onto the wall by its ring flats (~40 N, dogs click behind the bosses).",
                 "Grasp the box's front key; approach; dowels and spigot engage (±0.1 mm on the adapter).",
                 "Push ~15 N: the spigot dogs click behind the ring lip. Release."],
        remove=["Grasp the box's key (contacts meet the pads), push ~1 mm toward the wall (unloads the dogs), 1 s pulse: "
                "spigot dogs retract; pull off. The adapter stays.",
                "(Rarely) Remove the adapter: grasp the ring flats, 1 s pulse, pull off."],
        arms="1",
        parts_note="Adapter = C20 floor + coupling ring (8° ramped lip) with pads + dowel bushes + SMA pack; box = posts, dowels, floor, spigot with 2 dogs and an SMA wire, 6061 front key with pads on a 3 mm lid bracket, wires in a 4 mm channel.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, boss_cap_N=BOSS_CAP_N, coupling_tension_N=T_c,
                  coupling_cap_N=COUPLING_CAP_N, coupling_sf=COUPLING_CAP_N / T_c, push_N=15.0, carry=carry,
                  coupling_static_N=T_1, release_push_N=push_rel, lip_ramp_deg=LIP_RAMP_DEG,
                  retain_N=4 * BOSS_CAP_N, bay=bay),
        calc_text=(f"Coupling: with the box pivoting on its bottom posts, the 3 g peel puts ~{T_c:.0f} N on the central "
                   f"coupling against ~{COUPLING_CAP_N:.0f} N for two hardened dogs on a steel lip (safety "
                   f"~{COUPLING_CAP_N / T_c:.1f}); the weight goes into the dowels as shear. Adapter to voxel: "
                   + wall_text(peel) +
                   f" Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site); the adapter stage costs ~18 mm "
                   "of depth against B3." + f" Release (rev B): the static peel holds the dogs on the lip with ~{T_1:.0f} N; "
                   f"a ~{push_rel:.0f} N push toward the wall during the pulse (reacted by the base) takes them off it, and "
                   f"the {LIP_RAMP_DEG:.0f}° ramp gives an inward push of ~{T_1 * 0.14:.0f} N on the dogs from any load left." +
                   carry_text(carry)),
        capture="Adapter: ±3 mm (pins). Box on adapter: ±4 mm (spigot chamfer), then ±0.1 mm (dowels).",
        pros=["Boxes become voxel-agnostic and swap with a push and a pulse; the bosses see one install per site.",
              "Most precise box location (dowels on a machined adapter) and room for a blind-mate connector by the dowels.",
              "Same robot skill for adapter and box; no twist, no shaft."],
        cons=["Two parts per site and ~18 mm less payload depth than B3.",
              "Two SMA releases (adapter and box) and contact fingertips on the robot.",
              "First install takes two robot sequences.",
              "Release needs a ~90 N push held through the 1 s pulse (force-controlled), reacted by the base."],
        variants=["Blind-mate power/data connector beside a dowel (back layer unchanged).",
                  "Cable release in the wall channel (squeeze tabs, as B2) instead of SMA.",
                  "The same ring on a 1 × 2 adapter (multi-voxel study)."],
        tests=["Coupling pull and moment test.", "Docking with ±4 mm error.",
               "SMA release of the spigot dogs on the wall: with and without the push, versus residual load.",
               "Ramped-lip self-locking under vibration (does the 8° ramp creep the dogs in?)."],
        ratings=dict(robot_simplicity=4, moment_capacity=5, removability=5, handling=4, tolerance=5,
                     robustness=4, modularity=5, insertion_force=5, parts=1,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock",
                      feature="Adapter plate (on boss bores)", removal="Powered release (electric / air)",
                      carry="One arm, front grasp key", registration="Voxel-centred"),
        summary=dict(push_N=15.0, retain_N=4 * BOSS_CAP_N, force_note=f"(bosses; coupling ~{COUPLING_CAP_N:.0f} N)",
                     actions="1 arm · push onto the adapter (grasp + pulse to remove)",
                     robot_if="6061 grasp key with contact pads on a 3 mm lid bracket (15 mm proud); adapter ring flats (44 mm); peg-lock fingertips",
                     voxel_if="Adapter on 4 × Ø20 boss bores (C20 dogs); box on the adapter ring",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Grasp, push ~1 mm, 1 s pulse, pull off (adapter stays)", actions=1, voxel_load_N=0.0,
                           life="100,000+ (coupling)", wear="Spigot dogs and ring lip (hardened)",
                           verify="SMA current; connector continuity", fallback="Pull-loop in the wall channel", score=5),
        bay=BAY,
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(TOP + DOUBLER_T)), yaw=0)]
    return Concept("B5", "B5 · Adapter + push-in coupling", locked, states={"insert": released}, info=info,
                   section=("Y", (66.0, 0.0), 96.0), grasp=grasp)
