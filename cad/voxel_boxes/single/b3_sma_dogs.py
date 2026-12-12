"""B3 - Push-in bore dogs, SMA release; the whole interior is payload (C20 as the box floor).

The C20 floor: four dog pins in the boss bores, bevelled spring dogs that the bores cam in as the
box is pushed onto the wall and that then spring out behind the boss end rings, Bowden cables to a
centre yoke in the standoff gap. The release actuator is a pair of SMA wires (~280 mm, ~4 % stroke
= 11 mm) running up a 4 mm channel inside the +Y wall from the yoke to the front, where the grasp
key with two gold contact pads sits OUTSIDE the lid. Nothing is above the skin: the payload bay
starts 0.5 mm above the floor."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos

from voxel_panels.common import HANDLE_JAW, Z_SHEET_TOP, Concept, Part, handle_center_z
from voxel_panels.concepts import c20_sma_release as c20
from voxel_panels.voxel import BORES

from .common import (BOSS_CAP_N, BOX_TOP, DZ_FRONT, H_CG, MASS_KG, X_IN, Z_LID_IN, bay_metrics, box_parts, lid_strip,
                     lifted, make_bay, no_button_screws, no_floor_tag, payload_rating, wall_channel, wall_check,
                     wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     DOUBLER_T, carry_bracket, carry_calc, carry_text, metal, override_parts, override_text)

TOP = front_top(KEY_PROTRUSION + DOUBLER_T + 0.5)   # rev B: key on a 3 mm lid bracket, still inside one pitch             # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

CH = 4.0                                    # +Y wall channel depth (SMA wires + pad wires)
BAY = make_bay(Z_SHEET_TOP + 0.5, {"+y": CH}, top=TOP)


def build_parts(locked: bool) -> list[Part]:
    parts = [p for p in no_button_screws(no_floor_tag(c20.build_parts(locked)))
             if not p.name.startswith(("SMA linear actuator", "Actuator mount", "Override"))]   # C20's own skin-level
    # override would sit in the payload bay: the box has its own on the front (override_parts)
    parts = lifted(parts, DZ + DOUBLER_T, ("Grasp handle (contact pads)", "Gold contact pads"))
    parts = metal(parts, ("Grasp handle (contact pads)",))          # rev B: machined 6061 key, pads on a PEEK insert
    y_w = X_IN - CH / 2
    sma = None
    for dx in (-4.0, 4.0):
        w = Pos(dx, y_w, (2.0 + LID_IN) / 2) * Cylinder(0.6, LID_IN - 2.0)
        sma = w if sma is None else sma + w
    link = Pos(0, (14 + y_w) / 2, 2.0) * Box(3.0, y_w - 14, 1.6)                # wire to the yoke, in the gap
    parts += [Part("SMA wires (2 × Ø0.5, in the +Y wall channel)", sma + link, "Stainless", "cots", "#8a5a2b",
                   explode=60),
              Part("Wall channel (+Y, 4 mm)", wall_channel("+y", CH, top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=140),
              Part("Lid wire cover", lid_strip("+y", top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=230)]
    parts += [carry_bracket(TOP)] + override_parts(TOP, x_ch=8.0, y_w=y_w, yoke=(0.0, 0.0, 14.0))
    parts += box_parts(top=TOP)
    return parts


def build() -> Concept:
    locked, released = build_parts(True), build_parts(False)
    peel = wall_check([(x, y, BOSS_CAP_N) for x, y in BORES])
    bay = bay_metrics(BAY)
    push = 40.0
    carry = carry_calc()
    info = dict(
        revision=("Rev B: the PETG key on the 1.5 mm lid became a machined 6061 key bolted through a 3 mm lid bracket "
                  "tied to the walls (carried jaw-vertical), and a front pull key on the yoke cable gives a "
                  "robot-reachable mechanical backup to the SMA release (F3 grasp overload, F11 release failure)."),
        short="Push-in dogs, SMA release",
        family="Panel interface as the box floor (push in, electrical release)",
        derived_from="C20",
        tagline="Push the box onto the wall: eight bevelled dogs click behind the bosses. Grasp + 1 s pulse releases. The whole interior is payload.",
        principle=(
            "The box floor is the C20 panel: four turned pins in the boss bores, each with two bevelled spring dogs. "
            "Pushing the box onto the wall, the bores cam the dogs in; behind the boss ends they spring out, and their "
            "flat tops bear on the boss end rings, so no pull can open them. The release needs no actuator box. Two SMA "
            "wires (~280 mm, ~4 % stroke = 11 mm) run from the cable yoke in the standoff gap up a 4 mm channel "
            "inside the +Y wall to the front. There the grasp key with two gold contact pads sits outside the "
            "lid, on the robot side. When the 2F-85's contact fingertips close on it, ~2 A for ~1 s shortens the wires "
            "and retracts all eight dogs. Nothing sits above the 2 mm floor, so the payload bay is the whole box less "
            "one 4 mm channel. Rev B: the key is machined 6061 on a 3 mm 6061 lid bracket riveted to the top and bottom "
            "walls (the box is carried jaw-vertical, weight on the lower fingertip), and a second key on a detented "
            "slide in the +Y lid cover pulls the yoke cable directly: a mechanical release the same gripper can use "
            "if the SMA path fails."),
        actuation="Install: carry by the front key (form-closed grasp), push horizontally (~40 N). Remove: grasp, 1 s pulse, pull off.",
        install=["Grasp the front key; approach the wall; the pins self-locate in the bores.",
                 f"Push horizontally to seat (~{push:.0f} N) while holding the box's weight: eight clicks.",
                 "Release and retract."],
        remove=["Grasp the front key (contacts meet the pads), ~2 A for 1 s: the SMA wires retract the dogs.",
                "Pull straight off (~0 N on the voxel); current off.",
                "Backup (no current): grip the override pull key, pull 12 mm along +Y (dogs in), hold with the second "
                "arm or regrasp the front key and pull off."],
        arms="1",
        parts_note="C20 floor (4 pins, 8 bevelled dogs, cables, yoke) + 2 SMA wires in a 4 mm wall channel + machined front key with pads on a 3 mm lid bracket + override pull key and cable + box. Flush M3s in the floor.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, boss_cap_N=BOSS_CAP_N, push_N=push, carry=carry,
                  retain_N=4 * BOSS_CAP_N, current_A=2.0, pulse_s=1.0, bay=bay),
        calc_text=(wall_text(peel) + f" Push-in ~{push:.0f} N (eight bevelled dogs at ~5 N), horizontal and reacted "
                   "by the mobile base. Release: two Ø0.5 mm SMA wires, ~2 A for ~1 s, ~11 mm of stroke. "
                   f"Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site)." + carry_text(carry)
                   + override_text("all eight dogs")),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm.",
        pros=["The largest clean payload bay of the set: the back layer is only the 2 mm floor.",
              "Simplest robot program: push to install; the release needs no extra motion.",
              "Box load goes into the bosses; a pull on the box cannot open it."],
        cons=["Custom fingertips with spring contacts and a current source on the arm.",
              "Rev B lid bracket and override key cost ~3 mm of bay depth and add a second grasp feature (~0.3 kg).",
              "SMA is slow to cool and dislikes hot payloads; keep the wire channel insulated from the bay.",
              "~40 N push while holding a 5 kg box, reacted by the base."],
        variants=["Payload-powered release (the box's own electronics drive the SMA).",
                  "Blind-mate connector in the floor, aligned by the pins (back layer +10 mm)."],
        tests=["Release reliability versus contact force.", "Peel and creep test on a printed boss.",
               "SMA wire heat into the payload bay.",
               "Carry test: 5 kg jaw-vertical at 3 g-equivalent on the 6061 key and bracket (lid deflection).",
               "Override pull force with the dogs under the static peel load."],
        ratings=dict(robot_simplicity=5, moment_capacity=5, removability=5, handling=4, tolerance=4,
                     robustness=3, modularity=3, insertion_force=3, parts=3,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Powered release (electric / air)", carry="One arm, front grasp key", registration="Voxel-centred"),
        summary=dict(push_N=push, retain_N=4 * BOSS_CAP_N, force_note="(boss-limited, est.)",
                     actions="1 arm · push (grasp + 1 s pulse to remove)",
                     robot_if="6061 grasp key (31 × 31 × 12 mm) with 2 contact pads on a 3 mm lid bracket (15 mm proud) + override pull key; peg-lock fingertips with spring contacts",
                     voxel_if="4 × Ø20 boss bores: bevelled dogs behind the boss end rings",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Grasp, 1 s pulse, pull off", actions=1, voxel_load_N=0.0, life="10,000+",
                           wear="Contacts; dog springs", verify="SMA current; pull force ~0",
                           fallback="Override pull key on the yoke cable (front, robot-gripped, no current)", score=5),
        bay=BAY,
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(TOP + DOUBLER_T)), yaw=0)]
    return Concept("B3", "B3 · Push-in dogs, SMA release", locked, states={"insert": released}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp)
