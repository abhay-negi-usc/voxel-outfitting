"""B2 - Squeeze-release bore pins; tabs on the front face, cables in a wall channel (C15 floor).

The C15 floor is kept: four dog pins in the boss bores, Bowden cables to a centre yoke in the
standoff gap. C15's spring-loaded squeeze tabs move OUTSIDE the lid (the robot side of the wall)
and pull a two-cable Bowden run along a lid cover to the +Y edge, down a 6 mm channel inside the
+Y wall and across the standoff gap to the yoke. The carrying grasp squeezes the tabs (dogs in);
opening the gripper locks the box. Nothing crosses the payload bay."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos

from voxel_panels.common import TAB_GRIP_Z, Z_SHEET_TOP, Concept, Part, at_bore, common_parts, foot
from voxel_panels.common import C_FDM2, C_MACH
from voxel_panels.concepts import c7_squeeze_release as c7
from voxel_panels.concepts import c15_squeeze_bore_pins as c15
from voxel_panels.voxel import BORES

from .common import (BOSS_CAP_N, BOX_TOP, DZ_FRONT, H_CG, MASS_KG, X_IN, Z_LID_IN, bay_metrics, box_parts, lid_strip,
                     lifted, make_bay, no_button_screws, payload_rating, wall_channel, wall_check, wall_text,
                     KEY_PROTRUSION, TAB_PROTRUSION, WALL_T, front_metrics, front_rails, front_top,
                     DOUBLER_T, carry_bracket, carry_calc, carry_text, fixed_key, metal, tab_block)

TOP = front_top(TAB_PROTRUSION + DOUBLER_T)    # rev B: tab unit and key on a 3 mm lid bracket               # front face: box + front features fit one lattice pitch
LID_IN = TOP - WALL_T
DZ = TOP - Z_SHEET_TOP                         # lift for front-mounted keys/tabs

CH = 6.0                                     # +Y wall channel depth (two Bowden cables)
BAY = make_bay(Z_SHEET_TOP + 0.5, {"+y": CH}, top=TOP)
TOP_NAMES = ("Handle base", "Squeeze tab", "Compression springs")


def build_parts(locked: bool) -> list[Part]:
    parts = no_button_screws(common_parts(feet=False, handle=False, tag=False))
    yoke = Pos(0, 0, 2.0) * Cylinder(14, 2.4)
    y_w = X_IN - CH / 2
    run = Pos(0, y_w, (2.0 + LID_IN) / 2) * Cylinder(2.5, LID_IN - 2.0)            # down the wall channel
    gap = Pos(0, (14 + y_w) / 2, 2.0) * Box(4.0, y_w - 14, 2.4)                        # across the standoff gap
    parts.append(Part("Bowden cables + yoke", c15.cables() + yoke + gap, "Steel", "cots", "#2b2b2b", explode=-8))
    parts.append(Part("Bowden run (in the +Y wall channel)", run, "Steel", "cots", "#2b2b2b", explode=60))
    parts.append(Part("Wall channel (+Y, 6 mm)", wall_channel("+y", CH, top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=140))
    parts.append(Part("Lid cable cover", lid_strip("+y", top=TOP), "PETG (FDM)", "fdm", "#9fb0c2", explode=230))
    pin = c15.pin_body()
    for k in range(4):
        parts.append(Part(f"Standoff foot {k+1}", foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(7.1, 6), k),
                          "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"Dog pin {k+1}", at_bore(pin, k), "Al 6061-T6", "machined", C_MACH, explode=-15))
        parts.append(Part(f"Pin dogs {k+1}", at_bore(c15.dogs(locked), k), "Steel", "machined", "#c0392b",
                          explode=-15))
    parts += metal(lifted([tab_block()] + c15.tabs(locked), DZ + DOUBLER_T, TOP_NAMES), ("Squeeze tab",)) + \
        [front_rails(DZ + DOUBLER_T), carry_bracket(TOP), fixed_key(TOP)]
    parts += box_parts(top=TOP)
    return parts


def build() -> Concept:
    locked, insert = build_parts(True), build_parts(False)
    peel = wall_check([(x, y, BOSS_CAP_N) for x, y in BORES])
    bay = bay_metrics(BAY)
    carry = carry_calc()
    info = dict(
        revision=("Rev B: the squeeze tabs (now 6061) slide on a machined 6061 block they bottom on when squeezed, and a "
                  "fixed 6061 carry key sits beside them; both bolt through a 3 mm lid bracket tied to the walls, so the "
                  "box never hangs on PETG tabs or Ø3 rails (F3 grasp overload)."),
        short="Squeeze-release bore pins",
        family="Panel interface as the box floor (grasp-actuated)",
        derived_from="C15",
        tagline="C15 under the box; its squeeze tabs stand on the front face and a Bowden run goes down a 6 mm wall channel, so the carrying grasp is the lock.",
        principle=(
            "The box floor is the C15 panel: four turned pins in the boss bores, each with two spring dogs that pop out "
            "behind the boss end ring, retracted by Bowden cables from a centre yoke in the standoff gap. C15's "
            "spring-loaded squeeze tabs sit outside the lid, on the robot side of the wall. Their two-cable Bowden "
            "run goes along a lid cover to the +Y edge, down a 6 mm channel inside the +Y wall and across the standoff "
            "gap to the yoke, so nothing crosses the payload bay. Closing the 2F-85 on the tabs (68 → 44 mm) retracts "
            "all eight dogs, and the tabs' form-fit grooves carry the box. Opening the gripper locks it. Rev B: the tabs "
            "only actuate. They are 6061 and slide on a machined 6061 block; squeezed fully they bottom on its hard "
            "stops, so the weight goes from the fingertip through the tab in compression into the block, the 3 mm 6061 "
            "lid bracket and the top and bottom walls (squeeze with the jaw vertical). A fixed 6061 key on the same "
            "bracket takes transport and hand-over grasps with the box locked."),
        actuation="Grasp (squeeze) → place → release. Remove: grasp → pull off.",
        install=["Grasp the two front tabs: peg-lock fingertips seat their pegs in the key faces (dogs retract).",
                 "Approach the wall; the pins self-locate in the bores; seat (~0 N).",
                 "Open the gripper: the dogs spring out behind the boss ends.",
                 "Retract; tab gap = locked indicator."],
        remove=["Grasp the tabs (dogs retract), pull straight off (~0 N on the voxel)."],
        arms="1",
        parts_note="C15 floor (4 pins, 8 dogs, cables, yoke) + Bowden run in a 6 mm wall channel + 6061 squeeze tabs on a 6061 slide block + fixed 6061 carry key, both on a 3 mm lid bracket + box.",
        calc=dict(mass_kg=MASS_KG, h_cg=H_CG, peel=peel, boss_cap_N=BOSS_CAP_N, squeeze_N=100.0, push_N=0.0, carry=carry,
                  retain_N=4 * BOSS_CAP_N, bay=bay),
        calc_text=(wall_text(peel) + " Squeeze ~100 N (eight dog springs plus a ~600 mm cable run with two bends), "
                   "within the 2F-85's 235 N. While carried the squeezed tabs bottom on the 6061 block. "
                   f"Payload bay {bay['dims_mm'][0]:.0f} × {bay['dims_mm'][1]:.0f} × {bay['dims_mm'][2]:.0f} mm = "
                   f"{bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the lattice site)."
                   + carry_text(carry, "tab block (and the fixed key beside it)")),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm.",
        pros=["Grasp-only program: carrying and locking are the same grasp.",
              "Same load path as B3 (bosses) with zero insertion and removal force.",
              "Almost the whole interior is payload (one 6 mm channel)."],
        cons=["Long cable run (~600 mm, two bends) adds friction and stretch; needs adjusters.",
              "The squeeze-carry still needs the full squeeze held (~100 N) through the whole place: a dropped squeeze locks early.",
              "Rev B bracket, block and fixed key cost ~3 mm of bay and ~0.3 kg.",
              "Most parts of the boss-based options (cables, eight dogs)."],
        variants=["Push-pull rod in the wall channel instead of the Bowden run.",
                  "Two tab sets (two arms) for 8 kg boxes."],
        tests=["Squeeze force versus cable length and routing.", "Peel and creep test on a printed boss.",
               "Carry test with 5 kg jaw-vertical on the squeezed tabs (bottomed on the block) and on the fixed key."],
        ratings=dict(robot_simplicity=5, moment_capacity=5, removability=5, handling=3, tolerance=4,
                     robustness=3, modularity=3, insertion_force=5, parts=1,
                     payload=payload_rating(bay["pct_site"])),
        taxonomy=dict(actuation="Grasp / release only", retention="Spring-held positive lock",
                      feature="Boss bores", removal="Reverse the lock motion", carry="One arm, front squeeze tabs", registration="Voxel-centred"),
        summary=dict(push_N=0.0, retain_N=4 * BOSS_CAP_N, force_note="(boss-limited, est.)",
                     actions="1 arm · grasp, place, release",
                     robot_if="Two 6061 squeeze tabs with key faces on a 6061 slide block (19 mm proud, 68 → 44 mm) + fixed 6061 carry key, on a 3 mm lid bracket; peg-lock fingertips",
                     voxel_if="4 × Ø20 boss bores: spring dogs behind the boss end rings",
                     payload_L=bay["litres"], payload_pct=bay["pct_site"]),
        reversibility=dict(steps="Grasp (squeeze), pull off", actions=1, voxel_load_N=0.0, life="~5,000 (cables)",
                           wear="Cable and dog springs", verify="Tab gap (D415), gripper width",
                           fallback="Pull the cable loop in the wall channel by hand", score=5),
        bay=BAY,
    )
    grasp = [dict(jaw=2 * c7.TAB_OUT - 2 * c7.TRAVEL, center=(0, 0, TAB_GRIP_Z + DZ + DOUBLER_T), yaw=0)]
    return Concept("B2", "B2 · Squeeze-release bore pins", locked, states={"insert": insert}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")
