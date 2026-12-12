"""M5 - Two-arm squeeze-release box (C15 on each end): each grasp carries its end and holds its dogs in.

C15's squeeze tabs, twice, as the two carry handles on the OUTSIDE of the front lid (one over each
outer column). Closing a 2F-85 on its tabs (68 -> 44 mm) pulls a Bowden cable across the outside of the lid,
down a 6 mm channel in that side wall and through the back layer to the dogs of its half of the box;
opening the gripper lets the dog springs drive them out behind the boss ends. A round pin (weight) and a
diamond pin (angle) in the bottom-centre voxel are the only locators; the 22 dog pins float. On the wall
the tabs are vertical, so each arm carries its ~10 kg share on its lower finger as a form fit."""
from __future__ import annotations

from build123d import Pos

from voxel_panels.common import Concept, Part, Z_SHEET_TOP
from voxel_panels.concepts import c7_squeeze_release as c7
from voxel_panels.concepts import c15_squeeze_bore_pins as c15
from .common import (BRACKET_T, STEP, carry_calc, carry_text, lid_bracket, BORES_ALL, CAP_DOG_PIN, DATUM_V, HANDLES, VOXELS, Y_EDGE, Z_BASE_TOP, Z_TOP, bore, centre,
                     common_box_parts, datum_nose, dog_pin_parts, finish_box, floor_cable, lid_cover, move_bore_foot,
                     tag, wall_channel)

ROUND, DIAMOND = (DATUM_V, 2), (DATUM_V, 0)
LIFT = Z_TOP + BRACKET_T - Z_SHEET_TOP            # rev B: tab units sit on 3 mm lid brackets
Z_FLOOR = Z_BASE_TOP + 1.5


def side_of(v) -> int:
    """Which handle releases voxel v: -Y handle column 0 + the bottom-centre voxel, +Y handle the rest."""
    return -1 if v[1] == 0 or (v[1] == 1 and v[0] == 0) else 1


def handle_parts(locked: bool) -> list[Part]:
    """C7 base + C15 tabs (14 mm tabs with grasp-key cheeks and peg sockets) on the outside of the lid; the
    guide rails are redrawn at tab height."""
    from build123d import Cylinder, Rot
    from voxel_panels.common import KEY_DEPTH, TAB_H, TAB_Z0
    out = []
    for (x, y), s in zip(HANDLES, (-1, 1)):
        tag_ = '-Y' if s < 0 else '+Y'
        from voxel_boxes.single.common import tab_block
        for p in [tab_block()] + c15.tabs(locked):            # rev B: 6061 slide block (hard stop) + 6061 tabs
            if p.name.startswith("Squeeze tab"):
                p = Part(p.name, p.shape, "Al 6061-T6", "machined", "#c8c8cc", p.explode)
            out.append(Part(f"{p.name} [{tag_} handle]", Pos(x, y, LIFT) * p.shape, p.material, p.kind, p.color,
                            explode=240))
        from voxel_panels.common import grasp_handle
        out.append(Part(f"Fixed carry key (6061) [{tag_} handle]", Pos(x - 110.0, y, 0) * grasp_handle(z0=Z_TOP + BRACKET_T),
                        "Al 6061-T6", "machined", "#c8c8cc", explode=240))
        out.append(lid_bracket(x, y, 1 if s < 0 else 2))
        rails = None
        for yy in (-(KEY_DEPTH / 2 - 2.5), KEY_DEPTH / 2 - 2.5):
            r = Pos(x, y + yy, LIFT + TAB_Z0 + TAB_H / 2) * Rot(0, 90, 0) * Cylinder(1.5, 2 * c7.TAB_OUT + 4)
            rails = r if rails is None else rails + r
        out.append(Part(f"Guide rails [{tag_} handle]", rails, "Steel", "cots", "#9aa0a6", explode=240))
    return out


def build_parts(locked: bool) -> tuple[list[Part], dict]:
    parts = common_box_parts(holes=[(x, y, 4.0) for x, y, v, k in BORES_ALL], handles=())
    parts += [Part("Datum foot (round, weight) " + tag(*ROUND), move_bore_foot(*ROUND) + datum_nose(*ROUND, "round"),
                   "PETG (FDM)", "fdm", "#4fa3a5"),
              Part("Datum foot (diamond) " + tag(*DIAMOND), move_bore_foot(*DIAMOND) + datum_nose(*DIAMOND, "diamond"),
                   "PETG (FDM)", "fdm", "#4fa3a5")]
    for v in VOXELS:
        for k in range(4):
            if (v, k) not in (ROUND, DIAMOND):
                parts += dog_pin_parts(v, k, locked, "Spring dogs", sprung=True)
    for (hx, hy), s in zip(HANDLES, (-1, 1)):
        cab = floor_cable(hx, s * (Y_EDGE - 15.0), hx, hy, Z_FLOOR)
        for v in VOXELS:
            if side_of(v) != s:
                continue
            cx, cy = centre(v)
            c = floor_cable(hx, hy, cx, cy, Z_FLOOR)
            for k in range(4):
                if (v, k) not in (ROUND, DIAMOND):
                    c = c + floor_cable(cx, cy, *bore(v, k), Z_FLOOR)
            cab = cab + c
        parts += [Part(f"Bowden cables {'+Y' if s > 0 else '-Y'} (back layer)", cab, "Steel", "cots", "#2b2b2b", explode=80),
                  lid_cover(hx, hy + s * 40.0, hx, s * Y_EDGE), wall_channel(hx, s, "cable")]
    parts += handle_parts(locked)
    return finish_box(parts, {"+y": 6.0, "-y": 6.0})


def build() -> Concept:
    (locked, spec), (squeezed, _) = build_parts(True), build_parts(False)
    elements = [(x, y, CAP_DOG_PIN) for x, y, v, k in BORES_ALL if (v, k) not in (ROUND, DIAMOND)]
    carry = carry_calc()
    info = dict(
        revision=('Rev B: each tab handle became 6061 tabs on a machined 6061 slide block they bottom on when squeezed, plus a fixed 6061 carry key, all on a 3 mm lid bracket tied to the walls (F3), and every floating dog pin rides a 2 mm sprung carrier that lands on its own boss face (F4: rev A left 20 of 22 dogs unlatched with ±1 mm steps).'),
        short="Two-arm squeeze-release box",
        family="Grasp-actuated, cable-driven bore dogs (C15 on each carry handle)",
        tagline="Each arm squeezes its end's lid tabs to carry with its dogs retracted, and opens to lock them.",
        principle=(
            "C15's squeeze tabs (14 mm tall, with the standard grasp-key cheeks and peg sockets), twice, as the two carry handles on the outside of the front lid, one over each "
            "outer column. Closing a 2F-85 on its tabs (68 → 44 mm) pulls a Bowden cable across the outside of the lid, down a "
            "6 mm channel in that side wall and through the back layer to the dogs of its half of the box. Opening the "
            "gripper lets the dog springs drive them out behind the boss ends. A round pin (weight) and a diamond pin "
            "(angle) in the bottom-centre voxel are the only locators, and the 22 dog pins float (≤2.8 mm per voxel). On "
            "the wall the tabs are vertical, so each arm carries its ~10 kg share on its lower finger as a form fit. Rev B: the tabs only actuate. They are 6061 and slide on a machined 6061 block; squeezed fully they bottom on its hard stops, so each arm's ~10 kg goes fingertip → tab (compression) → block → 3 mm 6061 lid bracket → top and bottom walls (squeeze with the jaw vertical). A fixed 6061 key on each bracket takes transport and hand-over grasps with the box locked. Each floating pin, its foot and its dogs form one carrier on a soft wave-spring cartridge (2 mm travel), so every carrier seats on its own voxel's boss face even with that voxel ±1 mm out of plane."),
        actuation="Two arms: grasp (squeeze), place, release. Remove: grasp both, lift.",
        install=["Both arms squeeze their end's lid tabs: all dogs retract; ~10 kg per arm.",
                 "Coordinated approach; the datum pins find the bottom-centre voxel.",
                 "Seat (~0 N).",
                 "Both grippers open: dogs spring out behind 22 boss ends.",
                 "Retract; verify the tab gaps and lid tags (D415)."],
        remove=["Both arms grasp their tabs (dogs retract), lift straight off (~0 N)."],
        arms="2 (coordinated)",
        parts_note="2 squeeze-tab handles (C7/C15) on the lid, 2 Bowden cable runs (lid covers, wall channels, back-layer yokes), 22 floating dog pins with springs, round + diamond pins, ribbed back plate, shell.",
        calc=dict(squeeze_N=180.0, retain_N=1650.0, payload_kg=20.0, carry=carry, step_mm=STEP),
        calc_text=("Rough sizing: each handle retracts 11 dog pins (22 springs at ~5 N plus cable friction over the lid edge and "
                   "down the wall), ~180 N of squeeze (2F-85: up to ~235 N), so little margin. Retention 22 × ~75 N ≈ 1650 N. "
                   "Handling: 20 kg shared by two iiwa 14 (≈12 kg usable each); the CoM is ~150 mm behind the grasp, so "
                   "~15 N·m per wrist static (40 N·m available)."
                   + f" Out of plane (rev B): with the five non-datum voxels ±{STEP:.0f} mm off the datum plane, rigid pins left 20 of 22 dog pins unlatched in the lattice check; on sprung carriers all latch (step cases)." + carry_text(carry, "two tab blocks (and the fixed keys beside them)")),
        capture="Datum pins ±3 mm; floating pins ±1.5 mm, ±0.3° per voxel.",
        pros=["Grasp-only robot program: carry, place, open; zero insertion and removal force.",
              "No electronics; payload bay clear (two 6 mm wall channels).",
              "Lock state follows the grasp: impossible to leave it half-latched."],
        cons=["Squeeze force near the 2F-85 limit with 11 dogs per handle and long cable runs.",
              "Both arms must keep squeezing for the whole carry.",
              "Long Bowden runs with bends at the lid edge: friction and adjustment.",
              "Each arm still holds ~10 kg: about twice the 2F-85's rated payload; the metal tabs and block take it, the gripper is the limit (test, or keep M5 boxes ≤10 kg).",
              'Rev B adds 20 carrier springs, two slide blocks, two fixed keys and two brackets.'],
        variants=["Squeeze tabs that only release a cam bar (lower squeeze force).",
                  "Push-in dogs with the squeeze used only for removal."],
        tests=["Squeeze force with 11 dogs per cable.", "Two-arm carry of 20 kg at 3 g.", "Float with five voxels offset.",
              'Squeeze-carry 10 kg per arm jaw-vertical with the tabs bottomed on the block (slip, finger load).',
              'Install with five voxels ±1 mm out of plane: all 22 dog pins latch.'],
        ratings=dict(robot_simplicity=4, insertion_force=5, retention=5, removability=5, tolerance=4,
                     cross_voxel=5, moment=5, handling=3, robustness=3, parts=3, bar_loading=5, scalability=3),
        derived_from="C15",
        taxonomy=dict(actuation="Grasp / release only", retention="Spring-held positive lock", feature="Boss bores",
                      removal="Reverse the lock motion", carry="Two arms, coordinated",
                      datum="Round + diamond pins in the bottom-centre voxel; 22 floating pins",
                      registration="Voxel-centred"),
        summary=dict(push_N=0.0, retain_N=1650.0, force_note=" (boss-limited, est.)", actions="2 arms · grasp, place, release",
                     robot_if="Two 6061 squeeze-tab units on 6061 slide blocks (68 → 44 mm) + 2 fixed 6061 keys, on 3 mm lid brackets",
                     voxel_if="Centre-bottom voxel: lowest bore (round pin: weight) + +X bore (diamond); 22 bores (dogs)"),
        reversibility=dict(steps="Grasp both (squeeze), lift", actions=1, voxel_load_N=0, life="10,000+",
                           wear="Cables (adjust), dog springs", verify="Tab gaps + lid tags (D415)",
                           fallback="Pull-rings on the cable runs at the lid covers", score=5),
    )
    from voxel_panels.common import TAB_GRIP_Z
    grasp = [dict(jaw=2 * c7.TAB_OUT, center=(x, y, LIFT + TAB_GRIP_Z), yaw=0) for x, y in HANDLES]
    c = Concept("M5", "M5 · Two-arm squeeze-release box", locked, states={"insert": squeezed}, info=info,
                section=("Y", bore((1, 2), 1), 32.0), grasp=grasp, sweep_state="insert")
    c.bay_spec = spec
    c.retention = ("Spring dogs",)
    c.elements = elements
    return c
