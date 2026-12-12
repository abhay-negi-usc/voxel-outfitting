"""C10 - Cam-lever expansion plugs in the boss bores (friction + bulge).

Each bore gets a rubber sleeve on a centre bolt with a bottom washer. With the lever up, the
sleeve is a loose Ø19.4 plug that drops in with no force. Folding the cam lever flat pulls
the bolt up about 2 mm, squashing the sleeve so it grips the bore wall and bulges behind the
boss end (the principle of a pipe test plug or well-nut).

Rev B: a stack of four stainless disc springs between the sleeve and the bottom washer stores most of
the cam stroke, so the sleeve load survives urethane compression set (F7); the sleeve is a harder
90A grade; only plug 1 is a near-tight datum, the other three are relieved Ø18.6 plugs (F4)."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot

from ..common import (KEY_DEPTH, grasp_handle, C_COTS, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, at_bore,
                      common_parts, foot, handle_center_z, revolve_profile)
from ..voxel import BORES

C_RUBBER = "#3d3f44"
PIVOT_Z = Z_SHEET_TOP + 8.0
LEVER_L = 32.0


DISC_N, DISC_T, DISC_H0 = 4, 0.45, 1.05      # Ø18/Ø9.2 x 0.45 disc springs (series stack): count, thickness, free height
DISC_FLAT = 0.45                              # deflection per disc when the lever is folded (75 % of the 0.6 cone)
DISC_RI, DISC_RO = 4.6, 9.0
Z_SLEEVE_BOT = -16.0
SLEEVE_SQUASH = 0.8                           # sleeve axial squash when locked (rev A: whole 2 mm stroke)
STROKE = DISC_N * DISC_FLAT + SLEEVE_SQUASH   # cam rise


def sleeve(bulged: bool, r_free: float = 9.7):
    if bulged:
        zb = Z_SLEEVE_BOT + SLEEVE_SQUASH
        prof = [(3.2, -0.5), (10.0, -0.5), (10.0, -10.0), (11.5, -12.2), (11.0, zb + 1.2), (r_free, zb),
                (3.2, zb)]
    else:
        prof = [(3.2, -0.5), (r_free, -0.5), (r_free, Z_SLEEVE_BOT), (3.2, Z_SLEEVE_BOT)]
    return revolve_profile(prof)


def disc_stack(locked: bool):
    """Series stack of conical disc springs under the sleeve; returns (shape, z_bottom)."""
    h = DISC_H0 - (DISC_FLAT if locked else 0.0)          # cone height incl. thickness
    z = Z_SLEEVE_BOT + (SLEEVE_SQUASH if locked else 0.0)
    out = None
    for i in range(DISC_N):
        if i % 2 == 0:                                     # inner edge up
            prof = [(DISC_RI, z), (DISC_RO, z - h + DISC_T), (DISC_RO, z - h), (DISC_RI, z - DISC_T)]
        else:                                              # outer edge up (series pairs)
            prof = [(DISC_RI, z - h + DISC_T), (DISC_RO, z), (DISC_RO, z - DISC_T), (DISC_RI, z - h)]
        d = revolve_profile(prof)
        out = d if out is None else out + d
        z -= h
    return out, z


def lever(folded: bool):
    """Lever pivots about local X (radial). Up = open; folded flat toward local +Y = locked."""
    arm = Pos(0, 0, PIVOT_Z + LEVER_L / 2) * Box(8, 5, LEVER_L)
    knob = Pos(0, -2.5, PIVOT_Z + LEVER_L - KEY_DEPTH / 2) * Rot(90, 0, 0) * grasp_handle(z0=0.0)   # key paddle
    cam = Pos(0, 0, PIVOT_Z) * Rot(0, 90, 0) * Cylinder(7, 8)
    l = arm + knob + cam
    if folded:
        l = Pos(0, 0, PIVOT_Z) * Rot(-90, 0, 0) * Pos(0, 0, -PIVOT_Z) * l
    return l


def plug_parts(k: int, locked: bool) -> list[Part]:
    r_free = 9.7 if k == 0 else 9.3                     # plug 1 = datum; plugs 2-4 relieved (exact constraint)
    clevis = Pos(0, 0, Z_SHEET_TOP + 4) * (Box(16, 12, 8) - Box(9, 14, 9))
    stack, _ = disc_stack(locked)
    _, z_st0 = disc_stack(False)                        # stack bottom in the open state
    z_w = z_st0 - 0.75                                  # bottom washer centre (1.5 mm thick), open state
    bolt = Pos(0, 0, (z_w - 1.25 + PIVOT_Z) / 2) * Cylinder(3, PIVOT_Z - z_w + 1.25)
    washer = Pos(0, 0, z_w) * Cylinder(9, 1.5)
    dz = STROKE if locked else 0.0                      # the cam lifts bolt + washer by the full stroke
    return [Part(f"Expansion sleeve {k+1}", at_bore(sleeve(locked, r_free), k), "Urethane 90A", "cots",
                 C_RUBBER, explode=-20, intended_contact=locked),
            Part(f"Disc-spring stack {k+1}", at_bore(stack, k), "Stainless", "cots", "#7a8a99",
                 explode=-28),
            Part(f"Centre bolt + washer {k+1}", at_bore(Pos(0, 0, dz) * (bolt + washer), k), "Steel",
                 "cots", C_COTS, explode=-36),
            Part(f"Clevis bracket {k+1}", at_bore(clevis, k), "Al 6061-T6", "machined", C_MACH, explode=50),
            Part(f"Cam lever {k+1}", at_bore(lever(locked), k), "PA12 (MJF)", "fdm", "#e07b39", explode=70)]


def build() -> Concept:
    holes = [(x, y, 7.0) for x, y in BORES]
    common = common_parts(feet=False, extra_holes=holes)
    feet = [Part(f"Standoff foot {k+1}", foot(k) - at_bore(Cylinder(10.25, 12), k), "PETG (FDM)", "fdm",
                 C_FDM2) for k in range(4)]
    locked = common + feet + [p for k in range(4) for p in plug_parts(k, True)]
    insert = common + feet + [p for k in range(4) for p in plug_parts(k, False)]
    info = dict(
        short="Cam-lever expansion plugs",
        family="Friction / expansion (per-pin lever, spring-backed)",
        tagline="Drop four loose plugs into the bores, then flip four levers: disc springs squash the sleeves tight.",
        principle=(
            "Each bore gets a 90A urethane sleeve on a centre bolt, with a stack of four stainless disc "
            "springs and a washer under it. With its cam lever standing up, the sleeve is a loose plug, so "
            "the panel drops in with essentially no force. Folding a lever flat (over-centre cam) lifts the "
            f"bolt {STROKE:.1f} mm: the disc springs take about {DISC_N*DISC_FLAT:.1f} mm of that and push the "
            f"sleeve up with ~300 N, so the sleeve squashes {SLEEVE_SQUASH:.1f} mm, presses on the bore wall and "
            "bulges to about Ø23 behind the boss end: friction plus a soft form fit. Because the steel springs "
            "store most of the stroke, the sleeve load hardly changes when the urethane takes a compression "
            "set. Plug 1 is the datum (Ø19.4 free); plugs 2–4 are relieved (Ø18.6 free) so four near-tight "
            "plugs never fight an imperfect boss pattern; they only centre once they expand."),
        actuation="Place, then fold 4 levers (one arm sequentially, or the second arm while arm 1 holds).",
        install=["Arm 1 places the panel with all levers up (~0 N); plug 1 locates it, plugs 2–4 float.",
                 "Arm 2 (or arm 1 after letting go) presses each lever tip down through 90° (~25–35 N peak at the tip, then an over-centre click).",
                 "Verify that all four levers lie flat (visible to the D415)."],
        remove=["Lift each lever (grasp the knob, pull up); the springs unload and the sleeves relax; lift the panel."],
        arms="1–2",
        parts_note="4 urethane sleeves, 4 stacks of 4 stainless disc springs, 4 bolts + washers, 4 clevis brackets, 4 cam levers, 4 feet, sheet, handle.",
        calc=dict(total_insert_N=5.0, total_retain_N=200.0, stroke_mm=STROKE, disc_travel_mm=DISC_N * DISC_FLAT,
                  sleeve_squash_mm=SLEEVE_SQUASH, stack_force_N=300.0),
        calc_text=(f"Rough sizing: insertion about 0 N (clearance plugs). Cam rise {STROKE:.1f} mm: four series "
                   f"Ø18 × 0.45 mm disc springs deflect {DISC_N*DISC_FLAT:.1f} mm (75 % flat, ~300 N), the sleeve "
                   f"squashes {SLEEVE_SQUASH:.1f} mm. A 15 % compression set of the sleeve (~0.12 mm) costs only about "
                   "7 % of the spring load (rev A, with the urethane taking the whole 2 mm stroke: most of it). "
                   "Each squashed sleeve holds roughly 50–70 N (friction on the bore plus the bulge behind the "
                   "boss), so about 200 N for the panel. Lever tip force about 25–35 N peak."),
        capture="About ±0.3 mm at the datum plug and ±0.7 mm at the relieved plugs, plus the sleeves' rounded lead-in; the rubber absorbs bore-size scatter once expanded.",
        pros=["Zero insertion force, strong hold, fully reversible.",
              "Elastomer tolerates printed-bore size and roundness errors; steel springs hold the load over time.",
              "Levers show the lock state clearly to the camera."],
        cons=["Four lever actions per panel (like C4).",
              "More parts per plug (disc-spring stack) and a longer plug below the boss.",
              "Levers protrude above the panel when open."],
        variants=["One central lever with a cable or rod to all four plugs.",
                  "Off-the-shelf quick-release pipe test plugs.",
                  "A threaded version turned by the wrist (multi-turn)."],
        tests=["Hold force versus cam rise and durometer.", "Hold force after 24 h and 7 days at 40 °C (target ≥ 90 %).",
               "Disc-stack force versus deflection after 200 lever cycles."],
        ratings=dict(robot_simplicity=3, insertion_force=5, retention=4, removability=5,
                     tolerance=4, parts=2, robustness=4, bar_loading=5),
        revision=("Rev B: a stainless disc-spring stack under each sleeve now stores most of the cam stroke, so "
                  "urethane compression set no longer drains the grip, and only plug 1 is near-tight (plugs 2–4 relieved)."),
    )
    x0, y0 = BORES[0]
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C10", "C10 · Cam-lever expansion plugs", locked, states={"insert": insert},
                   info=info, section=("X", BORES[0], 34.0), grasp=grasp, sweep_state="insert")
