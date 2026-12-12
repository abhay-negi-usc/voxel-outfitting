"""C1 - Spring-backed snap pins in the boss bores (push-to-install).

Each standoff foot carries a two-leg split snap nose that drops into the voxel's
Ø20 boss bore; the barbs spring out behind the boss end face (10 mm deep). Legs flex
tangentially so the barbs never reach toward the perpendicular face's boss.

Rev B: a 0.3 mm stainless inverted-U leaf spring sits in the split between the legs and
pushes them outward, so the barb preload / pull-off stiffness comes from steel; the thinner
PETG legs only form the barb geometry (removes the FDM creep failure mode F7)."""
from __future__ import annotations

from build123d import Box, Pos

from ..common import C_FDM2, Concept, Part, at_bore, common_parts, foot, handle_center_z, HANDLE_JAW
from ..snapfit import cantilever, segment_section, wedge_factor, MATERIALS
from ..voxel import BORES
from ._shared import Z_CATCH, split_snap_nose

MATERIAL = "PETG (FDM)"
RETURN_DEG = 45.0      # 45 = separable by a straight pull; 90 = permanent
LEG_H = 1.0            # PETG leg thickness (rev A: 1.6) - the steel spring now dominates
SPRING_T = 0.3         # 301 stainless, full hard
SPRING_W = 7.0         # spring arm width (along the local radial X)
SPRING_T_MODEL = 0.4   # modelled slightly thicker so it shows in renders
E_STEEL = 193000.0
C_SPRING = "#5b6b7a"


def sprung_snap_nose(return_deg: float = RETURN_DEG, leg_h: float = LEG_H):
    """Split snap nose with thin PETG legs plus a stainless inverted-U leaf spring in the split
    (bight trapped under the foot, arms bearing on the inner leg faces down to barb height).
    Returns (nose, spring, g, spring_calc) in the local nose frame (see split_snap_nose)."""
    nose, g = split_snap_nose(h=leg_h, return_deg=return_deg)
    a_c = g["a_c"]                                   # inner face of each leg (|y| = a_c)
    t = SPRING_T_MODEL
    z_bot = Z_CATCH - 0.8                            # arms reach just below the barb catch face
    arm_h = -z_bot
    spring = Pos(0, 0, -0.3 / 2) * Box(SPRING_W, 2 * a_c, 0.3)               # bight under the foot
    for s in (-1, 1):
        spring = spring + Pos(0, s * (a_c - t / 2 - 0.05), z_bot / 2) * Box(SPRING_W, t, arm_h)
    # per-leg spring rate: cantilever from the bight, same root and barb point as the leg
    I = SPRING_W * SPRING_T ** 3 / 12.0
    P_steel = 3 * E_STEEL * I * g["y"] / g["L"] ** 3
    eps_steel = 3 * g["y"] * (SPRING_T / 2) / g["L"] ** 2
    return nose, spring, g, dict(P_steel=P_steel, strain_pct=100 * eps_steel)


def snap_forces(g: dict, P_steel: float, n_legs: int, lead_deg: float, return_deg: float):
    """Combined steel + PETG leg: returns (petg cantilever result, dict of totals)."""
    w, I, c = segment_section(g["R"], g["h"])
    petg = cantilever(L=g["L"], y=g["y"], I=I, c=c, n_beams=n_legs, material=MATERIAL,
                      lead_deg=lead_deg, return_deg=return_deg)
    mu = MATERIALS[MATERIAL]["mu"]
    P = petg.deflect_force_N + P_steel
    ins, ret = P * wedge_factor(lead_deg, mu), P * wedge_factor(return_deg, mu)
    return petg, dict(deflect_force_N=P, steel_share=P_steel / P, insert_force_N=ins, retain_force_N=ret,
                      n_beams=n_legs, total_insert_N=ins * n_legs, total_retain_N=ret * n_legs,
                      petg_strain_pct=petg.strain_pct)


def build(return_deg: float = RETURN_DEG) -> Concept:
    nose, spring, g, sp = sprung_snap_nose(return_deg=return_deg)
    parts = common_parts(feet=False)
    for k in range(4):
        parts.append(Part(f"Snap foot {k+1}", foot(k) + at_bore(nose, k), MATERIAL, "fdm",
                          C_FDM2, rigid=False))
        parts.append(Part(f"Leaf spring (snap) {k+1}", at_bore(spring, k), "Stainless", "cots",
                          C_SPRING, explode=-12, rigid=False))
    petg, calc = snap_forces(g, sp["P_steel"], 8, g["lead_deg"], return_deg)
    calc.update(steel_strain_pct=sp["strain_pct"], L=g["L"], y=g["y"])
    info = dict(
        short="Bore snap pins",
        family="Compliant snap-fit (passive, steel-sprung)",
        tagline="Push the panel on: four spring-backed split snap noses click behind the boss bores.",
        principle=(
            "Every standoff foot is a single FDM part with a two-leg split nose. The nose enters "
            "the Ø20 boss bore. The barbs deflect the legs inward (tangentially) and then spring "
            "out behind the boss's inner end face, 10 mm deep. A 0.3 mm stainless inverted-U leaf "
            "spring sits in the split: its bight is trapped under the foot and its two arms bear on "
            "the inner faces of the legs down to barb height, so the outward stiffness that sets the "
            "click and the pull-off force comes from steel. The PETG legs are thin (1.0 mm) and only "
            "shape the barbs. The feet seat on the coplanar boss ends, corner struts and frame corners, "
            "so the panel's height is set by the voxel."),
        actuation="Linear push only (one arm).",
        install=["D415 locates the target face (structure fiducials or the face geometry) from about 0.45 m; "
                 "a second look at about 0.3 m refines the pose.",
                 "Grasp the grasp key (peg-lock fingertips: form-fit in every direction).",
                 "Move to 25 mm stand-off, aligned with the face normal; switch to Cartesian impedance "
                 "(stiff in Z, soft in X/Y/rotation) so the noses self-centre.",
                 f"Push along -Z until the force spike and drop as the barbs snap (~{calc['total_insert_N']:.0f} N peak), "
                 "then confirm the seat by Z position (feet on the face).",
                 "Open the gripper, retract, and re-image the panel tag to verify the pose."],
        remove=[f"Grasp the handle and pull along +Z (~{calc['total_retain_N']:.0f} N with the 45° return face).",
                "With a 90° return face the panel is permanent (legs must be cut)."],
        arms="1",
        parts_note="4 FDM snap feet, 4 stainless leaf springs, sheet skin, handle, 8 M3 screws plus heat-set inserts.",
        calc=calc,
        calc_text=(f"Per leg, root to barb about {g['L']:.1f} mm, barb deflection {g['y']:.1f} mm. Steel arm "
                   f"{SPRING_W:.0f} × {SPRING_T} mm: {sp['P_steel']:.1f} N at {sp['strain_pct']:.2f} % strain "
                   f"(well inside 301 full-hard spring range). PETG leg (segment R {g['R']}, h {g['h']} mm): "
                   f"{petg.deflect_force_N:.1f} N at {petg.strain_pct:.1f} % strain. Steel carries "
                   f"{100*calc['steel_share']:.0f} % of the leg stiffness, so PETG creep or softening changes "
                   f"retention by only a few percent. Per leg: {calc['insert_force_N']:.1f} N in and "
                   f"{calc['retain_force_N']:.1f} N out. Panel total (8 legs): about {calc['total_insert_N']:.0f} N "
                   f"push and {calc['total_retain_N']:.0f} N pull-off."),
        capture="About ±3 mm (nose tip chamfer). All 4 noses are compliant, which forgives bore-position error.",
        pros=["Few parts: snap, alignment and standoff are one printed foot plus one stamped spring.",
              "Single straight push, the easiest robot primitive; snap detectable from force/torque (F/T) data or joint torques.",
              "Retention set by a steel spring, so it holds its value over time and temperature.",
              "Loads go into the stiff boss/corner nodes, not the slender 5 mm bars."],
        cons=["Insertion force is reacted by the mobile base and the lattice.",
              "Barb faces are still PETG and wear over cycles.",
              "Removal force is about equal to retention force, so pulling can yank a lightly-attached voxel."],
        variants=["90° return face (permanent).",
                  "PA12 (MJF) noses for many cycles.",
                  "Three legs with a three-arm spring for more uniform centring."],
        tests=["Pull-off versus cycles, on a printed boss coupon.",
               "Insertion force versus lateral misalignment (0–3 mm).",
               "Creep: retention after 24 h at 40 °C under the panel's weight (expect < 10 % loss)."],
        ratings=dict(robot_simplicity=5, insertion_force=3, retention=3, removability=3,
                     tolerance=4, parts=4, robustness=3, bar_loading=5),
        revision=("Rev B: a 0.3 mm stainless leaf spring in each nose's split now carries the barb preload "
                  "(about 80 % of leg stiffness), so PETG creep no longer erodes retention."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C1", "C1 · Bore snap pins", parts, info=info,
                   section=("X", BORES[0], 34.0), grasp=grasp, sweep_state=None)
