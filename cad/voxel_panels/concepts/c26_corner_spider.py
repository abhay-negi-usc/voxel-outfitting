"""C26 - Corner-centred panel: one twist swings four arms under the diamond bars of four voxels.

The panel is registered on a 4-voxel corner, where the lattice leaves a large open window (no
material within ~105 mm of the corner point) bounded by four diamond bars, one from each voxel.
A C5-style spider hangs in that window with its arms along the two seams (where the window is
deepest); a -21 deg wrist twist swings every arm tip under a different voxel's diamond bar, close
to that bar's node, and acetal wedge pads draw the panel onto its feet. Four corner wedges centre
the panel on the bars; the feet sit on the seam regions next to the boss pairs."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, extrude

from ..common import C_COTS, C_FDM, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, STANDOFF, Z_SHEET_TOP, grasp_handle, handle_center_z
from ..snapfit import frame_bar_capacity
from ..voxel import CORNER_BAR_IN, CORNER_BAR_OUT
from . import c5_twist_lock as c5
from ._joins import skin_parts

TWIST = -21.0
R_TIP, W_ROOT, W_TIP = 119.5, 16.0, 9.0
Z_ARM_TOP, ARM_T = -5.8, 3.0
R_FOOT = 135.0
R_WEDGE = 97.0
# rev B: wedge contact faces sit 0.2 mm off the bar edges (|x|+|y| = CORNER_BAR_OUT); datum pair rigid + crowned,
# the other diagonal pair spring-loaded ±1 mm
R_FACE = CORNER_BAR_OUT / math.sqrt(2) - 0.2
DATUM_K, SPRUNG_K = (0, 2), (1, 3)


def spider(theta: float):
    hub = Pos(0, 0, Z_ARM_TOP - ARM_T / 2) * Cylinder(28.0, ARM_T)
    arm2d = Polygon((20, -W_ROOT / 2), (R_TIP, -W_TIP / 2), (R_TIP, W_TIP / 2), (20, W_ROOT / 2), align=None)
    arm = Pos(0, 0, Z_ARM_TOP - ARM_T) * extrude(arm2d, ARM_T)
    sp, pads = hub, None
    for k in range(4):
        sp = sp + Rot(0, 0, theta + 90 * k) * arm
        pad = Rot(0, 0, theta + 90 * k) * Pos(R_TIP - 5.5, 0, Z_ARM_TOP + 0.4) * Box(9.0, W_TIP, 0.8)
        pads = pad if pads is None else pads + pad
    return sp - Cylinder(6.0, 40), pads


def mech(theta: float) -> list[Part]:
    sp, pads = spider(theta)
    z_h0 = Z_SHEET_TOP + c5.WASHER_T
    return [Part("Corner spider (waterjet 3 mm)", sp, "Al 6061-T6", "machined", C_MACH, explode=-30),
            Part("Wedge pads", pads, "Acetal", "machined", "#e5e5e5", explode=-30, intended_contact=True),
            Part("Shaft Ø12", Pos(0, 0, (Z_ARM_TOP - ARM_T + z_h0 + 4.0) / 2) *
                 Cylinder(6.0, z_h0 + 4.0 - (Z_ARM_TOP - ARM_T)), "Al 6061-T6", "machined", "#9aa0a6", explode=-10),
            Part("Rotating grasp handle", grasp_handle(z0=z_h0, yaw=-theta), "PETG (FDM)", "fdm", C_FDM, explode=60)]


def wedge_local(crown: bool):
    """Centring wedge in its diagonal frame (local +X outward along the diagonal): contact face at R_FACE with a
    45 deg lead-in on the lower outer edge; datum wedges have a crowned (R 40) face so two of them on two
    voxels' parallel bars touch at points, not along fighting flats."""
    r0, r1 = R_FACE - 10.0, R_FACE
    prof = Polygon((r0, 4.0), (r1, 4.0), (r1, -1.0), (r1 - 3.0, -4.0), (r0, -4.0), align=None)
    w = extrude(Plane.XZ * prof, amount=12.0, both=True)
    if crown:
        w = w & Pos(r1 - 40.0, 0, 0) * Cylinder(40.0, 20.0)
    return w


def feet_and_wedges() -> list[Part]:
    feet, wedges, sprung, springs, guides = None, None, None, None, None
    add = lambda acc, sh: sh if acc is None else acc + sh
    for k in range(4):
        a = math.radians(90 * k)
        f = Pos(R_FOOT * math.cos(a), R_FOOT * math.sin(a), STANDOFF / 2) * Cylinder(12.0, STANDOFF)
        feet = add(feet, f)
        R = Rot(0, 0, 45 + 90 * k)
        if k in DATUM_K:                                    # rigid datum pair on one diagonal
            wedges = add(wedges, R * wedge_local(crown=True))
        else:                                               # sprung pair on the other diagonal
            sprung = add(sprung, R * wedge_local(crown=False))
            for sy in (-6.0, 6.0):                          # two Ø5 coil springs, guide -> wedge back face
                springs = add(springs, R * Pos(R_FACE - 12.5, sy, 0.5) * Rot(0, 90, 0) * Cylinder(2.5, 5.0))
            g = R * (Pos(R_FACE - 18.0, 0, 0.0) * Box(6.0, 26.0, 8.0) +            # guide block (spring seat)
                     Pos(R_FACE - 6.0, 0, 3.0) * (Box(22.0, 30.0, 2.0) - Box(22.0, 24.6, 2.0)))  # side rails
            guides = add(guides, g)
    return [Part("Seam feet", feet, "PETG (FDM)", "fdm", C_FDM2),
            Part("Centring wedges", wedges, "PETG (FDM)", "fdm", C_FDM2, explode=-12),
            Part("Sprung centring wedges", sprung, "Acetal", "machined", "#e5e5e5", explode=-12),
            Part("Wedge springs (±1 mm)", springs, "Steel", "cots", C_COTS, explode=-12, rigid=False),
            Part("Wedge guides", guides, "PETG (FDM)", "fdm", C_FDM2, explode=-6)]


def build() -> Concept:
    base = skin_parts(holes=[(0.0, 0.0, 12.4)], handle=False, site="corner") + feet_and_wedges() + c5.static_parts()
    locked, insert = base + mech(TWIST), base + mech(0.0)
    # bar check: tip ~28 mm from the bar's end, span between the boss nodes ~154 mm
    bar = frame_bar_capacity(load_N=38.0, span=154.0, a=28.0)
    info = dict(
        short="Corner-centred spider, four voxels",
        family="Join-registered panel (4-voxel corner): integrated mechanism, wrist-driven",
        tagline="Centre the panel on a 4-voxel corner: one wrist twist swings four arms under four different voxels.",
        principle=(
            "The panel is registered on a corner where four voxels meet. The lattice leaves a large open window there: "
            f"nothing within ~{CORNER_BAR_OUT / math.sqrt(2):.0f} mm of the corner point, bounded by four diamond bars, one "
            "from each voxel. A C5-style waterjet spider hangs in that window on a shaft to the rotating handle. Its arms "
            "start along the two seams, where the window is deepest, and a "
            f"{abs(TWIST):.0f}° wrist twist swings each tip under a different voxel's diamond bar, ~28 mm from that bar's "
            "node. Acetal wedge pads draw the panel onto four feet that sit on the seam regions next to the boss pairs. "
            "Locating is exact-constraint across the four voxels: two rigid datum wedges on one diagonal, with crowned "
            "faces 0.2 mm off their bars, fix the panel along that diagonal; the two wedges on the other diagonal are "
            "acetal sliders on steel springs (±1 mm), so they centre the panel between their two voxels without "
            "fighting voxel-to-voxel error. One twist locks the panel to four voxels and ties the corner "
            "of the lattice together."),
        actuation="Push to seat (wave-spring preload), rotate A7 −21°. Remove: rotate back, lift (0 N on the voxel).",
        install=["Grasp the rotating handle (arms along the seams, detent).",
                 "Approach the corner; the datum wedges locate one diagonal, the sprung wedges centre the other.",
                 "Seat (< 20 N).",
                 "Rotate A7 −21°: each arm swings under a different voxel's bar; torque rise + detent = locked.",
                 "Release and retract."],
        remove=["Grasp, rotate +21° back to the seams, lift straight off (~0 N)."],
        arms="1",
        parts_note="Waterjet spider + wedge pads, shaft, bearing housing, bushing, wave spring, washer, detent, rotating handle, 4 seam feet, 2 datum wedges, 2 sprung wedges + springs + guides, skin.",
        calc=dict(rotation_deg=abs(TWIST), seat_N=20.0, retain_N=150.0, bar=bar),
        calc_text=(f"Insertion ≈ wave-spring preload (~20 N). Twist torque ≈ 0.3 N·m. Retention is set by the four diamond "
                   f"bars (one per voxel): at 38 N per arm the bar stress is {bar['sigma_MPa']:.0f} MPa "
                   f"({100 * bar['util']:.0f} % of 30 MPa), so roughly 150 N before frame damage, like C5, but shared "
                   "across four voxels instead of one. Locating: the two sprung wedges push ~5 N each over ±1 mm, so a voxel "
                   "1 mm out of place shifts the panel by nothing along the datum diagonal and adds only a few newtons."),
        capture="About ±3 mm (the wedges' 45° lead-ins against the bars), then ±0.2 mm along the datum diagonal; the sprung pair absorbs ±1 mm voxel error.",
        pros=["One twist locks the panel to four voxels: the cladding also ties each lattice corner together.",
              "Uses the one large open space in the lattice (the corner window), so the arms are long and simple.",
              "Zero insertion and removal force; reversible by the same motion."],
        cons=["Retention limited by slender diamond bars (~150 N), as C5.",
              "No boss under the panel: locating relies on wedges against PLA bars of four voxels (datum pair on two of them).",
              "Wall layout offset by half a pitch in both directions: partial panels at every wall edge."],
        variants=["Arms with T-heads reaching under both bars next to each boss pair (8 contacts).",
                  "Spring-loaded spider that fires on seating (C12-style)."],
        tests=["Window-entry margin on a printed 2 × 2 voxel block.", "Pull-out versus voxel-to-voxel misalignment.",
               "Seating force with one voxel offset ±1 mm (sprung wedges)."],
        revision=("Rev B: four rigid PETG centring wedges on four voxels became two crowned datum wedges on one diagonal "
                  "plus two spring-loaded (±1 mm) acetal wedges, so voxel-to-voxel error no longer over-constrains the "
                  "panel (F4)."),
        ratings=dict(robot_simplicity=4, insertion_force=5, retention=3, removability=5,
                     tolerance=3, parts=3, robustness=4, bar_loading=2),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(Z_SHEET_TOP + c5.WASHER_T)), yaw=-TWIST)]
    # section along the -111 deg arm (scene rotated +111 deg so that arm lies on +X)
    return Concept("C26", "C26 · Corner-centred spider (four voxels)", locked, states={"insert": insert}, info=info,
                   section=("Y", (R_TIP - 14.0, 0.0), 34.0, 90.0 - TWIST), grasp=grasp, sweep_state="insert",
                   site="corner")
