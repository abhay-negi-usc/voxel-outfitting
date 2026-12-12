"""C5 - Integrated twist-lock bayonet, driven by a single wrist rotation.

A laser-cut aluminium spider (4 arms) hangs below the panel on a shaft that runs through a
bushing in the sheet to the rotating grasp key. The arms drop through the face window at the
angle where the window is widest (where the corner strut meets the diamond bar). Rotating
the handle by +15 deg with joint A7 swings the arm tips under the diamond bars next to the
nodes. Wedge pads on the arms draw the panel down against a wave-spring preload."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Polygon, Pos, Rot, extrude

from ..common import (C_COTS, C_FDM, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_BOT,
                      Z_SHEET_TOP, common_parts, grasp_handle, handle_center_z)
from ..snapfit import frame_bar_capacity
from ..voxel import BORES, BOSS_OD, DIAMOND_IN, STRUT_IN, STRUT_OUT
from ._shared import capture_range, locating_feet

THETA_INS = math.degrees(math.atan((DIAMOND_IN - STRUT_IN) / STRUT_IN))   # ~17.5 deg
DTHETA = 15.0
R_TIP, W_ROOT, W_TIP = 117.0, 16.0, 9.0
Z_ARM_TOP = -5.8
ARM_T = 3.0
WASHER_T = 1.0

# ---- rev B: delta tips that swing under the corner struts ------------------------------
DTHETA_B = -13.0                  # wrist turn to lock (negative: towards the corner strut)
CLR_STRUT, CLR_BAR = 1.5, 2.0     # tip-to-window clearance at the insertion angle
LEAD_EDGE = 8.0                   # length of the tip edge running along the diamond bar
PAD_R0 = 108.0                    # wedge pad covers the tip beyond this radius


def _rot2(p, deg):
    a = math.radians(deg)
    return (p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a))


def delta_arm_pts() -> list[tuple[float, float]]:
    """Arm outline in the arm's local frame (+X radial). At the insertion angle the tip is a
    blunt wedge that fills the window corner (strut edge and diamond-bar edge, offset by the
    clearances); its apex is the point that ends up under the corner strut."""
    xa = STRUT_IN - CLR_STRUT
    apex = (xa, DIAMOND_IN - CLR_BAR * math.sqrt(2) - xa)                      # global, at THETA_INS
    e = (apex[0] - LEAD_EDGE / math.sqrt(2), apex[1] + LEAD_EDGE / math.sqrt(2))
    # trailing (strut-side) edge: rev A side line from (20,-W_ROOT/2) towards (R_TIP,-W_TIP/2)
    p0, p1 = (20.0, -W_ROOT / 2), (R_TIP, -W_TIP / 2)
    g0, g1 = _rot2(p0, THETA_INS), _rot2(p1, THETA_INS)
    t = (xa - g0[0]) / (g1[0] - g0[0])
    t1 = (g0[0] + t * (g1[0] - g0[0]), g0[1] + t * (g1[1] - g0[1]))
    loc = lambda g: _rot2(g, -THETA_INS)
    return [(20.0, -W_ROOT / 2), loc(t1), loc(apex), loc(e), (20.0, W_ROOT / 2)]


def spider_b(theta0: float):
    """Rev B spider: same hub, shaft and 3 mm plate, delta tips; pads on the tips."""
    hub = Pos(0, 0, Z_ARM_TOP - ARM_T / 2) * Cylinder(28.0, ARM_T)
    pts = delta_arm_pts()
    arm = Pos(0, 0, Z_ARM_TOP - ARM_T) * extrude(Polygon(*pts, align=None), ARM_T)
    pad_cut = Pos(0, 0, Z_ARM_TOP + 0.4) * Cylinder(PAD_R0, 2.0)
    pad = Pos(0, 0, Z_ARM_TOP) * extrude(Polygon(*pts, align=None), 0.8)      # 0.8 mm acetal, top at Z = -5
    pad = pad - pad_cut
    sp, pads = hub, None
    for k in range(4):
        sp = sp + Rot(0, 0, theta0 + 90 * k) * arm
        pk = Rot(0, 0, theta0 + 90 * k) * pad
        pads = pk if pads is None else pads + pk
    sp = sp - Cylinder(6.0, 40)
    return sp, pads


def contact_point() -> tuple[float, float]:
    """Where the tip apex sits when locked (quadrant 1, under the +X corner strut)."""
    return _rot2(delta_arm_pts()[2], THETA_INS + DTHETA_B)


def spider(theta0: float):
    hub = Pos(0, 0, Z_ARM_TOP - ARM_T / 2) * Cylinder(28.0, ARM_T)
    arm2d = Polygon((20, -W_ROOT / 2), (R_TIP, -W_TIP / 2), (R_TIP, W_TIP / 2), (20, W_ROOT / 2),
                    align=None)
    arm = Pos(0, 0, Z_ARM_TOP - ARM_T) * extrude(arm2d, ARM_T)
    sp = hub
    pads = None
    for k in range(4):
        sp = sp + Rot(0, 0, theta0 + 90 * k) * arm
        pad = Rot(0, 0, theta0 + 90 * k) * Pos(112.0, 0, Z_ARM_TOP + 0.4) * Box(10.0, W_TIP, 0.8)
        pads = pad if pads is None else pads + pad
    sp = sp - Cylinder(6.0, 40)                                  # shaft bore (keyed in reality)
    return sp, pads


def mech_parts(theta0: float, yaw: float) -> list[Part]:
    sp, pads = spider_b(theta0)
    z_h0 = Z_SHEET_TOP + WASHER_T
    out = [
        Part("Twist spider (waterjet 3 mm)", sp, "Al 6061-T6", "machined", C_MACH, explode=-30),
        Part("Wedge pads", pads, "Acetal", "machined", "#e5e5e5", explode=-30,
             intended_contact=True),
        Part("Shaft Ø12", Pos(0, 0, (Z_ARM_TOP - ARM_T + z_h0 + 4.0) / 2) *
             Cylinder(6.0, z_h0 + 4.0 - (Z_ARM_TOP - ARM_T)), "Al 6061-T6", "machined", "#9aa0a6",
             explode=-10),
        Part("Rotating grasp handle", grasp_handle(z0=z_h0, yaw=yaw), "PETG (FDM)", "fdm", C_FDM,
             explode=60),
    ]
    return out


def static_parts() -> list[Part]:
    hous = Pos(0, 0, (-1.5 + Z_SHEET_BOT) / 2) * Cylinder(22.0, Z_SHEET_BOT + 1.5)
    hous = hous - Cylinder(8.0, 40)
    bush = Pos(0, 0, (-1.5 + Z_SHEET_BOT) / 2) * (Cylinder(8.0, Z_SHEET_BOT + 1.5) - Cylinder(6.1, 40))
    wave = Pos(0, 0, (Z_ARM_TOP + -1.5) / 2) * (Cylinder(17.0, -1.5 - Z_ARM_TOP) - Cylinder(11.0, 20))
    washer = Pos(0, 0, Z_SHEET_TOP + WASHER_T / 2) * (Cylinder(14.0, WASHER_T) - Cylinder(6.2, 5))
    det = Pos(0, 19.0, (Z_ARM_TOP - 1.5) / 2) * Cylinder(2.5, -1.5 - Z_ARM_TOP)
    return [
        Part("Bearing housing", hous, "PETG (FDM)", "fdm", C_FDM2, explode=-20),
        Part("Flanged bronze bushing", bush, "Bronze", "cots", "#b08d57", explode=-20),
        Part("Wave spring (preload)", wave, "Steel", "cots", C_COTS, explode=-25),
        Part("Thrust washer", washer, "Acetal", "cots", "#e5e5e5", explode=50),
        Part("M5 ball plunger (angle detent)", det, "Stainless", "cots", C_COTS, explode=-20),
    ]


def build() -> Concept:
    base = common_parts(feet=False, handle=False, extra_holes=[(0, 0, 12.4)])
    feet = locating_feet(length=18.0)
    locked = base + feet + static_parts() + mech_parts(THETA_INS + DTHETA_B, DTHETA_B)
    insert = base + feet + static_parts() + mech_parts(THETA_INS, 0.0)
    # strut check: tip contact centroid ~4.5 mm beyond the strut-to-boss junction (|y| <= 4), on the
    # 32.5 mm strut segment between that junction and the diamond-bar node (rev A: 31.6 mm out on a
    # 111.7 mm diamond bar)
    cx, cy = contact_point()
    bar = frame_bar_capacity(load_N=38.0, span=32.5, a=5.0)
    bar_a = frame_bar_capacity(load_N=38.0, span=111.7, a=31.6)
    info = dict(
        short="Twist-lock bayonet",
        family="Integrated mechanism (active, wrist-driven)",
        tagline=f"Place, then twist the wrist {abs(DTHETA_B):.0f}°: four bayonet arms swing under the corner struts beside the bosses.",
        principle=(
            "The panel carries a one-piece waterjet-cut 6061 spider on a Ø12 shaft. The shaft runs "
            "through a bronze bushing and the sheet to the rotating grasp key, which is both the grasp "
            f"feature and the torque input. At the insertion angle ({THETA_INS:.1f}°) each arm's delta-shaped "
            "tip fills the widest part of the face window, the corner where a corner strut meets a diamond "
            f"bar, with 1.5–2 mm margin. Rotating {abs(DTHETA_B):.0f}° with joint A7 (towards the strut) swings "
            "the tip apex 3.5 mm under the corner strut, about 5 mm from where the strut joins the boss: the "
            "stiffest node of the face, so the slender diamond bars carry no clamp or pull-out load. Acetal "
            "wedge pads on the tips ride up onto the strut undersides and a wave spring sets the clamp "
            "preload. A ball-plunger detent holds the open and locked angles."),
        actuation=f"Push to seat (spring preload only), then rotate the wrist −{abs(DTHETA_B):.0f}° (one arm).",
        install=["Locate the face and grasp the handle; the panel hangs off the shaft and the detent holds the arms at the insertion angle.",
                 "Approach under impedance control; the 18 mm pilot noses engage before the arms "
                 "reach the face plane (the arms are 9 mm deep) and clock the panel.",
                 "Push to seat (< 20 N).",
                 f"Rotate A7 −{abs(DTHETA_B):.0f}° while holding the seat force. The torque rise as the wedges load "
                 "and the detent click confirm the lock.",
                 "Release and verify."],
        remove=[f"Grasp the handle, rotate +{abs(DTHETA_B):.0f}° (detent click), and pull the panel off (≈ 0 N retention)."],
        arms="1",
        parts_note="Waterjet spider with delta tips, shaft, FDM bearing housing, bronze bushing, wave spring, thrust washer, detent, 4 locating feet, sheet, rotating handle.",
        calc=dict(rotation_deg=DTHETA_B, theta_insert_deg=THETA_INS, preload_N=20.0,
                  torque_Nm=0.3 * 20.0 * 0.119, contact_xy=(round(cx, 1), round(cy, 1)),
                  contact_area_mm2=21.0, bar=bar, bar_rev_a=bar_a),
        calc_text=(f"Insertion force ≈ wave-spring preload only (~20 N). Twist torque ≈ μ·F·R = "
                   f"0.3 × 20 N × 0.119 m ≈ {0.3*20*0.119:.2f} N·m, against about 40 N·m available at A7. "
                   "Each tip bears on about 21 mm² of the corner strut underside, centred about 4.5 mm beyond the "
                   "strut-to-boss junction. Treating the 32.5 mm strut segment between that junction and the "
                   f"diamond-bar node as fixed-fixed, 38 N per arm gives {bar['sigma_MPa']:.0f} MPa "
                   f"({100*bar['util']:.0f} % of 30 MPa), against {bar_a['sigma_MPa']:.0f} MPa "
                   f"({100*bar_a['util']:.0f} %) when the arms sat 32 mm out on the diamond bars. Retention stays "
                   "about 150 N, now limited by the 3 mm spider arms (~140 MPa at the root), not by the voxel."),
        capture=f"About ±{capture_range(18.0):.1f} mm (nose chamfer) before the arms enter the window (1.5–2 mm tip-to-window margin after the noses engage).",
        pros=["Single grasp and single wrist rotation: no extra tools or arms.",
              "Near-zero insertion force, ideal for a mobile base and a light lattice.",
              "Positive, reversible lock with a clear torque and detent signature.",
              "Clamp and pull-out loads go into the boss node through a 5 mm strut stub, not into mid-span bars.",
              "Spider and housing are cheap waterjet/FDM parts; the sheet stays flat."],
        cons=["Tip engagement under the strut is only ~3.5 mm deep (the window corner limits the tip radius).",
              "Tip-to-window margin is 1.5–2 mm, so it depends on voxel print accuracy.",
              "The rotating handle needs a keyed shaft and anti-backdrive detent; more design detail to finish."],
        variants=["Eight arms (four more under the far diamond-bar nodes) for twice the bearing area.",
                  "Cam-slider version with radial bolts (more engagement, more parts).",
                  "Torsion spring + catch for self-locking on seat (C12)."],
        tests=["Window-entry margin survey on several printed voxels.",
               "Lock torque and pull-out versus preload.",
               "Strut deflection and pull-out to failure with the tips under the struts."],
        ratings=dict(robot_simplicity=4, insertion_force=5, retention=4, removability=5,
                     tolerance=3, parts=3, robustness=4, bar_loading=4),
        revision=(f"Rev B: delta-shaped arm tips and a −{abs(DTHETA_B):.0f}° twist put the clamp contact under the corner "
                  "struts next to the boss node instead of 32 mm out on the diamond bars, cutting voxel bar stress about 4×."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(Z_SHEET_TOP + WASHER_T)),
                  yaw=DTHETA_B)]
    return Concept("C5", "C5 · Twist-lock bayonet", locked, states={"insert": insert}, info=info,
                   section=("Y", (117.0, round(cy, 1)), 16.0), grasp=grasp, sweep_state="insert")
