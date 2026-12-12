"""C12 - Self-latching spring bayonet: push to lock (stored energy), twist to release.

C5's spider, but wound by a torsion spring and held at the insertion angle by a catch. When the
panel seats, a trigger pin touches the corner strut and trips the catch; the spring snaps the
arms 15 deg under the diamond bars. The carry handle is fixed. A small reset knob on the spider
shaft, above the handle, re-cocks the spring for removal.

Rev B: uses C5's rev B spider (delta tips swinging -13 deg under the corner struts beside the boss
node instead of out along the diamond bars), so the voxel bars are no longer the weak link (F9)."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot

from ..common import (C_COTS, C_FDM, C_MACH, Concept, HANDLE_JAW, HANDLE_TOTAL_H, Part, Z_SHEET_TOP,
                      common_parts, grasp_handle, handle_center_z)
from ..snapfit import frame_bar_capacity
from ._shared import capture_range, locating_feet
from .c5_twist_lock import (ARM_T, DTHETA_B, THETA_INS, WASHER_T, Z_ARM_TOP, contact_point, spider_b,
                            static_parts)

TRIG_XY = (0.0, -118.0)
TRIG_STROKE = 2.0


def rotor_parts(theta: float) -> list[Part]:
    sp, pads = spider_b(theta)
    z_top = Z_SHEET_TOP + WASHER_T + HANDLE_TOTAL_H
    shaft = Pos(0, 0, (Z_ARM_TOP - ARM_T + z_top + 2) / 2) * Cylinder(6.0, z_top + 2 - (Z_ARM_TOP - ARM_T))
    knob = grasp_handle(z0=z_top + 2.0)                                     # reset key (standard grasp key)
    knob = Rot(0, 0, theta - THETA_INS) * knob
    return [Part("Twist spider (waterjet 3 mm)", sp, "Al 6061-T6", "machined", C_MACH, explode=-30),
            Part("Wedge pads", pads, "Acetal", "machined", "#e5e5e5", explode=-30, intended_contact=True),
            Part("Shaft Ø12", shaft, "Al 6061-T6", "machined", "#9aa0a6", explode=-10),
            Part("Reset knob", knob, "PA12 (MJF)", "fdm", "#e07b39", explode=110)]


def trigger_parts(fired: bool) -> list[Part]:
    x, y = TRIG_XY
    dz = TRIG_STROKE if fired else 0.0
    pin = Pos(x, y, (-TRIG_STROKE + 8) / 2 + dz) * Cylinder(2.0, 8 + TRIG_STROKE)
    rocker = Pos(x, y + 9, 2.0) * Box(8, 14, 3)
    link = Pos(x, (y + 16 - 30) / 2, 2.0) * Box(4, abs(y + 16 + 30), 2)
    pawl = Pos(x + 2, -30, -3.5 + (1.5 if fired else 0)) * Box(5, 6, 6)
    return [Part("Trigger pin", pin, "Steel", "cots", "#c0392b", explode=-15, rigid=False),
            Part("Catch link + pawl", rocker + link + pawl, "Steel", "machined", "#7f8c8d", explode=-15)]


def build() -> Concept:
    base = common_parts(feet=False, handle=False, extra_holes=[(0, 0, 12.4), (TRIG_XY[0], TRIG_XY[1], 4.6)])
    feet = locating_feet(length=18.0)
    feet = [p if not p.name.endswith("4") else
            Part(p.name, p.shape - Pos(*TRIG_XY, 2) * Cylinder(2.3, 10), p.material, p.kind, p.color)
            for p in feet]
    handle = Part("Fixed grasp handle (bored)", grasp_handle(z0=Z_SHEET_TOP + WASHER_T) -
                  Cylinder(6.6, 200), "PETG (FDM)", "fdm", C_FDM, explode=60)
    statics = [p for p in static_parts() if not p.name.startswith("Wave spring")]
    tors = Pos(0, 0, (Z_ARM_TOP + -1.5) / 2) * (Cylinder(16.0, -1.5 - Z_ARM_TOP) - Cylinder(11.0, 20))
    statics.append(Part("Torsion spring (wound)", tors, "Steel", "cots", C_COTS, explode=-25))
    locked = base + feet + statics + [handle] + rotor_parts(THETA_INS + DTHETA_B) + trigger_parts(True)
    insert = base + feet + statics + [handle] + rotor_parts(THETA_INS) + trigger_parts(False)
    cx, cy = contact_point()
    bar = frame_bar_capacity(load_N=38.0, span=32.5, a=5.0)
    bar_a = frame_bar_capacity(load_N=38.0, span=111.7, a=31.6)
    dth = abs(DTHETA_B)
    info = dict(
        short="Self-latching bayonet",
        family="Integrated mechanism (stored energy, self-latching)",
        tagline="Push to lock: seating trips a wound spring that swings the bayonet arms under the corner struts.",
        principle=(
            "This is C5's laser-cut spider, but driven by a torsion spring instead of the wrist. Before "
            "install the spring is wound and a catch holds the arms at the insertion angle, with each "
            "delta-shaped tip sitting in the widest corner of the face window. When the panel seats, a "
            "trigger pin near one foot lands on the corner strut and pushes up 2 mm. That lifts the pawl, "
            f"and the spring snaps the arms {dth:.0f}° towards the corner struts: each tip apex ends 3.5 mm "
            "under a strut, about 5 mm from where it joins the boss, and the wedge pads take the clamp load "
            "there, at the stiffest node of the face rather than on the slender diamond bars. The carry "
            f"handle is fixed. To remove the panel, the gripper turns a small reset knob on the shaft back "
            f"{dth:.0f}°, which re-winds the spring until the catch re-engages, and then lifts the panel."),
        actuation=f"Install: push only. Remove: twist the reset knob +{dth:.0f}°, then lift.",
        install=["Grasp the fixed handle (spring pre-wound at the depot, or by the previous removal).",
                 "Approach; 18 mm pilot noses locate the panel before the arms reach the frame.",
                 "Seat the panel (~20 N): the trigger trips and the arms snap under the struts (audible, and visible as a torque spike).",
                 "Release and retract."],
        remove=[f"Grasp the reset knob (above the handle), turn +{dth:.0f}° until the catch clicks, then grasp the handle and lift."],
        arms="1",
        parts_note="C5 rev B spider (delta tips), shaft, housing and bushing, plus a torsion spring, trigger pin, catch link and pawl, fixed bored handle, reset knob.",
        calc=dict(seat_N=20.0, rotation_deg=DTHETA_B, contact_xy=(round(cx, 1), round(cy, 1)), bar=bar,
                  bar_rev_a=bar_a),
        calc_text=("Rough sizing: seating force about 20 N (trigger spring plus pad preload). A torsion "
                   f"spring of ~0.5 N·m over {dth:.0f}° is enough to swing the arms. Retention is the same as C5, "
                   "roughly 150 N, now limited by the spider arms: at 38 N per arm the corner strut sees "
                   f"{bar['sigma_MPa']:.0f} MPa ({100*bar['util']:.0f} % of 30 MPa), against "
                   f"{bar_a['sigma_MPa']:.0f} MPa ({100*bar_a['util']:.0f} %) on the diamond bars before."),
        capture=f"About ±{capture_range(18.0):.1f} mm (pilot noses), then 1.5–2 mm tip-to-window margin, as for C5.",
        pros=["Install is a single push, with no twist, no second motion and no second arm.",
              "Removal is still clean and controlled.",
              "Clear audible and torque signature when it fires.",
              "Clamp load goes into the boss nodes, not the mid-span bars."],
        cons=["Most complex mechanism: trigger, catch, wound spring.",
              "Can fire by accident if the trigger is knocked in transport, which needs a guard or transport lock.",
              "Same shallow (~3.5 mm) strut engagement and window margin as C5."],
        variants=["Trigger on the boss end instead of the strut.",
                  "Gravity-independent latch that re-arms when lifted off."],
        tests=["Trigger reliability across ±2 mm seat error.", "Accidental-trigger drop test.",
               "Pull-out to failure with the tips under the struts."],
        ratings=dict(robot_simplicity=5, insertion_force=5, retention=4, removability=5,
                     tolerance=3, parts=2, robustness=3, bar_loading=4),
        revision=("Rev B: shares C5's delta-tip spider, which the spring now swings under the corner struts "
                  "next to the boss nodes instead of 32 mm out on the diamond bars, cutting voxel bar stress about 4×."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(Z_SHEET_TOP + WASHER_T)), yaw=0)]
    return Concept("C12", "C12 · Self-latching bayonet", locked, states={"insert": insert}, info=info,
                   section=("Y", (117.0, round(cy, 1)), 16.0), grasp=grasp, sweep_state="insert")
