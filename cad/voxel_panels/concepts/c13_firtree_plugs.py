"""C13 - Printed TPU fir-tree plugs in the boss bores (push in, pull out).

Each foot carries an elastomer plug with three swept-back ribs. The two upper ribs are a
light interference fit in the Ø20 bore (friction); the bottom rib flares to Ø23 behind the
boss end (soft form fit). The ribs fold up as they pass the bore and spring back below it.

Rev B: a stainless spring core (centre pin + two stamped conical star springs, Starlock-style)
is moulded inside each plug, one star in each upper rib. The steel fingers carry the rib's
interference preload, so TPU relaxation no longer drains the friction (F7); TPU only forms the
rib skin."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import (C_FDM2, Concept, HANDLE_JAW, Part, at_bore, common_parts, foot, handle_center_z,
                      revolve_profile)
from ..voxel import BORES

RIBS = [(-5.0, 3.0, 10.6), (-9.0, 3.0, 10.6), (-14.0, 2.6, 11.6)]   # (root z, rise, tip radius)
STEM_R, RIB_T = 4.5, 1.2
PIN_R = 1.5                     # stainless centre pin
STAR_T = 0.4                    # star spring modelled thickness (real 0.15 mm 301 stainless)
STAR_T_REAL = 0.15
N_FINGERS = 6
E_STEEL = 193000.0


def plug_profile():
    pts = [(0, 4.0), (STEM_R, 4.0)]
    for z0, rise, r in RIBS:
        pts += [(STEM_R, z0 + RIB_T), (r, z0 + RIB_T + rise), (r, z0 + rise), (STEM_R, z0)]
    pts += [(STEM_R, -17.0), (2.5, -19.5), (0, -19.5)]
    return pts


def star_spring(z0: float, rise: float, r_tip: float):
    """Conical star spring lying along the mid-plane of a swept-back rib (root z0 at the stem,
    tip radius r_tip). Fingers reach to 0.2 mm beyond the bore wall (the TPU skin over them is the
    friction surface)."""
    r_out = 10.2
    zm = lambda r: z0 + RIB_T / 2 + rise * (r - STEM_R) / (r_tip - STEM_R)
    prof = [(PIN_R, zm(PIN_R) - STAR_T / 2), (r_out, zm(r_out) - STAR_T / 2),
            (r_out, zm(r_out) + STAR_T / 2), (PIN_R, zm(PIN_R) + STAR_T / 2)]
    star = revolve_profile(prof)
    for i in range(N_FINGERS):                                  # radial slots between the fingers
        slot = Rot(0, 0, i * 360 / N_FINGERS) * Pos((r_out + 6.0) / 2 + 0.5, 0, zm(8)) * Box(r_out - 5.0, 1.6, 8)
        star = star - slot
    return star


def spring_core():
    pin = Pos(0, 0, (3.0 + -16.5) / 2) * Cylinder(PIN_R, 3.0 + 16.5)
    core = pin
    for z0, rise, r in RIBS[:2]:
        core = core + star_spring(z0, rise, r)
    return core


def finger_calc() -> dict:
    """One star finger as a cantilever from the stem (r 4.5) to the bore contact (r 10), along its swept-back
    slope: 0.6 mm interference."""
    z0, rise, r_tip = RIBS[0]
    L, y = (10.0 - STEM_R) * math.hypot(1.0, rise / (r_tip - STEM_R)), 0.6
    w = 2 * math.pi * 7.0 / N_FINGERS - 1.6                     # finger width at mid-length
    I = w * STAR_T_REAL ** 3 / 12
    P = 3 * E_STEEL * I * y / L ** 3
    eps = 3 * y * (STAR_T_REAL / 2) / L ** 2
    return dict(finger_L=L, finger_w=round(w, 1), finger_N=P, finger_strain_pct=100 * eps,
                radial_per_plug_N=P * N_FINGERS * 2)


def build() -> Concept:
    core = spring_core()
    plug = revolve_profile(plug_profile()) - core
    parts = common_parts(feet=False)
    for k in range(4):
        parts.append(Part(f"Standoff foot {k+1}", foot(k) - at_bore(Pos(0, 0, 2) * Cylinder(STEM_R + 0.1, 6), k),
                          "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"Fir-tree plug {k+1}", at_bore(plug, k), "TPU 95A (printed)", "fdm", "#3d4f5c",
                          explode=-15, rigid=False, intended_contact=True))
        parts.append(Part(f"Spring core {k+1}", at_bore(core, k), "Stainless", "cots", "#aab4bf",
                          explode=-30, rigid=False, intended_contact=True))
    fc = finger_calc()
    info = dict(
        short="TPU fir-tree plugs",
        family="Elastomer push-in plugs with steel spring core (friction + soft form fit)",
        tagline="Push four steel-cored rubbery plugs into the bores: ribs fold through and flare behind the boss.",
        principle=(
            "Each standoff foot holds a plug with three swept-back ribs, like the fir-tree clips used on car "
            "trim but sized for the Ø20 bores. Inside each plug is a stainless spring core: a Ø3 centre pin "
            "carrying two stamped conical star springs (Starlock-style, six fingers each), one moulded into "
            "each upper rib. The TPU 95A is printed or cast over the core and forms the rib skin. The two upper "
            "ribs (Ø21.2) are a light interference fit in the bore: the steel fingers bend and set the contact "
            "pressure, the TPU skin gives friction and conforms to the printed bore. The bottom rib (Ø23, TPU "
            "only) folds up to pass the bore and springs back out behind the boss end, where it is unstrained "
            "and so does not relax. Pulling out is harder than pushing in because the ribs point backward."),
        actuation="Linear push in, linear pull out (one arm).",
        install=["Locate the face and grasp the handle.",
                 "Approach under impedance control; the bullet tips and soft ribs self-centre in the bores.",
                 "Push about 60–80 N until the feet seat (soft, progressive force; no sharp click).",
                 "Release and verify."],
        remove=["Pull straight off (~100–150 N; the ribs fold down and drag out). Plugs are reusable; the TPU skin is the wear part."],
        arms="1",
        parts_note="4 TPU plugs over 4 stainless spring cores (pin + 2 star springs), 4 FDM feet, sheet, handle.",
        calc=dict(total_insert_N=70.0, total_retain_N=120.0, **fc),
        calc_text=(f"Star finger: 0.15 mm 301 stainless, about {fc['finger_w']:.0f} mm wide, {fc['finger_L']:.1f} mm from stem "
                   f"to bore, bent 0.6 mm by the interference: {fc['finger_N']:.1f} N per finger at "
                   f"{fc['finger_strain_pct']:.2f} % strain, so about {fc['radial_per_plug_N']:.0f} N of radial "
                   "contact force per plug from steel that does not relax. With the TPU skin (μ ≈ 0.5) and the bottom "
                   "rib behind the boss: roughly 15–20 N per plug to push in and 25–40 N to pull out, so about "
                   "60–80 N in and 100–150 N out for the panel. Tune with finger gauge and rib durometer."),
        capture="About ±4 mm (bullet tip + compliant ribs); the soft ribs also take up bore-position scatter.",
        pros=["Still very simple: four moulded plugs, no mechanism to operate.",
              "Very tolerant of bore size, position and roundness errors.",
              "Interference preload is carried by steel springs, so retention holds over time and temperature.",
              "Pull-out is stronger than push-in (swept-back ribs)."],
        cons=["Overmoulded steel core: a two-material part instead of a single print.",
              "Push-in force goes through the mobile base.",
              "Friction varies with print quality and dust; TPU skin wears over cycles."],
        variants=["Off-the-shelf moulded rubber tree plugs with a metal insert.",
                  "Single big rib per plug with a steel star for a firmer click.",
                  "Bare steel star springs with a thin TPU sleeve (replaceable skin)."],
        tests=["Push/pull force versus finger gauge and rib durometer.",
               "Retention after 24 h and 7 days at 40 °C (target ≥ 90 %).",
               "Skin wear over 50 cycles."],
        ratings=dict(robot_simplicity=5, insertion_force=3, retention=3, removability=4,
                     tolerance=5, parts=4, robustness=4, bar_loading=5),
        revision=("Rev B: a stainless spring core (pin + star springs in the upper ribs) now carries the "
                  "interference preload, so TPU relaxation no longer drains retention; TPU only forms the rib skin."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C13", "C13 · TPU fir-tree plugs", parts, info=info, section=("X", BORES[0], 30.0), grasp=grasp)
