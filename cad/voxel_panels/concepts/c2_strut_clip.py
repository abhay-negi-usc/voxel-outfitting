"""C2 - Spring-steel snap clips on the corner struts (push-to-install, separable).

Four formed stainless U-clips, each held in an FDM carrier that passes through a cut-out in
the sheet, straddle the 5x5 mm corner struts (the short struts that close each corner
triangle next to a boss). Clips sit 22 mm from the boss axis, close to the stiff nodes.
Pilot noses in two bores do the locating.

Rev B: the jaws are 0.3 mm 301 stainless (one formed U-clip per site, riveted into the FDM
carrier) instead of 1.4 mm PETG, so the snap preload cannot creep and a jaw cannot break
along a print layer (failure modes F7 and F9)."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Plane, Polygon, Pos, Shape, extrude

from ..common import (C_COTS, C_FDM, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, common_parts,
                      handle_center_z, rot_k)
from ..snapfit import frame_bar_capacity, wedge_factor
from ..voxel import STRUT_IN, STRUT_OUT
from ._shared import capture_range, locating_feet

MATERIAL = "Stainless"           # spring clip (301 full hard); the carrier is PETG (FDM)
YC = 22.0          # clip centre along the strut (boss axis at y = 0, strut node at y = 36.5)
T_JAW, W_JAW = 0.6, 9.0          # modelled jaw thickness (real strip 0.3 mm), jaw width
T_REAL = 0.3
E_STEEL = 193000.0
C_SPRING = "#5b6b7a"
CLEAR, OVERLAP = 0.2, 0.6
Z_ROOT, Z_NECK0 = 5.0, 2.0
LEAD, RETURN = 30.0, 45.0
XC = (STRUT_IN + STRUT_OUT) / 2


def _jaw(x_f: float, s: int) -> Shape:
    y_lip = CLEAR + OVERLAP
    zc = -5.0 - 0.3
    z1 = zc - y_lip / math.tan(math.radians(RETURN))
    z2 = z1 - 0.5
    z3 = z2 - (y_lip + 0.3) / math.tan(math.radians(LEAD))
    pts = [(x_f - s * T_JAW, Z_ROOT), (x_f, Z_ROOT), (x_f, zc), (x_f + s * y_lip, z1),
           (x_f + s * y_lip, z2), (x_f - s * 0.3, z3), (x_f - s * T_JAW, z3)]
    return extrude(Plane.XZ * Polygon(*pts, align=None), amount=W_JAW / 2, both=True)


def clip_local() -> tuple[Shape, Shape, Shape, list[Shape], list[Shape], tuple]:
    """Returns (stainless U-clip, FDM carrier, rivet, screws, nuts, sheet cut-out)."""
    xi, xo = STRUT_IN - CLEAR, STRUT_OUT + CLEAR
    jaws = _jaw(xi, +1) + _jaw(xo, -1)
    z_b = Z_ROOT + 0.6                                            # bight top (clamped under the carrier roof)
    bight = Pos((xi - T_JAW + xo + T_JAW) / 2, 0, (Z_ROOT + z_b) / 2) * Box(xo - xi + 2 * T_JAW, W_JAW, z_b - Z_ROOT)
    clip = jaws + bight
    n0, n1 = xi - 4.0, xo + 4.0                                   # carrier neck (walls outboard of the jaws)
    neck = Pos((n0 + n1) / 2, 0, (Z_NECK0 + Z_SHEET_TOP) / 2) * Box(n1 - n0, W_JAW + 2.0,
                                                                     Z_SHEET_TOP - Z_NECK0)
    p0, p1 = xi - T_JAW - 1.0, xo + T_JAW + 1.0                   # pocket: jaws flex freely inside it
    pocket = Pos((p0 + p1) / 2, 0, (Z_NECK0 - 1 + z_b) / 2) * Box(p1 - p0, W_JAW + 0.4, z_b - Z_NECK0 + 1)
    neck = neck - pocket
    flange = Pos(XC, 0, Z_SHEET_TOP + 1.0) * Box(20, 12, 2.0)
    hx = (XC - 8.5, XC + 8.5)
    for x in hx:
        flange = flange - Pos(x, 0, Z_SHEET_TOP + 1) * Cylinder(1.7, 4)
    rivet = Pos(XC, 0, (Z_ROOT + Z_SHEET_TOP + 2.6) / 2) * Cylinder(1.0, Z_SHEET_TOP + 2.6 - Z_ROOT)
    rivet = rivet + Pos(XC, 0, Z_SHEET_TOP + 2.3) * Cylinder(1.8, 0.6)
    carrier = neck + flange - Pos(XC, 0, Z_SHEET_TOP) * Cylinder(1.05, 10)
    clip = clip - Pos(XC, 0, Z_ROOT) * Cylinder(1.05, 3)
    place = lambda sh: Pos(0, YC, 0) * sh
    screws = [Pos(x, YC, Z_SHEET_TOP + 2.0 + 0.8) * Cylinder(2.85, 1.65) for x in hx]
    nuts = [Pos(x, YC, Z_SHEET_TOP - 2.0 - 0.75) * Cylinder(2.6, 1.5) for x in hx]
    cutout = ((n0 + n1) / 2, YC, (n1 - n0) + 0.4, W_JAW + 2.4, 0.0)
    return place(clip), place(carrier), place(rivet), screws, nuts, cutout


def build() -> Concept:
    clip, carrier, rivet, screws, nuts, (cx, cy, cw, ch, _) = clip_local()
    rects, holes = [], []
    for k in range(4):
        c, s = math.cos(math.pi / 2 * k), math.sin(math.pi / 2 * k)
        rects.append((cx * c - cy * s, cx * s + cy * c, cw, ch, 90 * k))
        for x in (XC - 8.5, XC + 8.5):
            holes.append((x * c - YC * s, x * s + YC * c, 3.4))
    parts = common_parts(feet=False, extra_holes=holes, rects=rects)
    parts += locating_feet(length=14.0)
    for k in range(4):
        parts.append(Part(f"Strut clip {k+1}", rot_k(clip, k), MATERIAL, "cots", C_SPRING,
                          explode=25, rigid=False))
        parts.append(Part(f"Clip carrier {k+1}", rot_k(carrier, k), "PETG (FDM)", "fdm", C_FDM,
                          explode=35))
        parts.append(Part(f"Rivet (clip) {k+1}", rot_k(rivet, k), "Stainless", "cots", C_COTS,
                          explode=55))
        for i, (sc, nu) in enumerate(zip(screws, nuts)):
            parts.append(Part(f"M3 button screw (clip) {2*k+i+1}", rot_k(sc, k), "Steel", "cots",
                              C_COTS, explode=60))
            parts.append(Part(f"M3 self-clinching nut {2*k+i+1}", rot_k(nu, k), "Steel", "cots",
                              C_COTS, explode=40))
    L = Z_ROOT - (-6.0)
    I = W_JAW * T_REAL ** 3 / 12.0
    P = 3 * E_STEEL * I * OVERLAP / L ** 3
    eps = 3 * OVERLAP * (T_REAL / 2) / L ** 2
    mu = 0.25                                                    # steel on PLA
    ins, ret = P * wedge_factor(LEAD, mu), P * wedge_factor(RETURN, mu)
    calc = dict(L=L, y=OVERLAP, strain_pct=100 * eps, deflect_force_N=P, insert_force_N=ins,
                retain_force_N=ret, n_beams=8, total_insert_N=8 * ins, total_retain_N=8 * ret)
    bar = frame_bar_capacity(load_N=2 * ret, span=29.5, a=14.5)
    info = dict(
        short="Strut snap clips",
        family="Spring-steel snap clip (passive)",
        tagline="Push the panel on: four stainless U-clips snap around the corner struts beside the bosses.",
        principle=(
            "Each retention site is a formed U-clip of 0.3 mm 301 stainless held in a small FDM carrier. "
            "The carrier's neck drops through a cut-out in the sheet, and its flange on the outer face is "
            "bolted to self-clinching nuts; the clip's bight is riveted against the carrier roof. The two "
            "steel jaws hang 11 mm down a pocket in the carrier, straddle a 5 × 5 mm corner strut, and "
            "their formed lips snap under it. All the snap stiffness is in the steel, so the preload does "
            "not creep and a jaw cannot crack along a print layer; the FDM carrier only positions the clip. "
            "Two pilot noses (round + diamond) in the bores do the locating, so the clips only retain."),
        actuation="Linear push only (one arm).",
        install=["Locate the face with the D415 and grasp the handle.",
                 "Approach along the face normal under impedance control; the pilot noses engage "
                 "first (14 mm long) and centre the panel before the jaws reach the struts.",
                 f"Push about {calc['total_insert_N']:.0f} N until all four clips snap; check the seat height.",
                 "Release, retract, and verify with the tag."],
        remove=[f"Pull the handle along +Z (~{calc['total_retain_N']:.0f} N with the 45° lips), or form "
                "90° lips for a permanent version."],
        arms="1",
        parts_note="4 stainless U-clips riveted into 4 FDM carriers, 4 FDM locating feet, 8 M3 screws plus 8 self-clinching nuts, sheet, handle.",
        calc=calc,
        calc_text=(f"Steel jaws: {T_REAL} × {W_JAW:.0f} mm 301 stainless, L about {L:.1f} mm from the bight, "
                   f"deflection {OVERLAP} mm, so {calc['strain_pct']:.2f} % strain (about 400 MPa, far below the "
                   f"spring-temper limit, so no set and long fatigue life). Per jaw: {calc['insert_force_N']:.1f} N in "
                   f"and {calc['retain_force_N']:.1f} N out. Panel total (8 jaws): about "
                   f"{calc['total_insert_N']:.0f} N push and {calc['total_retain_N']:.0f} N pull-off. "
                   f"Strut bending at the full pull-off load: {bar['sigma_MPa']:.0f} MPa "
                   f"({100*bar['util']:.0f} % of a 30 MPa PLA allowable)."),
        capture=f"About ±{capture_range(14.0):.1f} mm from the pilot-nose chamfer; the clips need less than 0.6 mm once the noses engage.",
        pros=["Retention is independent of the bores, which stay free for locating.",
              "Steel clips: retention does not creep, and the jaws survive shock and many cycles.",
              "Clips and carriers are small, cheap and replaceable without re-making the panel.",
              "Engages the strut near the boss node (stiff, short span)."],
        cons=["More parts per site (clip, carrier, rivet) than a one-piece printed clip.",
              "Sheet cut-outs and visible carrier flanges on the outer face.",
              "Relies on a tight Z stack-up (standoff, strut depth); a printed-voxel tolerance of about ±0.3 mm matters.",
              "Steel lips slide on the PLA strut edge each cycle (edge wear)."],
        variants=["8 clips (both sides of each boss) for higher retention.",
                  "COTS spring-steel 'panel clips' bent to the 5 mm strut.",
                  "90° lips for a permanent version."],
        tests=["Clip pull-off on a printed strut coupon.",
               "Strut-edge wear over 200 cycles.",
               "Stack-up survey of printed voxels (Z of strut underside)."],
        ratings=dict(robot_simplicity=5, insertion_force=4, retention=3, removability=3,
                     tolerance=3, parts=3, robustness=4, bar_loading=4),
        revision=("Rev B: the 1.4 mm PETG jaws are replaced by a 0.3 mm stainless U-clip riveted into an FDM "
                  "carrier, so the snap preload cannot creep and the jaws cannot snap along a print layer."),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C2", "C2 · Strut snap clips", parts, info=info,
                   section=("Y", (XC, YC), 22.0), grasp=grasp)
