"""C9 - Spring-steel bow clips on the diamond bars (push-in, pull-out).

Eight formed stainless-steel bow clips (Tinnerman / grille-clip style) hang from small aluminium
brackets inside the face window, two per diamond bar, 30 mm from each node. Pushing the panel
on bends each bow inward about 3 mm past the bar's inner edge; below the bar it springs out
and its inclined catch face sits under the bar.

Rev B: the clip brackets are aluminium (were PETG), so no printed part sits in the retention load
path and a bracket cannot crack at the rivet under shock (F9)."""
from __future__ import annotations

import math

from build123d import Box, Pos, Rot

from ..common import C_COTS, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, common_parts, handle_center_z, rot_k
from ..voxel import DIAMOND_IN, STRUT_IN
from ._shared import capture_range, locating_feet

T_STRIP, W_STRIP = 0.8, 10.0          # modelled a little thicker than the real 0.5 mm strip
# bow profile in (n, z): n = distance outward from the bar's inner edge
A, B, C, D = (-7.0, 3.5), (-7.0, -2.0), (2.3, -7.0), (-4.0, -13.0)
NODE_OFFSET = 30.0


def seg(p, q):
    dx, dz = q[0] - p[0], q[1] - p[1]
    L = math.hypot(dx, dz)
    ang = math.degrees(math.atan2(dz, dx))
    return Pos((p[0] + q[0]) / 2, 0, (p[1] + q[1]) / 2) * Rot(0, -ang, 0) * Box(L + T_STRIP, W_STRIP, T_STRIP)


def clip_local():
    strip = seg(A, B) + seg(B, C) + seg(C, D)
    bracket = Pos(-10.7, 0, 0.5) * Box(6.6, 14, 7.0)          # n -14..-7.4, z -3..4
    return strip, bracket


def clip_sites() -> list[tuple[float, float, float]]:
    """(x, y, angle_deg of outward normal) for the 8 clips."""
    sites = []
    nodes = [(STRUT_IN, DIAMOND_IN - STRUT_IN), (DIAMOND_IN - STRUT_IN, STRUT_IN)]
    d = NODE_OFFSET / math.sqrt(2)
    p_a = (nodes[0][0] - d, nodes[0][1] + d)
    p_b = (nodes[1][0] + d, nodes[1][1] - d)
    for k in range(4):
        c, s = math.cos(math.pi / 2 * k), math.sin(math.pi / 2 * k)
        for (x, y) in (p_a, p_b):
            sites.append((x * c - y * s, x * s + y * c, 45 + 90 * k))
    return sites


def build() -> Concept:
    strip, bracket = clip_local()
    parts = common_parts(feet=False) + locating_feet(length=14.0)
    for i, (x, y, ang) in enumerate(clip_sites()):
        place = lambda sh: Pos(x, y, 0) * Rot(0, 0, ang) * sh
        parts.append(Part(f"Spring-steel bow clip {i+1}", place(strip), "Stainless", "cots", "#5b6b7a",
                          explode=-10, rigid=False))
        parts.append(Part(f"Clip bracket {i+1}", place(bracket), "Al 6061-T6", "machined", C_MACH, explode=-10))
        parts.append(Part(f"M3 button screw (bracket) {i+1}", place(Pos(-10.7, 0, Z_SHEET_TOP + 0.8) *
                                                                   Box(5.7, 5.7, 1.65)),
                          "Steel", "cots", C_COTS, explode=60))
    per_clip_in, per_clip_out = 5.0, 8.0
    info = dict(
        short="Spring-steel bow clips",
        family="Metal spring snap (passive, COTS-style clips)",
        tagline="Push on: eight formed steel clips flex past the diamond bars and spring out underneath.",
        principle=(
            "Eight 0.5 mm stainless bow clips, like the spring clips used on air grilles and trim panels, are "
            "riveted to small aluminium brackets (cut from 6 mm bar) that hang inside the face window, two per diamond bar and 30 mm "
            "from each node. As the panel is pushed on, each bow's lead ramp meets the bar's inner edge and "
            "flexes about 3 mm inward. Once past, it springs out and its inclined catch face sits under the "
            "bar. Steel springs give a large, repeatable deflection, so a few millimetres of position error "
            "is absorbed without the bracket ever touching the frame."),
        actuation="Linear push in, linear pull out (one arm).",
        install=["Locate the face and grasp the handle.",
                 "Approach under impedance control; pilot noses locate the panel.",
                 f"Push about {8*per_clip_in:.0f} N; eight soft clicks as the bows pass the bars.",
                 "Release and verify."],
        remove=[f"Pull straight off (~{8*per_clip_out:.0f} N): the inclined catch faces cam the bows back in."],
        arms="1",
        parts_note="8 spring-steel clips (formed strip), 8 aluminium brackets, 4 locating feet, sheet, handle.",
        calc=dict(per_clip_in_N=per_clip_in, per_clip_out_N=per_clip_out,
                  total_insert_N=8 * per_clip_in, total_retain_N=8 * per_clip_out),
        calc_text=(f"Rough sizing: about {per_clip_in:.0f} N per clip to push past the bar and {per_clip_out:.0f} N to pull "
                   f"back out (0.5 mm 301 stainless, ~15 mm bow, ~3 mm deflection). Panel total about "
                   f"{8*per_clip_in:.0f} N in and {8*per_clip_out:.0f} N out. Forces are set by strip thickness and bow length."),
        capture=f"About ±{capture_range(14.0):.1f} mm (pilot noses); each bow tolerates several mm of bar-position error.",
        pros=["Metal springs: repeatable force, long life, no FDM creep.",
              "Big deflection tolerates printed-voxel and vision error.",
              "Clips are cheap, replaceable and could be bought off the shelf in a similar form."],
        cons=["Loads the slender diamond bars, though near the nodes.",
              "Eight small parts plus machined brackets to assemble per panel.",
              "Push-in and pull-out force both pass through the mobile base."],
        variants=["Four clips instead of eight for lower force.",
                  "Clips on the corner struts.",
                  "Steeper catch face for a near-permanent hold."],
        tests=["Clip force versus strip gauge.", "Fatigue over 200 cycles."],
        ratings=dict(robot_simplicity=5, insertion_force=4, retention=3, removability=4,
                     tolerance=5, parts=3, robustness=4, bar_loading=3),
        revision=("Rev B: the eight clip brackets are aluminium instead of PETG, so no printed part carries "
                  "the clip load and a bracket cannot crack at the rivet under shock."),
    )
    x0, y0 = clip_sites()[0][:2]
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    xr = (x0 + y0) / math.sqrt(2)
    yr = (y0 - x0) / math.sqrt(2)
    return Concept("C9", "C9 · Spring-steel bow clips", parts, info=info,
                   section=("Y", (xr - 2, yr), 18.0, -45.0), grasp=grasp)
