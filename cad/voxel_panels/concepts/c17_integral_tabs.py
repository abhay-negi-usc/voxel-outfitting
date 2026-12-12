"""C17 - Integral sheet-metal snap tabs: the snaps are lanced and formed from the panel skin.

Same bow geometry and sites as C9, but each bow is a tongue lanced out of the skin and formed
down into the face window, so the panel is one sheet-metal part (no clips, brackets or rivets).
That needs a springy skin: 1.0 mm 301 half-hard stainless instead of 2 mm 5052."""
from __future__ import annotations

import math

from build123d import Pos, Rot

from ..common import C_SHEET, Concept, HANDLE_JAW, Part, Z_SHEET_BOT, common_parts, handle_center_z
from ._shared import capture_range, locating_feet
from .c9_spring_steel_clips import B, C, D, clip_sites, seg

A_ROOT = (-7.0, Z_SHEET_BOT)            # tongue root at the skin underside


def tab_local():
    return seg(A_ROOT, B) + seg(B, C) + seg(C, D)


def build() -> Concept:
    sites = clip_sites()
    lances = []
    for x, y, ang in sites:                 # lance window above each tongue (the tongue's flat blank)
        n = (math.cos(math.radians(ang)), math.sin(math.radians(ang)))
        cx, cy = x + n[0] * 3.6, y + n[1] * 3.6
        lances.append((cx, cy, 22.0, 10.6, ang))
    parts = common_parts(feet=False, rects=lances) + locating_feet(length=14.0)
    for p in parts:
        if p.name == "Panel skin":
            p.material = "Stainless 301 sheet"
    tab = tab_local()
    for i, (x, y, ang) in enumerate(sites):
        parts.append(Part(f"Integral snap tab {i+1}", Pos(x, y, 0) * Rot(0, 0, ang) * tab, "Stainless 301 sheet",
                          "sheet", C_SHEET, explode=0, rigid=False))
    info = dict(
        short="Integral sheet-metal snap tabs",
        family="Metal spring snap, formed from the panel skin",
        tagline="A one-part panel: eight springy tongues lanced from the skin snap under the diamond bars.",
        principle=(
            "This is the C9 bow-clip geometry made from the panel itself. Eight tongues are laser-cut "
            "(lanced) out of the skin and press-brake formed down into the face window, each with a lead "
            "ramp and an inclined catch face. Pushing the panel on bends each tongue about 3 mm inward past "
            "a diamond bar; below the bar it springs out underneath. Getting spring out of the skin means "
            "1.0 mm 301 half-hard stainless instead of 2 mm 5052, so the panel is a single laser-cut, "
            "formed part plus its handle and feet."),
        actuation="Linear push in, linear pull out (one arm).",
        install=["Locate the face and grasp the handle.",
                 "Approach; pilot noses locate the panel.",
                 "Push about 40 N; eight clicks as the tongues pass the bars.",
                 "Release and verify."],
        remove=["Pull straight off (~60 N): the inclined catch faces cam the tongues back in."],
        arms="1",
        parts_note="One laser-cut + formed 301 stainless skin with 8 integral tongues, 4 locating feet, handle.",
        calc=dict(total_insert_N=40.0, total_retain_N=60.0),
        calc_text=("Rough sizing: like C9, about 5 N per tongue to push past and 7–8 N to pull back, so ~40 N in "
                   "and ~60 N out. Tongue stiffness is set by its width and length; 301 half-hard stays elastic "
                   "for the ~3 mm deflection. The tongue root is the fatigue-critical spot."),
        capture=f"About ±{capture_range(14.0):.1f} mm (pilot noses); each tongue tolerates several mm of bar-position error.",
        pros=["Lowest part count: the fastening is the panel.",
              "Metal spring behaviour (repeatable, no creep) with no assembly.",
              "Cheap in volume: laser cut + press brake."],
        cons=["Needs a springy skin material (301 stainless): heavier and harder to machine than 5052.",
              "Lance windows leave eight slots in the panel face.",
              "A cracked tongue means a new panel."],
        variants=["Four tongues on the corner struts.", "Spring-temper aluminium (7075-T6) skin."],
        tests=["Tongue force and fatigue versus width and gauge.", "Forming springback."],
        ratings=dict(robot_simplicity=5, insertion_force=4, retention=3, removability=4,
                     tolerance=4, parts=5, robustness=3, bar_loading=3),
    )
    x0, y0 = sites[0][:2]
    xr, yr = (x0 + y0) / math.sqrt(2), (y0 - x0) / math.sqrt(2)
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C17", "C17 · Integral sheet-metal snap tabs", parts, info=info,
                   section=("Y", (xr - 2, yr), 18.0, -45.0), grasp=grasp)
