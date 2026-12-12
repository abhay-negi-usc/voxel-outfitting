"""C23 - One-part snap panel + a robot-carried release key (reversibility moved into a tool).

The panel is C17: a single 301 stainless skin with eight lanced tongues that snap under the
diamond bars when the panel is pushed on. Instead of pulling it off (60 N through the slender
bars, scraping the PLA every cycle), the robot fetches one release key from its tool rack. The key
is a ring with eight blades and a cup in the middle. Pressing it onto the panel drops each blade
through a lance window beside its tongue, which levers the tongue 15 deg inward, clear of its
bar, while two spring catches in the cup grip the panel's handle cap. Lifting the key lifts the
panel with ~0 N through the voxel. One key serves every panel, so each panel stays a one-part
sheet with no mechanism."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, extrude

from ..common import (C_COTS, C_FDM, C_MACH, C_SHEET, Concept, HANDLE_JAW, HANDLE_TOTAL_H, Part, Z_SHEET_TOP,
                      grasp_handle, handle_center_z)
from . import c17_integral_tabs as c17
from .c9_spring_steel_clips import D as TIP, clip_sites, seg

RELEASE_DEG = 15.0
Z_RING = (Z_SHEET_TOP + 10.0, Z_SHEET_TOP + 14.0)
CUP_R = (32.0, 36.0)
Z_CUP_TOP = Z_SHEET_TOP + HANDLE_TOTAL_H + 9.0
Z_KEY_HANDLE = Z_CUP_TOP + 4.0
# rev B: square catch shelf 0.6 mm under the bar (the key does removal, so the catch need not cam out)
B_SQ, C_SQ = (-7.0, -5.6), (2.0, -5.6)
Z_HTOP = Z_SHEET_TOP + HANDLE_TOTAL_H


def tongue_local():
    """Rev B tongue: root -> straight leg -> square catch shelf under the bar -> lead ramp to the tip."""
    return seg(c17.A_ROOT, B_SQ) + seg(B_SQ, C_SQ) + seg(C_SQ, TIP)


def catch_lugs():
    """Rev B: two riveted stainless lugs beside the panel handle with inward lips; the key's spring catches
    snap under the lips (square faces), so the panel cannot slip out of the key during carry."""
    out = None
    for s in (-1, 1):
        pad = Pos(s * 28.5, 0, Z_SHEET_TOP + 0.75) * Box(9.0, 14.0, 1.5)
        post = Pos(s * 28.5, 0, (Z_SHEET_TOP + Z_HTOP - 4.0) / 2) * Box(3.0, 14.0, Z_HTOP - 4.0 - Z_SHEET_TOP)
        lip = Pos(s * 26.5, 0, Z_HTOP - 4.5) * Box(4.0, 14.0, 1.0)
        lug = pad + post + lip
        out = lug if out is None else out + lug
    return Rot(0, 0, 90) * out          # beside the handle along Y: the 2F-85 fingers close along X


def tongue(released: bool):
    t = tongue_local()
    if released:
        ax, az = c17.A_ROOT
        t = Pos(ax, 0, az) * Rot(0, RELEASE_DEG, 0) * Pos(-ax, 0, -az) * t
    return t


def blade_local():
    """Blade in the tongue's site frame (n outward, z up): rides on the levered tongue."""
    pts = [(-6.6, Z_RING[0]), (-4.6, Z_RING[0]), (-4.6, Z_SHEET_TOP), (-6.1, -1.8), (-8.1, -1.8),
           (-6.6, Z_SHEET_TOP)]
    return extrude(Plane.XZ * Polygon(*pts, align=None), amount=4.0, both=True)


def key_parts() -> list[Part]:
    ring = Pos(0, 0, sum(Z_RING) / 2) * (Cylinder(128, Z_RING[1] - Z_RING[0]) - Cylinder(90, 20))
    spokes = None
    for k in range(4):
        sp = Rot(0, 0, 45 + 90 * k) * Pos((CUP_R[0] + 92) / 2, 0, sum(Z_RING) / 2) * \
            Box(92 - CUP_R[0], 12, Z_RING[1] - Z_RING[0])
        spokes = sp if spokes is None else spokes + sp
    cup = Pos(0, 0, (Z_RING[0] + Z_CUP_TOP) / 2) * (Cylinder(CUP_R[1], Z_CUP_TOP - Z_RING[0]) -
                                                     Cylinder(CUP_R[0], Z_CUP_TOP - Z_RING[0] - 8))
    cup = cup + Pos(0, 0, Z_CUP_TOP - 2) * Cylinder(CUP_R[1], 4)
    blades = None
    for x, y, ang in clip_sites():
        b = Pos(x, y, 0) * Rot(0, 0, ang) * blade_local()
        blades = b if blades is None else blades + b
    z_cap = Z_SHEET_TOP + HANDLE_TOTAL_H - 5.0
    catches = None
    for s in (-1, 1):
        c = Pos(s * 24.0, 0, z_cap - 2.0) * Box(4, 14, 3)
        catches = c if catches is None else catches + c
    return [Part("Release key: ring + spokes + cup", ring + spokes + cup, "Al 6061-T6", "machined", "#4a6a8a",
                 explode=120),
            Part("Release key: blades", blades, "Steel", "machined", "#c0392b", explode=120),
            Part("Release key: handle-cap catches", Rot(0, 0, 90) * catches, "Steel", "cots", C_COTS, explode=120),
            Part("Release key: grasp handle", grasp_handle(z0=Z_KEY_HANDLE), "PETG (FDM)", "fdm", C_FDM,
                 explode=120)]


def panel_parts(released: bool) -> list[Part]:
    parts = [p for p in c17.build().parts if not p.name.startswith("Integral snap tab")]
    parts.append(Part("Catch lugs (stainless, riveted)", catch_lugs(), "Stainless", "sheet", "#8e9aa6", explode=85))
    for i, (x, y, ang) in enumerate(clip_sites()):
        parts.append(Part(f"Integral snap tab {i+1}", Pos(x, y, 0) * Rot(0, 0, ang) * tongue(released),
                          "Stainless 301 sheet", "sheet", C_SHEET, explode=0, rigid=False))
    return parts


def build() -> Concept:
    locked = panel_parts(False)
    release = panel_parts(True) + key_parts()
    info = dict(
        short="Snap panel + release key",
        family="One-part snap panel, released by a robot-carried tool",
        tagline="Push on like C17; to remove, press one release key onto it: blades lever the tongues off the bars and the key lifts the panel away.",
        principle=(
            "The panel is C17's single 301 stainless skin with eight lanced tongues that snap under the diamond "
            "bars. What changes is removal, and with it retention. Because the key, not a pull, opens the tongues, rev B "
            "gives each tongue a square catch shelf 0.6 mm under its bar instead of C17's inclined catch face, so an "
            "outward pull or shock can no longer cam the tongues off: retention rises from ~60 N to ~150 N, set by "
            "the diamond bars. The robot fetches one release key from its tool rack. The key is a waterjet ring "
            "with eight steel blades, a central cup, and its own grasp handle. Pressed onto the panel (~30 N), each "
            "blade drops through the lance window beside its tongue and levers it 15° inward, clear of the bar. "
            "Two steel spring catches in the cup snap under the inward lips of two riveted stainless lugs beside the "
            "panel's handle (square faces, not a friction grip on the PETG handle), so lifting the key lifts "
            "the panel with ~0 N on the voxel and the 820 g panel cannot slip out during carry. A rack on the base strips the key off the panel afterwards. "
            "The release mechanism lives in one tool instead of on every panel."),
        actuation="Install: push (one arm). Remove: pick up the key, press it on, lift: the panel comes away in the key.",
        install=["Grasp the panel handle; approach; pilot noses locate it.",
                 "Push ~40 N: eight clicks as the tongues pass the bars.",
                 "Release and retract."],
        remove=["Pick up the release key from the tool rack on the base.",
                "Press it onto the panel (~30 N): the blades lever the tongues in; the cup catches snap under the stainless lugs.",
                "Lift: the panel comes off inside the key (~0 N through the voxel). Strip it in the rack."],
        arms="1 (+ a tool rack)",
        parts_note="Panel: one formed 301 skin with 8 square-catch tongues, 2 riveted catch lugs, 4 locating feet, handle. Shared tool: one release key per robot.",
        calc=dict(total_insert_N=40.0, total_retain_N=150.0, key_press_N=30.0),
        calc_text=("Rough sizing: install as C17 (~40 N in). Retention: square catches cannot cam out, so the limit "
                   "moves to the diamond bars: ~20 N per tongue ~30 mm from a node brings a 5 × 5 PLA bar to "
                   "~30 MPa, so roughly 150 N over eight tongues (C17: ~60 N). With the key, eight tongues each need "
                   "~3–4 N to lever in (the 15° lever clears each shelf by ~0.8 mm), so ~30 N of key press; the pull "
                   "on the voxel during removal is ~0 N and the tongues no longer scrape the bars. Carry: two steel "
                   "catches under stainless lips hold the 820 g panel with a wide margin."),
        capture="As C17 (±3 mm pilot noses). The key's blades are guided by the lance windows (±2 mm lead-in).",
        pros=["Cheapest panel (one sheet-metal part) and still a zero-force, no-wear removal.",
              "One tool serves every panel; tool and panel can be improved separately.",
              "Square catches: ~150 N retention (2.5x C17) with no extra parts on the panel except two lugs."],
        cons=["Removal needs a tool change (key from a rack), adding cycle time.",
              "No pull-off fallback any more: without a working key the panel stays on (by design).",
              "Lance windows must stay clear of dirt and paint for the blades."],
        variants=["Key with only four blades on a C9-style clip panel.",
                  "Key built into a second 2F-85 fingertip set (no tool change)."],
        tests=["Blade lead-in and tongue release force.", "Key catch engagement under the stainless lugs while carrying.",
               "Tongue fatigue over release cycles (no bar scraping).", "Pull-out to bar damage with square catches."],
        revision=("Rev B: square catch shelves (the key, not a pull, opens them) raise retention from ~60 N to ~150 N, and "
                  "the key's catches now lock under riveted stainless lugs instead of gripping the PETG handle cap "
                  "(F12/F9 pull-off, F3 carry drop)."),
        ratings=dict(robot_simplicity=4, insertion_force=4, retention=4, removability=4,
                     tolerance=4, parts=5, robustness=4, bar_loading=3),
    )
    x0, y0 = clip_sites()[0][:2]
    xr, yr = (x0 + y0) / math.sqrt(2), (y0 - x0) / math.sqrt(2)
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C23", "C23 · Snap panel + release key", locked, states={"insert": release}, info=info,
                   section=("Y", (xr - 2, yr), 18.0, -45.0), grasp=grasp)
