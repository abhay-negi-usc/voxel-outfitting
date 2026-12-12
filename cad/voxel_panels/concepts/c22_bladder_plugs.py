"""C22 - Inflatable bore bladders: inflate to lock, vent to release (air through the grasp).

Each locating nose is a hollow tube with a fabric-reinforced elastomer bladder on its tip,
like a small pipe-test plug. Deflated (Ø18) it drops through the Ø20 bore; inflated to ~2 bar
it bulges to ~29 mm wide (flat on the outboard side) behind the boss end and presses on the boss end ring and the bore exit.
A valve block next to the handle has four tyre-style valve cores (rev B: one per bladder, no manifold); a fingertip nozzle on the 2F-85
docks onto it when the gripper closes, so the robot inflates on install and vents on removal.
Zero insertion force, zero removal force, no moving metal. The catch is air: a leak means a
loose panel, so pressure must be checked (the nozzle can read it every time it docks)."""
from __future__ import annotations

import numpy as np
from build123d import Box, Cylinder, Pos

from ..common import (C_COTS, C_FDM, C_FDM2, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, at_bore, common_parts,
                      foot, handle_center_z, revolve_profile)
from .c15_squeeze_bore_pins import cables
from ._joins import BORE_PIN_ROLES, DIAMOND_HALF, RELIEVED_R

Z_TUBE_END = -10.6
R_DEFL = 9.0
# inflated profile (r, z): bulges behind the boss end (z = -10), 0.3 mm gap at the top
INFL = [(0.0, Z_TUBE_END), (9.6, Z_TUBE_END), (12.2, -10.3), (14.4, -11.6), (14.6, -13.2), (13.0, -15.6),
        (9.0, -17.6), (4.0, -18.6), (0.0, -18.8)]
DEFL = [(0.0, Z_TUBE_END), (R_DEFL, Z_TUBE_END), (R_DEFL, -17.0), (7.0, -18.6), (0.0, -19.0)]
VALVE = (0.0, 30.0)
X_OUT = 11.6        # the neighbouring side face starts 11.8 mm outboard of the bore axis


FERRULE_H = 1.2   # rev B: stainless ferrule with a radiused lip at the tube end (bladder neck support)


def nose_tube(r: float = 9.8, role: str = "round datum"):
    """Hollow locating nose from the foot to the ferrule just below the boss end. Rev B: round datum,
    diamond (flats across the datum line) or relieved (Ø18.8, floats) like a pin set."""
    if role == "relieved":
        r = RELIEVED_R
    t = revolve_profile([(6.0, 0.0), (r, 0.0), (r, Z_TUBE_END + FERRULE_H), (6.0, Z_TUBE_END + FERRULE_H)])
    if role == "diamond":
        t = t & Pos(0, 0, -7.0) * Box(2 * DIAMOND_HALF, 60.0, 60.0)
    return t


def ferrule(role: str = "round datum"):
    """Radiused stainless ferrule closing the tube end, so the bladder neck bends over steel, not the PLA boss edge."""
    r = RELIEVED_R if role == "relieved" else 9.6
    f = revolve_profile([(6.0, Z_TUBE_END), (r - 0.6, Z_TUBE_END), (r, Z_TUBE_END + 0.6), (r, Z_TUBE_END + FERRULE_H),
                         (6.0, Z_TUBE_END + FERRULE_H)])
    if role == "diamond":
        f = f & Pos(0, 0, -7.0) * Box(2 * DIAMOND_HALF, 60.0, 60.0)
    return f


def feed_lines():
    """Rev B: four separate Ø3 lines, valve block -> centre -> each nose (no shared manifold)."""
    bundle = Pos(VALVE[0], (VALVE[1] - 6 + 12) / 2, 2.0) * Box(9.0, VALVE[1] - 6 - 12, 2.4)
    return cables() + bundle


def bladder(inflated: bool):
    """Reinforced so it bulges tangentially but stays flat on the outboard side."""
    b = revolve_profile(INFL if inflated else DEFL)
    return b & (Pos((X_OUT - 16.0) / 2, 0, -15.0) * Box(16.0 + X_OUT, 40, 20))


def r_profile():
    """(z, r_inflated / r_deflated) samples for the animation morph."""
    zi = np.array([p[1] for p in INFL])[::-1]
    ri = np.array([p[0] for p in INFL])[::-1]
    zd = np.array([p[1] for p in DEFL])[::-1]
    rd = np.array([p[0] for p in DEFL])[::-1]
    return zi, ri, zd, rd


def build_parts(inflated: bool) -> list[Part]:
    parts = common_parts(feet=False, extra_holes=[(VALVE[0], VALVE[1] - 6, 4.0)])
    block = Pos(VALVE[0], VALVE[1], Z_SHEET_TOP + 6) * Box(34, 16, 12)
    stem = None                    # rev B: four valve cores (one per bladder) in one 2 x 2 docking face
    for sy in (-1, 1):
        for sz in (-1, 1):
            c = Pos(VALVE[0] + 17 + 4, VALVE[1] + 3.5 * sy, Z_SHEET_TOP + 6 + 3 * sz) * Cylinder(1.8, 8, rotation=(0, 90, 0))
            stem = c if stem is None else stem + c
    parts += [Part("Valve block (check valve + vent poppet)", block + stem, "Al 6061-T6", "machined",
                   "#3b4a59", explode=70),
              Part("Air lines (Ø3 PU, one per bladder)", feed_lines(), "PU tube", "cots", "#1f6f9f", explode=-8)]
    for k in range(4):
        role = BORE_PIN_ROLES[k]
        parts.append(Part(f"Standoff foot {k+1}", foot(k), "PETG (FDM)", "fdm", C_FDM2))
        parts.append(Part(f"Nose tube {k+1}", at_bore(nose_tube(role=role), k), "PETG (FDM)", "fdm", C_FDM2,
                          explode=-12))
        parts.append(Part(f"Nose ferrule {k+1}", at_bore(ferrule(role), k), "Stainless", "machined", "#8e9aa6",
                          explode=-18))
        parts.append(Part(f"Bladder {k+1}", at_bore(bladder(inflated), k), "TPU 95A (butyl-lined, aramid-reinforced)",
                          "cots", "#2b2b2b", explode=-25, rigid=False, intended_contact=True))
    return parts


def build() -> Concept:
    locked, insert = build_parts(True), build_parts(False)
    info = dict(
        short="Inflatable bore bladders",
        family="Pneumatic expansion (air through the grasp)",
        tagline="Drop the panel on, inflate four bore bladders through a fingertip nozzle; vent them to lift it off.",
        principle=(
            "Each locating nose is a hollow tube carrying a fabric-reinforced elastomer bladder, a miniature "
            "pipe-test plug. Deflated (Ø18) it drops through the Ø20 bore with no force. A valve block next to "
            "the handle holds four tyre-style valve cores, one per bladder; when the 2F-85 closes on the handle, a nozzle in one "
            "fingertip docks on its 2 × 2 port face and inflates each bladder through its own valve core and its own "
            "line in the standoff gap: there is no shared manifold, so a puncture or a leaking line costs one "
            "bladder, not four. Each bladder bulges ~29 mm wide behind its boss end (kept flat on the outboard "
            "side, where the neighbouring voxel face starts) and grips the bore exit. "
            "Venting through the same nozzle (with a short vacuum pulse to collapse an aged bladder) gives a zero-force "
            "lift. Rev B also makes the bladders butyl-lined (tyre inner-tube material, ~10x less air "
            "permeation than TPU), puts a radiused stainless ferrule at each nose so the bladder neck never bends "
            "over the 2.5 mm PLA boss edge, and makes the noses an exact-constraint set (round datum, opposite "
            "diamond, two Ø18.8 relieved). Retention still relies on held air."),
        actuation="Install: grasp (nozzle docks), place, inflate ~3 s, release. Remove: grasp, vent ~2 s, lift.",
        install=["Grasp the handle; the fingertip nozzle docks on the four valve cores.",
                 "Place: the noses drop into the bores (~0 N).",
                 "Inflate to ~2 bar (~3 s); the robot reads each port's pressure to confirm all four.",
                 "Release (each valve core holds its own bladder)."],
        remove=["Grasp the handle (nozzle docks and opens the four cores), vent ~2 s with a short vacuum pulse, "
                "lift off (~0 N)."],
        arms="1",
        parts_note="4 hollow noses (datum, diamond, 2 relieved) with stainless ferrules and butyl-lined bladders, 4 separate air lines, 4-core valve block, handle, 4 feet; 4-port fingertip nozzle on the gripper.",
        calc=dict(total_insert_N=0.0, total_retain_N=200.0, pressure_bar=2.0),
        calc_text=("Rough sizing: 2 bar on the ~290 mm² a bladder presents to its boss end (29 mm wide, flat "
                   "outboard, minus the Ø20 bore) is ~60 N per bore before friction, so roughly 200 N over four "
                   "bores, keeping margin for the bladder extruding into the bore. Insertion and removal ≈ 0 N. Losing one "
                   "bladder leaves ~150 N on three. Leak-down: a butyl liner cuts permeation roughly tenfold versus "
                   "plain TPU, so 2 bar should hold for months rather than weeks; the robot still reads all four "
                   "pressures on every visit and tops up."),
        capture="About ±3 mm (nose chamfers); the bladders then centre themselves in the bores.",
        pros=["Zero force both ways; the voxel never sees an install or removal load.",
              "Conforms to bore size and print variation; no precise metal parts.",
              "Retention is set and verified with a number (line pressure)."],
        cons=["Still depends on holding air: a slow leak loosens that bore until the next robot visit.",
              "Needs an air supply and a docking nozzle in the gripper fingertip.",
              "Elastomer ageing and temperature change the pressure over time."],
        variants=["Bladders filled with a low-melt wax (permanent until heated; no leak-down at all).",
                  "One central bladder pushing four rigid dogs (C15-style) for a positive lock."],
        tests=["Leak-down over a month (butyl-lined vs plain TPU).", "Pull-out versus pressure on a printed boss.",
               "Bladder burst and extrusion margin over the ferrule.", "Retention with one bladder vented."],
        revision=("Rev B: a valve core and line per bladder (no shared manifold), butyl-lined bladders, stainless "
                  "neck ferrules and a datum/diamond/relieved nose set, so one puncture no longer drops the panel "
                  "(F9), leak-down is slower (F7) and the noses cannot fight the bosses (F4)."),
        ratings=dict(robot_simplicity=4, insertion_force=5, retention=3, removability=4,
                     tolerance=5, parts=3, robustness=3, bar_loading=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C22", "C22 · Inflatable bore bladders", locked, states={"insert": insert}, info=info,
                   section=("X", (132.32, 0.0), 30.0), grasp=grasp, sweep_state="insert")
