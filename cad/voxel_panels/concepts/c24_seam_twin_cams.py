"""C24 - Seam-centred panel: twin bore cams in the two bosses that straddle a voxel seam.

The panel is registered on the seam between two voxels instead of on one voxel. Under its centre
sit the two seam bosses (one per voxel, 43.6 mm apart). Each takes a C19-style cam pin; a three-gear
train under the handle turns both cams together, so one 90 deg wrist twist throws four steel dogs
behind the two boss ends. Two pins locate the panel, retention goes straight into the stiff
corner nodes, and the panel also ties the two voxels together across the joint."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos, Rot

from ..common import C_FDM, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, grasp_handle, handle_center_z
from ..voxel import SEAM_BORES, SEAM_GAP
from . import c19_quarter_turn_cams as c19
from ._joins import SEAM_PIN_ROLES, at_seam_bore, exact_pin, seam_feet, skin_parts

TWIST = 90.0
Z_GEAR = (Z_SHEET_TOP + 2.0, Z_SHEET_TOP + 6.0)
Z_HANDLE = Z_SHEET_TOP + 7.0
R_GEAR = SEAM_GAP / 2 - 0.2                # 1:1 spur gears on 21.8 mm centres


def cam(k: int, theta: float):
    """Cam lobe + shaft + driven gear of seam pin k, turned theta from open (gears reverse it)."""
    lobe = Pos(0, 0, sum(c19.DOG_Z) / 2) * Box(11.0, 5.0, c19.DOG_Z[1] - c19.DOG_Z[0] - 0.2)
    shaft = Pos(0, 0, (c19.DOG_Z[1] + Z_GEAR[1]) / 2) * Cylinder(3.0, Z_GEAR[1] - c19.DOG_Z[1])
    gear = Pos(0, 0, sum(Z_GEAR) / 2) * Cylinder(R_GEAR, Z_GEAR[1] - Z_GEAR[0])
    return at_seam_bore(Rot(0, 0, -theta) * (lobe + shaft + gear), k)


def mech(theta: float) -> list[Part]:
    locked = theta > TWIST / 2
    drive = Pos(0, 0, sum(Z_GEAR) / 2) * Cylinder(R_GEAR, Z_GEAR[1] - Z_GEAR[0])
    drive = drive + Pos(0, 0, (Z_GEAR[0] + Z_HANDLE) / 2) * Cylinder(5.0, Z_HANDLE - Z_GEAR[0])
    parts = [Part("Drive gear + shaft", Rot(0, 0, theta) * drive, "Steel", "machined", "#9aa0a6", explode=55),
             Part("Rotating grasp handle", grasp_handle(z0=Z_HANDLE, yaw=theta), "PETG (FDM)", "fdm", C_FDM,
                  explode=90)]
    for k in range(2):
        parts += [Part(f"Cam + driven gear {k+1}", cam(k, theta), "Steel", "machined", "#9aa0a6", explode=-10),
                  Part(f"Cam dogs {k+1}", at_seam_bore(c19.dogs(locked), k), "Steel", "machined", "#c0392b",
                       explode=-15)]
    return parts


def static_parts() -> list[Part]:
    holes = [(0.0, 0.0, 10.4)] + [(x, y, 6.6) for x, y in SEAM_BORES]
    parts = skin_parts(holes=holes, handle=False) + seam_feet()
    for k in range(2):
        pin = exact_pin(c19.pin_body, SEAM_PIN_ROLES[k])      # rev B: round datum + diamond across the seam
        parts.append(Part(f"Cam pin (locator) {k+1}", at_seam_bore(pin, k), "Al 6061-T6", "machined", C_MACH,
                          explode=-15))
    gear_cover = Pos(0, 0, Z_SHEET_TOP + 0.5) * (Cylinder(36, 1.0) - Cylinder(5.2, 4))
    parts.append(Part("Gear plate (bearings)", gear_cover, "Al 6061-T6", "machined", C_MACH, explode=45))
    return parts


def build() -> Concept:
    base = static_parts()
    locked, insert = base + mech(TWIST), base + mech(0.0)
    info = dict(
        short="Seam-centred twin bore cams",
        family="Join-registered panel (seam): integrated cams, wrist-driven",
        tagline="Centre the panel on a voxel seam: one 90° twist locks cams in both seam bosses and ties the two voxels together.",
        principle=(
            "The panel is registered on the seam between two voxels rather than on one voxel, so the wall's panel grid "
            "is offset by half a pitch from the voxel grid. Under the panel centre sit the two seam bosses, one from each "
            f"voxel, {2 * SEAM_GAP:.1f} mm apart. Each takes a C19-style turned pin with a flat cam between two steel dogs. "
            "The pins are an exact-constraint pair across the two voxels: pin 1 is the round Ø19.6 datum, pin 2 a diamond "
            "pin with flats across the seam, so it fixes rotation only and the seam gap between the voxels is free "
            "(±1.8 mm) instead of being fought by two round pins. A three-gear train under the handle turns both cams together: one "
            "90° wrist twist throws four dogs behind the two boss ends, and twisting back draws them in. All the retention "
            "acts at the panel centre, right under the handle the robot pulls on, and straight into the two stiffest nodes "
            "on that part of the wall. Because one panel grips both voxels, every panel also clamps a seam of the lattice."),
        actuation="Push to seat (pins locate, ~0 N), rotate A7 +90°. Remove: rotate −90°, lift (0 N on the voxel).",
        install=["Grasp the rotating handle (open angle, detent).",
                 "Approach the seam; the two pins self-locate in the seam bosses.",
                 "Seat (~0 N) and rotate A7 +90°: the gears turn both cams; torque rise + detent = locked.",
                 "Release and retract."],
        remove=["Grasp, rotate −90° (dogs drawn in), lift straight off (~0 N)."],
        arms="1",
        parts_note="2 turned pins, 2 cams with driven gears, drive gear + shaft, 4 steel dogs, gear plate, rotating handle, seam foot + corner pads.",
        calc=dict(seat_N=5.0, twist_deg=TWIST, torque_Nm=0.6, retain_N=300.0),
        calc_text=("Rough sizing: insertion ≈ pin friction (<5 N). Twist ~0.6 N·m (four dogs + gear friction). Retention: "
                   "steel dogs on two boss end rings, roughly 300 N before the PLA bosses yield (150 N per boss, as C15/C19), "
                   "all at the panel centre. The corner pads only bear on the half-covered edge bosses; the panel's own "
                   "bending stiffness carries edge loads to the centre."),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm from the round datum; the diamond pin fixes rotation only.",
        pros=["Fewest retention points of any boss-based design (two), with the mechanism compact at the centre.",
              "Each panel also clamps a lattice seam (shear along it), without fighting seam-gap error.",
              "Zero insertion and removal force; reversible by the same motion; lock state sensed by torque."],
        cons=["Retention concentrated at the centre: the panel edges are held only by its stiffness and corner pads.",
              "Wall layout shifts by half a pitch: half-panels (or voxel-centred panels) are needed at the wall edges.",
              "Seam bosses must be free on every seam the panels sit on (no other hardware there)."],
        variants=["Push-in dogs with an electrical release (C25).", "Add two pins in the edge-midpoint bosses for a stiffer edge.",
                  "Vertical-seam version (panel straddling left/right voxels)."],
        tests=["Pull-out and peel at the panel edge.", "Seam clamping: relative voxel motion with and without the panel.",
               "Seating and twist torque with the two voxels offset ±0.3 mm across the seam."],
        revision=("Rev B: the second seam pin is now an actual diamond pin (flats across the seam) instead of a second "
                  "round pin, so voxel-to-voxel seam error can no longer jam or preload the pair (F4)."),
        ratings=dict(robot_simplicity=4, insertion_force=5, retention=5, removability=5,
                     tolerance=5, parts=3, robustness=4, bar_loading=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z(Z_HANDLE)), yaw=TWIST)]
    return Concept("C24", "C24 · Seam-centred twin bore cams", locked, states={"insert": insert}, info=info,
                   section=("Y", (0.0, 0.0), 40.0), grasp=grasp, sweep_state="insert", site="seam")
