"""C25 - Seam-centred panel: push-in dogs in the two seam bosses, released by a gripper-powered SMA pulse.

C20's mechanism moved onto a voxel seam: two turned pins in the two bosses that straddle the seam
(one per voxel) carry bevelled spring dogs. Pushing the panel on cams the dogs in; they snap out
behind both boss ends. A 1 s current pulse through the fingertip contacts on the handle heats a small
SMA actuator that pulls both dog pairs in for a zero-force removal. Everything sits within ~25 mm
of the panel centre, and the panel clamps the two voxels together."""
from __future__ import annotations

from build123d import Box, Cylinder, Pos

from ..common import C_FDM, C_FDM2, C_MACH, Concept, HANDLE_JAW, Part, Z_SHEET_TOP, handle_center_z
from ..voxel import SEAM_BORES, SEAM_GAP
from . import c20_sma_release as c20
from .c15_squeeze_bore_pins import pin_body
from ._joins import (OVERRIDE_TRAVEL, SEAM_PIN_ROLES, at_seam_bore, exact_pin, override_key, seam_feet,
                     skin_parts)

OVR = (-36.0, -36.0)               # rev B: mechanical override pull key (diagonal, clear of the grasp)


def build_parts(locked: bool) -> list[Part]:
    parts = skin_parts(holes=[(0.0, 14.0, 5.0), (OVR[0], OVR[1], 5.0)], handle=False) + seam_feet()
    h, pads = c20.handle_with_pads()
    act = Pos(0.0, 32.0, Z_SHEET_TOP + 7) * Box(52, 15, 14)
    mount = Pos(0.0, 32.0, Z_SHEET_TOP + 0.75) * Box(60, 22, 1.5)
    yoke = Pos(0, 0, 2.0) * Cylinder(6, 2.0)
    cables = Pos(0, 0, 2.0) * Box(2 * SEAM_GAP - 14, 3.0, 2.0)
    parts += [Part("Grasp handle (contact pads)", h, "PETG (FDM)", "fdm", C_FDM, explode=90),
              Part("Gold contact pads", pads, "Stainless", "cots", "#d4af37", explode=90),
              Part("SMA linear actuator (9.5 mm stroke)", act, "Electronics", "cots", "#3b4a59", explode=70),
              Part("Actuator mount", mount, "PETG (FDM)", "fdm", C_FDM2, explode=65),
              Part("Release cables + yoke (in the foot)", cables + yoke, "Steel", "cots", "#2b2b2b", explode=-8)]
    # rev B: robot-operable mechanical override on the same yoke (pull the key ~10 mm = dogs in)
    parts += override_key(OVR[0], OVR[1], yaw=-45.0, cable_to=(-6.0, -6.0), cable_z=2.0)
    for k in range(2):
        pin = exact_pin(pin_body, SEAM_PIN_ROLES[k])          # rev B: round datum + diamond across the seam
        parts.append(Part(f"Dog pin {k+1}", at_seam_bore(pin, k), "Al 6061-T6", "machined", C_MACH, explode=-15))
        parts.append(Part(f"Bevelled dogs {k+1}", at_seam_bore(c20.dogs(locked), k), "Steel", "machined",
                          "#c0392b", explode=-15, rigid=False))
    return parts


def build() -> Concept:
    locked, released = build_parts(True), build_parts(False)
    info = dict(
        short="Seam-centred push-in dogs, SMA release",
        family="Join-registered panel (seam): push-in dogs, electrical release",
        tagline="Push the panel onto a seam: dogs click behind both seam bosses. Grasp + 1 s pulse: they retract.",
        principle=(
            "C20's push-in dogs, registered on a voxel seam. The two bosses that straddle the seam (one per voxel, "
            f"{2 * SEAM_GAP:.1f} mm apart) each take a turned pin with two bevelled steel dogs. Pushing the panel on, the "
            "bores cam the dogs in; below the boss ends they spring out, and their flat tops make a positive lock that a "
            "pull cannot back-drive. To release, the 2F-85 closes on the handle with fingertip contacts that meet two gold "
            "pads; a 1 s pulse heats a catalogue SMA actuator that pulls both dog pairs in through short cables inside the "
            "seam foot; a twin-wire actuator (~40 N) gives 5x the 8 N of dog springs. If the pulse fails, a red override key "
            "(a standard 31 mm grasp key on a spring-returned stem) pulls the same yoke: the robot grips it, pulls ~10 mm "
            "to retract both dog pairs, and keeps pulling to lift the panel off on the key's stop. The two pins are an "
            "exact-constraint pair across two voxels: pin 1 is the round datum, pin 2 a diamond pin with flats across "
            "the seam, so a seam offset or gap change between the voxels cannot jam the panel or load the pins. "
            "No battery or electronics live on the panel."),
        actuation="Install: push. Remove: grasp (contacts close), 1 s current pulse, lift.",
        install=["Grasp the handle; approach the seam; the two pins self-locate in the seam bosses.",
                 "Push to seat (~20 N): four clicks as the dogs pass the boss ends.",
                 "Release and retract."],
        remove=["Grasp the handle, energise ~2 A for ~1 s: dogs retract.", "Lift straight off (~0 N).",
                "Backup if it does not lift: grasp the red override key, pull ~10 mm (~15 N) to retract the dogs, "
                "keep pulling to lift the panel off on the key's stop."],
        arms="1",
        parts_note="2 turned pins (round datum + diamond), 4 bevelled dogs + springs, short cables + yoke in the seam foot, twin-wire SMA actuator, contact-pad handle, override pull key + cable, seam foot + corner pads.",
        calc=dict(total_insert_N=20.0, retain_N=300.0, current_A=2.0, pulse_s=1.0, sma_N=40.0,
                  override_pull_N=15.0, override_mm=OVERRIDE_TRAVEL),
        calc_text=("Rough sizing: four bevelled dogs at ~5 N each, so ~20 N to seat (half of C20: two bosses instead of four). "
                   "Retention: flat-topped dogs on two boss end rings, roughly 300 N before the PLA bosses yield, all at the "
                   "panel centre. Release: a twin-wire SMA actuator gives ~40 N over ~9.5 mm against four ~2 N dog springs "
                   "(5x margin). Override: ~15 N over 10 mm at the red key. The diamond pin leaves the seam-normal "
                   "direction free (±1.8 mm), so seam gap error of a few tenths of a millimetre costs nothing."),
        capture="About ±3 mm (pin chamfers), then ±0.2 mm from the round datum; the diamond pin fixes rotation only.",
        pros=["Push-only install and zero-force removal through the grasp; nothing on the panel needs a battery.",
              "Smallest mechanism of the boss-based designs: two pins and a short cable, all at the centre.",
              "Each panel also clamps a lattice seam (shear along it), without fighting seam-gap error.",
              "A purely mechanical override (pull key) means a failed pulse never strands the panel."],
        cons=["Needs fingertip contacts and a current source on the arm (as C20).",
              "Retention concentrated at the centre; panel edges rely on panel stiffness and corner pads.",
              "Half-pitch wall layout: half-panels needed at the wall edges.",
              "The override key is a second exposed release (needs a deliberate 10 mm pull)."],
        variants=["Pull-handle cable release instead of SMA (C16-style).", "Vertical-seam version."],
        tests=["Release reliability versus contact force.", "Peel at the panel edge with retention only at the centre.",
               "Seating force with the two voxels offset ±0.3 mm across the seam.", "Override pull force with the 2F-85."],
        revision=("Rev B: pin 2 is now a real diamond pin across the seam, a mechanical override key pulls the dog yoke, "
                  "and the SMA has 5x margin, removing the two-voxel pin over-constraint (F4) and the single-path "
                  "release failure (F11)."),
        ratings=dict(robot_simplicity=5, insertion_force=4, retention=4, removability=5,
                     tolerance=5, parts=3, robustness=4, bar_loading=5),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C25", "C25 · Seam-centred push-in dogs, SMA release", locked, states={"insert": released},
                   info=info, section=("X", SEAM_BORES[1], 30.0), grasp=grasp, site="seam")
