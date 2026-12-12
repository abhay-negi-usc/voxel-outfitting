"""Round 2 designs: four families x {standard, RD (reduced dimension, flat face)}.

  R1 / R1-RD  Hub-twist bore cams      (from C19; grasp = actuation)      R1-RD: hold one corner, twist another
  R2 / R2-RD  Hold + turn bore cams    (C6's two-arm idea, C19's cams)    R2-RD: hold a corner, turn two corner keys
  R3 / R3-RD  Squeeze-release bore pins (from C15 / C7)                   R3-RD: squeeze tabs in a corner pocket
  R4 / R4-RD  Push-in dogs, SMA release (from C20)                        R4-RD: contact key + override in corner pockets

All share frame.py: Soll-E-style back frame + four alignment petals, four bore pins (round datum, diamond,
two relieved) that carry every load into the bosses, and a flat skin. Nothing touches the voxel's bars or
struts: only the boss end faces (feet on top, dogs underneath) and the bores (pins)."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, extrude

from ..common import C_COTS, C_FDM, C_FDM2, C_MACH, KEY_DEPTH, KEY_JAW, Concept, Part
from ..voxel import BORES, BORE_OFFSET
from . import frame as F
from .frame import CORNERS, SKIN_TOP, Z_FRAME, Z_SKIN, at_bore, bar, corner_key, corner_xy, corner_yaw, disc, grip_z, key, union

DOG_Z = (-13.2, -10.6)
DOG_OUT, DOG_IN = (5.5, 11.5), (2.5, 8.5)
BEVEL = 2.0
TWIST = 90.0
R_CRANK = 20.0
A0 = [45.0 + 90.0 * k for k in range(4)]          # crank angle (global) with the cams open
Z_CR = (10.5, 13.0)                                # bore cranks + hub disc
Z_ROD = (13.5, 15.5)                               # bore link rods
Z_DRV = (8.5, 10.5)                                # RD corner drive cranks + rods (below the fingers, which reach Z 11)
R_DRV = 16.0                                       # RD drive crank radius
PH2 = {0: 135.0, 1: 45.0, 2: 315.0, 3: 225.0}      # R2-RD: open-state crank phase per bore (clear of each rod's dead points)
STD_KEY_Z0 = SKIN_TOP + 0.5                        # keys standing on the skin (standard versions)
DRIVE_KEY_Z0, DRIVE_KEY_H = 10.5, 9.5              # corner drive key / notch cam keys: flush, above the cranks
TAB_T, TAB_TRAVEL, TAB_JAW_LOCK = 8.0, 6.0, 36.0  # squeeze tabs: thickness, travel per side, jaw when released
C_DOG = "#c0392b"
C_KEYC = "#e67e22"                                 # keys that turn or slide (the robot's actuation inputs)
C_SMA = "#3b4a59"


# ---------------------------------------------------------------------------------------
# shared mechanism pieces
def dogs(locked: bool, bevel: bool = False):
    lo, hi = DOG_OUT if locked else DOG_IN
    z0, z1 = DOG_Z
    d = []
    for s in (-1, 1):
        if bevel:
            pts = [(lo, z0), (hi - BEVEL, z0), (hi, z0 + BEVEL), (hi, z1), (lo, z1)]
            d.append(extrude(Plane.YZ * Polygon(*[(s * y, z) for y, z in pts], align=None), amount=3.0, both=True))
        else:
            d.append(Pos(0, s * (lo + hi) / 2, (z0 + z1) / 2) * Box(6, hi - lo, z1 - z0))
    return union(d)


def dog_parts(name: str, locked: bool, bevel: bool = False, rigid: bool = True) -> list[Part]:
    return [Part(f"{name} {k+1}", at_bore(dogs(locked, bevel), k), "Steel", "machined", C_DOG, explode=-15, rigid=rigid)
            for k in range(4)]


def cam_shaft(k: int, theta: float, z_top: float, crank: bool):
    """Cam lobe + shaft of bore pin k turned theta from open (+ a 20 mm crank and pin when linked)."""
    lobe = Pos(0, 0, sum(DOG_Z) / 2) * Box(11.0, 5.0, DOG_Z[1] - DOG_Z[0] - 0.2)
    shaft = Pos(0, 0, (DOG_Z[1] + z_top) / 2) * Cylinder(3.0, z_top - DOG_Z[1])
    s = at_bore(Rot(0, 0, theta) * (lobe + shaft), k)
    if crank:
        bx, by = BORES[k]
        a = math.radians(A0[k] + theta)
        arm = Pos(bx + R_CRANK / 2 * math.cos(a), by + R_CRANK / 2 * math.sin(a), sum(Z_CR) / 2) * \
            Rot(0, 0, A0[k] + theta) * Box(R_CRANK + 8, 8, Z_CR[1] - Z_CR[0])
        pin = disc(bx + R_CRANK * math.cos(a), by + R_CRANK * math.sin(a), 1.5, Z_CR[1], Z_ROD[1])
        s = s + arm + pin
    return s


def link_rod(k: int, theta: float):
    bx, by = BORES[k]
    a = math.radians(A0[k] + theta)
    hx, hy = R_CRANK * math.cos(a), R_CRANK * math.sin(a)
    return Pos(hx + bx / 2, hy + by / 2, sum(Z_ROD) / 2) * Rot(0, 0, math.degrees(math.atan2(by, bx))) * \
        Box(BORE_OFFSET + 8, 6, Z_ROD[1] - Z_ROD[0])


def hub(theta: float, z_top: float, drive: bool = False):
    d = disc(0, 0, 28, *Z_CR)
    for k in range(4):
        a = math.radians(A0[k] + theta)
        d = d + disc(R_CRANK * math.cos(a), R_CRANK * math.sin(a), 1.5, Z_CR[1], Z_ROD[1])
    if drive:                                          # flat face: a short spindle + a drive pin underneath
        d = d + disc(0, 0, 6, 3.5, Z_CR[0])
        a = math.radians(90.0 + theta)
        d = d + disc(R_DRV * math.cos(a), R_DRV * math.sin(a), 1.5, Z_DRV[0], Z_CR[0])
    else:
        d = d + disc(0, 0, 12, 3.5, z_top)
    return d


def corner_drive(c: int, theta: float, phases) -> tuple:
    """Corner drive shaft (in the frame lug) with one R_DRV crank per global phase (+theta), and the crank-pin
    points. Cranks and the rods they drive stay below Z 10.5, under the gripper's fingers."""
    dx, dy = corner_xy(c, F.DRIVE_POCKET_S)
    s = disc(dx, dy, 4, Z_FRAME[0], DRIVE_KEY_Z0) + disc(dx, dy, 7, *Z_DRV)
    pts = []
    for ph in phases:
        a = math.radians(ph + theta)
        cx, cy = R_DRV * math.cos(a), R_DRV * math.sin(a)
        s = s + Pos(dx + cx / 2, dy + cy / 2, sum(Z_DRV) / 2) * Rot(0, 0, ph + theta) * Box(R_DRV + 8, 8, Z_DRV[1] - Z_DRV[0])
        pts.append((cx, cy))
    return s, (dx, dy), pts


def drive_rod(p0, p1):
    return bar(p0, p1, 6, *Z_DRV) + disc(*p0, 4, *Z_DRV) + disc(*p1, 4, *Z_DRV)


def hub_bearing(drive: bool = False):
    r_in = 6.2 if drive else 12.2
    return disc(0, 0, 24, *Z_FRAME) - disc(0, 0, r_in, 0, 20)


def cables(origin=(0.0, 0.0), z: float = 11.0):
    """Bowden cables in the mechanism bay: from a yoke at `origin` to each bore pin (via the centre)."""
    segs = []
    ox, oy = origin
    if (ox, oy) != (0.0, 0.0):
        segs.append(bar((ox, oy), (0, 0), 3.0, z - 1.2, z + 1.2))
    for bx, by in BORES:
        r = math.hypot(bx, by)
        segs.append(bar((14 * bx / r, 14 * by / r), ((r - 10) * bx / r, (r - 10) * by / r), 3.0, z - 1.2, z + 1.2))
        segs.append(disc((r - 10) * bx / r, (r - 10) * by / r, 2.5, 8.0, z + 1.2))      # drop into the pin
    return union(segs)


def yoke(x=0.0, y=0.0, z: float = 11.0):
    return disc(x, y, 14, z - 1.2, z + 1.2)


def contact_pads(z0: float, h: float, x=0.0, y=0.0, yaw=0.0):
    zc = z0 + 6.5
    pads = union(Pos(s * (KEY_JAW / 2 - 0.3), 0, zc) * Box(0.6, 7.5, min(10.0, 2 * (h - 6.5) + 2)) for s in (-1, 1))
    return Pos(x, y, 0) * Rot(0, 0, yaw) * pads


def squeeze_tabs(jaw: float, z0: float, h: float, x=0.0, y=0.0, yaw=0.0) -> dict:
    """Two sliding tabs whose outer faces carry the key's cheeks + peg sockets, a fixed guide post between them,
    rails and springs. jaw = distance between the outer grip faces (36 released / 24 squeezed)."""
    from ..common import face_sockets, key_face
    place = lambda s: Pos(x, y, 0) * Rot(0, 0, yaw) * s
    tabs = []
    for s in (1, -1):
        t = Pos(s * (jaw / 2 - TAB_T / 2), 0, z0 + h / 2) * Box(TAB_T, KEY_DEPTH, h)
        f, cut = key_face(jaw, z0, h), face_sockets(jaw, z0)
        if s < 0:
            f, cut = Rot(0, 0, 180) * f, Rot(0, 0, 180) * cut
        tabs.append(place(t + f - cut))
    post = Pos(0, 0, (z0 - 2 + z0 + h) / 2) * Box(5, 12, h + 2)
    rails = union(Pos(0, yy, z0 + h - 3) * Rot(0, 90, 0) * Cylinder(1.5, KEY_JAW - 2) for yy in (-11, 11))  # inside the tabs, clear of the fingers
    springs = union(Pos(s * (2.5 + (jaw / 2 - TAB_T - 2.5) / 2), yy, z0 + h - 3) * Rot(0, 90, 0) *
                    Cylinder(2.6, max(jaw / 2 - TAB_T - 2.5, 0.3)) for s in (-1, 1) for yy in (-11, 11))
    return dict(R=tabs[0], L=tabs[1], post=place(post), rails=place(rails), springs=place(springs))


def override(x: float, y: float, yaw: float, z0: float, h: float, cable_to=(0.0, 0.0)) -> list[Part]:
    """Mechanical release override: a grasp key on a spring-returned stem; pulling it ~10 mm pulls the
    same cable yoke as the actuator (rev B of C20, kept)."""
    k = Pos(x, y, 0) * key(z0, h, yaw)
    zc = min(11.0, z0 - 2.0)
    stem = disc(x, y, 1.5, zc - 1.0, z0) + bar((x, y), cable_to, 2.0, zc - 1.0, zc + 1.0)
    return [Part("Override pull key", k, "PETG (FDM)", "fdm", "#e74c3c", explode=95),
            Part("Override cable", stem, "Steel", "cots", "#2b2b2b", explode=-8)]


def lug_note(rd: bool) -> str:
    return ("Flat face: the skin's corners are cut back (90 mm legs from the cell corner) and the robot features sit "
            "flush in those pockets") if rd else "Robot features on the face"


# ---------------------------------------------------------------------------------------
# R1: hub-twist bore cams (C19 rev C)
def r1_parts(theta: float, rd: bool) -> list[Part]:
    if rd:
        parts = F.base_parts(True, lugs=(0, 2))
    else:
        parts = F.base_parts(False, skin_holes=[(0.0, 0.0, 26.0)])
    parts += F.pins("cam")
    parts.append(Part("Hub bearing", hub_bearing(rd), "Bronze", "cots", "#b08d57", explode=20))
    parts.append(Part("Hub (crank disc)", hub(theta, STD_KEY_Z0, drive=rd), "Al 6061-T6", "machined", C_MACH, explode=40))
    parts.append(Part("Hub detent + stops", disc(0, 33, 3, Z_FRAME[1], Z_CR[1]) + disc(-33, 0, 2.5, Z_FRAME[1], Z_CR[1]),
                      "Steel", "cots", C_COTS, explode=40))
    for k in range(4):
        parts.append(Part(f"Cam shaft + crank {k+1}", cam_shaft(k, theta, Z_CR[1], True), "Steel", "machined", "#9aa0a6",
                          explode=-10))
        parts.append(Part(f"Link rod {k+1}", link_rod(k, theta), "Al 6061-T6", "machined", C_MACH, explode=50))
    parts += dog_parts("Cam dogs", theta > TWIST / 2)
    if rd:
        shaft, (dx, dy), ((cx, cy),) = corner_drive(0, theta, [90.0])
        rod = drive_rod((cx, cy), (dx + cx, dy + cy))
        parts += [Part("Corner drive shaft + crank", shaft, "Steel", "machined", "#9aa0a6", explode=30),
                  Part("Drive rod (corner to hub)", rod, "Al 6061-T6", "machined", C_MACH, explode=45),
                  Part("Corner drive key", Pos(dx, dy, 0) * key(DRIVE_KEY_Z0, DRIVE_KEY_H, 90.0 + theta), "PETG (FDM)",
                       "fdm", C_KEYC, explode=80),
                  Part("Corner hold key", corner_key(2), "PETG (FDM)", "fdm", C_FDM, explode=80)]
    else:
        parts.append(Part("Rotating grasp key", key(STD_KEY_Z0, 12.0, theta), "PETG (FDM)", "fdm", C_KEYC, explode=90))
    return parts


def build_r1(rd: bool = False) -> Concept:
    k = "R1-RD" if rd else "R1"
    locked, insert = r1_parts(TWIST, rd), r1_parts(0.0, rd)
    common_pros = ["Cam-driven both ways: no spring holds a dog in or out, and twisting back pulls the dogs in.",
                   "Every load goes into the four boss end faces; feet bear only on the boss tops.",
                   "Petals steer the panel in from ~±27 mm (to ±2.5 mm before the pins land), so the arm's approach can be coarse."]
    if not rd:
        info = dict(
            short="Hub-twist bore cams", derived_from="C19", variant="standard",
            family="Grasp = actuation (one arm, one wrist twist)",
            tagline="C19 with its linkage moved inside a Soll-E-style frame: carry the panel by the hub key, seat it, twist 90°.",
            principle=(
                "The panel is carried by one key on a hub at its centre. The hub sits in a bronze bearing in the back "
                "frame's hub ring and has four 20 mm crank pins; four link rods in the bay between frame and skin tie it "
                "to cranks on four cam shafts, one per bore pin (C19's parallelogram linkage, now hidden under the "
                "skin and guided by the frame). Each cam turns 90° and drives two steel dogs out behind the boss end "
                "face; turning back drives them in. Why the hub is not 'magic': its only free motion is rotation "
                "about the panel normal, through the panel's centre of mass. On the vertical wall, gravity acts across "
                "that axis, so the panel's weight puts no torque on it, and a light detent plus hard stops at 0° and "
                "90° keep the panel square to the gripper in transport. Nothing slides along the tool axis: the hub is "
                "a bearing, not a plunger, so seating force goes straight into the pins and the panel's pose is fixed "
                "by the datum and diamond pins before the twist starts."),
            actuation="Push to seat (~0 N), rotate A7 +90°. Remove: rotate −90°, lift.",
            install=["Grasp the hub key (cams open; detent holds the hub, stops limit it to 0–90°).",
                     "Approach coarsely: the petals enter the face window and steer the panel to ±4 mm.",
                     "Seat: the datum and diamond pins take the last ±0.2 mm (~0 N).",
                     "Rotate A7 +90°: the linkage turns all four cams, eight dogs go out behind the bosses.",
                     "Release and retract; the detent clicks at 90°."],
            remove=["Grasp the hub key, rotate −90° (cams pull the dogs in), lift straight off (~0 N)."],
            arms="1", actions="1 arm · push + 90° wrist twist",
            parts_note="Frame, 4 petals, 4 feet, 4 bore pins, 4 cam shafts with cranks, 8 dogs, 4 link rods, hub + bearing + detent, key.",
            calc_text=("Rough sizing: twist torque about 1 N·m (dogs on the cams plus linkage friction) against ~40 N·m at "
                       "A7. Retention: eight steel dogs on four boss end rings, roughly 300 N before the PLA bosses yield. "
                       "Panel ~1.5 kg: a 0.3 N·m detent is far above any inertial torque about the hub axis, and gravity "
                       "adds none."),
            pros=common_pros + ["One arm, one motion; the twist DOF carries no gravity load (axis through the CoM)."],
            cons=["The most linkage of the four families (5 rotating parts, 4 rods), though now hidden and guided.",
                  "A 12 mm key at the panel centre (the face is otherwise flat).",
                  "Relies on the detent for transport squareness (fine with the CoM on the axis; check off-centre payloads)."],
            variants=["Seat interlock: a datum-pin plunger that unlocks the hub only when the pin bottoms.",
                      "Two diagonal cams instead of four for light panels."],
            tests=["Twist torque and dog throw over 1,000 cycles.", "Pull-out on printed bosses.",
                   "Petal capture range from a coarse approach (vision only)."],
            ratings=dict(posed=4, robot_simplicity=5, mechanism=2, retention=5, removability=5, tolerance=5, face=2,
                         robustness=4, insertion_force=5))
        grasp = [dict(jaw=KEY_JAW, center=(0, 0, grip_z(STD_KEY_Z0)), yaw=TWIST)]
    else:
        info = dict(
            short="Hub-twist bore cams, flat face", derived_from="C19", variant="RD", variant_of="R1",
            family="Hold + actuate (two arms, one twist), flat face",
            tagline="R1's linkage, driven from a corner pocket: arm 1 holds one corner key, arm 2 twists a drive key in the opposite corner.",
            principle=(
                "Same frame, pins, cams and hub linkage as R1, but nothing on the face. The skin's corners are cut back "
                "(90 mm legs), and the hub is driven from the upper-left corner pocket (as the robot sees the wall): a flush drive key on a short shaft "
                "with a 20 mm crank, tied to a fifth hub crank by a drive rod along the diagonal. It is still a "
                "parallelogram, so the drive key's 90° becomes the cams' 90°. Moving the twist to a corner moves it off "
                "the panel's centre of mass, so a one-arm corner twist would load the detent with the panel's weight "
                "(~3 N·m on a vertical wall). So this version splits the jobs: arm 1 holds a fixed key in the "
                "opposite corner and arm 2 turns the drive key. The drive key starts radial and ends tangential, so "
                "its fingertips stay inside the pocket all the way round."),
            actuation="Arm 1 places and holds (corner key); arm 2 turns the corner drive key 90°.",
            install=["Arm 1 carries the panel by the lower-right corner key (fingertips in the corner pocket).",
                     "Approach coarsely; the petals steer the panel in, the pins locate it, seat (~0 N).",
                     "Arm 2 grips the flush drive key in the upper-left pocket and turns it 90°: all four cams lock.",
                     "Both arms release."],
            remove=["Arm 1 holds the corner key; arm 2 turns the drive key back 90°; arm 1 lifts off (~0 N)."],
            arms="2", actions="2 arms · place, hold + one 90° turn",
            parts_note="R1 plus a corner drive shaft, crank and drive rod; two flush corner keys; octagonal skin.",
            calc_text=("Rough sizing as R1: ~1 N·m at the drive key, reacted by arm 1 through the corner key. Retention "
                       "~300 N (boss-limited). The corner pockets give up ~9 % of the face area."),
            pros=common_pros + ["Flat face: nothing proud of the skin; robot features reached between neighbouring panels.",
                                "The hold point never moves; the actuation is a separate, known input."],
            cons=["Two arms and the most linkage of any R design (adds a drive crank and a 180 mm drive rod).",
                  "Corner pockets cost face area and need the neighbouring panels to be RD too.",
                  "Fingertip clearances in the pocket are a few mm (check with the real 2F-85 finger links)."],
            variants=["Belt or cable from the corner to the hub instead of the drive rod.",
                      "Hold and drive at the same corner with a coaxial key (one arm, needs a two-part fingertip)."],
            tests=["Fingertip clearance in the corner pocket with neighbours installed.", "Drive-rod backlash at the cams."],
            ratings=dict(posed=5, robot_simplicity=3, mechanism=1, retention=5, removability=5, tolerance=5, face=5,
                         robustness=4, insertion_force=5))
        cx, cy = corner_xy(2)
        dx, dy = corner_xy(0, F.DRIVE_POCKET_S)
        grasp = [dict(jaw=KEY_JAW, center=(cx, cy, grip_z(F.FLUSH_KEY_Z0)), yaw=corner_yaw(2)),
                 dict(jaw=KEY_JAW, center=(dx, dy, grip_z(DRIVE_KEY_Z0)), yaw=90.0 + TWIST)]
    info.update(_shared_info(rd, retention="Cam dogs", push=5.0, retain=300.0, note="+ (boss-limited, est.)"))
    return Concept(k, f"{k} · {info['short']}", locked, states={"insert": insert}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")


# ---------------------------------------------------------------------------------------
# R2: hold + turn bore cams (C6's two arms, C19's cams; one key per pin)
def r2_parts(theta: float, rd: bool) -> list[Part]:
    if rd:
        parts = F.base_parts(True, lugs=(0, 1, 2, 3), skip_standoffs=(10, 11, 14, 15))
    else:
        parts = F.base_parts(False, skin_holes=[(x, y, 14.0) for x, y in BORES])
        parts.append(Part("Centre post", disc(0, 0, 12, Z_FRAME[1], Z_SKIN[0]), "Al 6061-T6", "machined", C_MACH, explode=30))
        parts.append(Part("Hold key (fixed)", key(SKIN_TOP, 12.0, 0.0), "PETG (FDM)", "fdm", C_FDM, explode=90))
    parts += F.pins("cam")
    for k in range(4):
        bx, by = BORES[k]
        ang = math.degrees(math.atan2(by, bx))
        if rd:          # cam crank under the skin, linked to the corner drive that serves this bore
            a = math.radians(PH2[k] + theta)
            crank = Pos(bx + R_DRV / 2 * math.cos(a), by + R_DRV / 2 * math.sin(a), sum(Z_DRV) / 2) * \
                Rot(0, 0, PH2[k] + theta) * Box(R_DRV + 8, 8, Z_DRV[1] - Z_DRV[0])
            parts.append(Part(f"Cam shaft + crank {k+1}", cam_shaft(k, theta, Z_DRV[1], False) + crank, "Steel",
                              "machined", "#9aa0a6", explode=-10))
        else:
            parts.append(Part(f"Cam shaft {k+1}", cam_shaft(k, theta, STD_KEY_Z0, False) +
                              disc(bx, by, 6, Z_FRAME[1], STD_KEY_Z0), "Steel", "machined", "#9aa0a6", explode=-10))
            parts.append(Part(f"Cam key {k+1}", Pos(bx, by, 0) * key(STD_KEY_Z0, 12.0, ang + 90 + theta), "PETG (FDM)",
                              "fdm", C_KEYC, explode=80))
        parts.append(Part(f"Cam detent {k+1}", disc(bx, by, 9, Z_FRAME[1], Z_FRAME[1] + 0.5) - disc(bx, by, 6.2, 0, 20),
                          "Steel", "cots", C_COTS, explode=20))
    parts += dog_parts("Cam dogs", theta > TWIST / 2)
    if rd:
        for c, ks in ((0, (0, 1)), (2, (2, 3))):
            shaft, (dx, dy), pts = corner_drive(c, theta, [PH2[k] for k in ks])
            n = "A" if c == 0 else "B"
            parts.append(Part(f"Corner drive {n} shaft + cranks", shaft, "Steel", "machined", "#9aa0a6", explode=30))
            for k, (px, py) in zip(ks, pts):
                parts.append(Part(f"Drive link {k+1}", drive_rod((BORES[k][0] + px, BORES[k][1] + py), (dx + px, dy + py)),
                                  "Al 6061-T6", "machined", C_MACH, explode=45))
            parts += [
                      Part(f"Corner drive key {n}", Pos(dx, dy, 0) * key(DRIVE_KEY_Z0, DRIVE_KEY_H, 90.0 + 180.0 * (c == 2) + theta),
                           "PETG (FDM)", "fdm", C_KEYC, explode=80)]
        parts += [Part("Corner hold key", corner_key(1), "PETG (FDM)", "fdm", C_FDM, explode=80),
                  Part("Corner hold key (spare)", corner_key(3), "PETG (FDM)", "fdm", C_FDM, explode=80)]
    return parts


def build_r2(rd: bool = False) -> Concept:
    k = "R2-RD" if rd else "R2"
    locked, insert = r2_parts(TWIST, rd), r2_parts(0.0, rd)
    pros = ["Simplest mechanism behind the panel: four independent quarter-turn cam pins, no linkage, no springs.",
            "The hold point never moves; each lock is a separate, visible, torque-sensed input.",
            "A stuck cam is one bad fastener, not a stuck panel: the others still work.",
            "Loads only the boss end faces and bores."]
    if not rd:
        info = dict(
            short="Hold + turn bore cams", derived_from="C6 + C19", variant="standard",
            family="Hold + actuate (two arms, four turns)",
            tagline="Arm 1 holds the panel by a fixed centre key; arm 2 turns a key on each of the four bore cams 90°.",
            principle=(
                "C6's two-arm idea with C19's bore cams instead of C6's strut latches. The panel has a fixed hold key "
                "at its centre (on a post through the skin to the frame), so the grasp never moves relative to the "
                "panel. Each bore pin carries its own cam shaft, which comes up through the frame pad and the skin to a "
                "key right above the bore. Arm 2 visits the four keys and turns each 90°: the cam drives that pin's two "
                "dogs out behind the boss end; a detent holds 0° and 90°. There is no linkage at all, and each "
                "fastener is exactly where it acts."),
            actuation="Arm 1 places and holds; arm 2 turns four cam keys 90° each.",
            install=["Arm 1 carries the panel by the centre key.",
                     "Approach coarsely; the petals steer it in, the pins locate it, seat (~0 N).",
                     "Arm 2 turns the four cam keys 90° in turn (datum pin first): eight dogs out.",
                     "Both arms release."],
            remove=["Arm 1 holds the centre key; arm 2 turns the four keys back; arm 1 lifts off (~0 N)."],
            arms="2", actions="2 arms · place, hold + 4 × 90° turns",
            parts_note="Frame, 4 petals, 4 feet, 4 bore pins, 4 cam shafts with keys and detents, 8 dogs, centre post + hold key.",
            calc_text=("Rough sizing: ~0.3 N·m per cam, reacted by arm 1. Retention ~300 N (boss-limited). Cycle time is "
                       "the cost: four visits by arm 2, about 15–20 s more than a one-twist design."),
            pros=pros, cons=["Two arms and four visits per panel (slowest of the four families).",
                             "Five keys on the face (hold + four cam keys)."],
            variants=["Lock only the datum and diamond pins first, the relieved pair second (shorter dwell for arm 1)."],
            tests=["Cam torque and detent feel with the peg-lock fingertips.", "Pull-out with 2, 3 and 4 cams locked."],
            ratings=dict(posed=5, robot_simplicity=2, mechanism=5, retention=5, removability=5, tolerance=5, face=1,
                         robustness=5, insertion_force=5))
        grasp = [dict(jaw=KEY_JAW, center=(0, 0, grip_z(SKIN_TOP)), yaw=0.0)]
    else:
        info = dict(
            short="Hold + turn bore cams, flat face", derived_from="C6 + C19", variant="RD", variant_of="R2",
            family="Hold + actuate (two arms, two turns), flat face",
            tagline="Arm 1 holds a corner key; arm 2 turns two flush corner keys, each locking the two cams beside its corner.",
            principle=(
                "R2 with nothing on the face. A flush key over each bore would need a ~35 mm notch, because the "
                "2F-85's inner fingers are ~58 mm across at the fingertip level, so the cam drives move into the "
                "corner pockets instead. Two diagonal corners carry a drive key on a short shaft with two 16 mm cranks. "
                "Each crank is tied by a short parallel link to a crank on one of the two neighbouring bore cams, so a "
                "90° turn of that key locks the two cams beside its corner. The crank phases keep every link well away "
                "from its dead points. The other two corners carry fixed hold keys. Arm 2 makes two visits instead of "
                "four, and the skin needs no notches."),
            actuation="Arm 1 places and holds (corner key); arm 2 turns two corner drive keys 90° each.",
            install=["Arm 1 carries the panel by the lower-left corner key.",
                     "Approach coarsely; the petals steer it in, the pins locate it, seat (~0 N).",
                     "Arm 2 turns the upper-left drive key 90° (cams 1 and 2), then the lower-right one (cams 3 and 4).",
                     "Both arms release."],
            remove=["Arm 1 holds a corner key; arm 2 turns both drive keys back; arm 1 lifts off (~0 N)."],
            arms="2", actions="2 arms · place, hold + 2 × 90° turns",
            parts_note="R2's cam pins; two corner drive shafts with two cranks each, four short links, two flush hold keys; octagonal skin.",
            calc_text=("~0.6 N·m per drive key (two cams), reacted by arm 1. Retention ~300 N (boss-limited). The corner "
                       "pockets give up ~9 % of the face; no notches."),
            pros=pros[1:] + ["Flat face, and half the visits of R2: each corner key locks two cams.",
                             "Still a short, local drive: one link per cam, no central hub."],
            cons=["Two arms and two visits per panel.", "Four short links under the skin (vs none in R2).",
                  "Corner pockets cost ~9 % of the face and need RD neighbours."],
            variants=["Four drive corners, one cam each (no links crossing the skin edge, four visits).",
                      "Hold at the spare corner key when the first corner is blocked."],
            tests=["Fingertip clearance in the corner pockets with neighbours installed.", "Link backlash at the cams."],
            ratings=dict(posed=5, robot_simplicity=3, mechanism=3, retention=5, removability=5, tolerance=5, face=5,
                         robustness=5, insertion_force=5))
        cx, cy = corner_xy(1)
        dx, dy = corner_xy(0, F.DRIVE_POCKET_S)
        grasp = [dict(jaw=KEY_JAW, center=(cx, cy, grip_z(F.FLUSH_KEY_Z0)), yaw=corner_yaw(1)),
                 dict(jaw=KEY_JAW, center=(dx, dy, grip_z(DRIVE_KEY_Z0)), yaw=90.0 + TWIST)]
    info.update(_shared_info(rd, retention="Cam dogs", push=5.0, retain=300.0, note="+ (boss-limited, est.)"))
    return Concept(k, f"{k} · {info['short']}", locked, states={"insert": insert}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")


# ---------------------------------------------------------------------------------------
# R3: squeeze-release bore pins (C15 rev C)
def r3_parts(locked: bool, rd: bool) -> list[Part]:
    jaw = TAB_JAW_LOCK if locked else TAB_JAW_LOCK - 2 * TAB_TRAVEL
    if rd:
        parts = F.base_parts(True, lugs=(0, 2))
        x, y = corner_xy(0)
        st = squeeze_tabs(jaw, DRIVE_KEY_Z0, DRIVE_KEY_H, x, y, corner_yaw(0))
        org = (x * 0.8, y * 0.8)
        parts.append(Part("Corner hold key (second arm, optional)", corner_key(2), "PETG (FDM)", "fdm", C_FDM, explode=80))
    else:
        parts = F.base_parts(False, skin_holes=[(s * 12.0, 0.0, 8.0) for s in (-1, 1)])
        st = squeeze_tabs(jaw, SKIN_TOP + 1.0, 12.0)
        org = (0.0, 0.0)
    parts += [Part("Squeeze tab (R)", st["R"], "PETG (FDM)", "fdm", C_KEYC, explode=80),
              Part("Squeeze tab (L)", st["L"], "PETG (FDM)", "fdm", C_KEYC, explode=80),
              Part("Tab guide post", st["post"], "PETG (FDM)", "fdm", C_FDM2, explode=70),
              Part("Guide rails", st["rails"], "Steel", "cots", "#9aa0a6", explode=85),
              Part("Tab springs", st["springs"], "Steel", "cots", C_COTS, explode=85),
              Part("Bowden cables + yoke", cables(org) + yoke(*org), "Steel", "cots", "#2b2b2b", explode=-8)]
    parts += F.pins("dog")
    parts += dog_parts("Pin dogs", locked)
    return parts


def build_r3(rd: bool = False) -> Concept:
    k = "R3-RD" if rd else "R3"
    locked, insert = r3_parts(True, rd), r3_parts(False, rd)
    pros = ["The grasp is the lock, but the grasp point never moves relative to the panel: the two tabs close "
            "symmetrically about it, so the panel's pose in the gripper is fixed.",
            "Spring-held but rigid in the load direction: a pull on the panel presses the dogs' flat tops on the boss "
            "end faces and cannot push them in. The robot's force never has to beat a service load.",
            "Zero insertion force, zero removal force; fails safe (losing the grip locks the panel)."]
    if not rd:
        info = dict(
            short="Squeeze-release bore pins", derived_from="C15 (C7's grasp)", variant="standard",
            family="Grasp = actuation (squeeze; one arm)",
            tagline="C15 in the Soll-E frame: closing the gripper on two tabs pulls the dogs in; opening it locks the panel.",
            principle=(
                "Two tabs at the centre slide on rails, and springs push them apart. Their outer faces carry the "
                "key's cheeks and peg sockets, so the fingertip pegs hold them form-closed. Closing the gripper from 36 to 24 mm "
                "pulls four Bowden cables in the bay between frame and skin, and each cable draws the two spring dogs "
                "of one bore pin inside the pin. The robot places the panel (petals, then pins) and opens the gripper: "
                "the dog springs push the dogs out behind the boss end faces. Springs only hold the dogs in place; "
                "the panel's load runs through the dogs' flat tops into the bosses, perpendicular to the springs. "
                "The tab travel is cut to 6 mm a side (C15: 12), so the tabs are a compact 36 mm key."),
            actuation="Grasp (squeeze) → place → release. Removal: grasp → lift.",
            install=["Grasp the two tabs (closing to 24 mm retracts all eight dogs).",
                     "Approach coarsely; the petals steer it in, the pins locate it, seat (~0 N).",
                     "Open the gripper: the dogs spring out behind the boss ends.",
                     "Retract; tab gap = locked."],
            remove=["Grasp the tabs (dogs retract), lift straight off (~0 N)."],
            arms="1", actions="1 arm · grasp, place, release",
            parts_note="Frame, 4 petals, 4 feet, 4 dog pins, 8 spring dogs, 2 tabs + post + rails + springs, 4 Bowden cables + yoke.",
            calc_text=("Rough sizing: eight ~3 N dog springs plus cable friction need roughly 40–60 N of squeeze (the "
                       "2F-85 gives up to ~235 N). Retention ~300 N (boss-limited) and independent of the springs."),
            pros=pros + ["One arm, no extra motion: the carrying grasp is the actuator."],
            cons=["Cables need adjustment and add friction; eight small spring dogs.",
                  "A 36 mm tab pair at the panel centre (the face is otherwise flat)."],
            variants=["Push-rod bellcranks instead of cables.", "Two diagonal pins for light panels."],
            tests=["Squeeze force versus cable routing.", "Dog engagement and pull-out on printed bosses.",
                   "Holding the panel by the tabs: stiffness of the rails in bending."],
            ratings=dict(posed=5, robot_simplicity=5, mechanism=3, retention=4, removability=5, tolerance=5, face=2,
                         robustness=3, insertion_force=5))
        grasp = [dict(jaw=TAB_JAW_LOCK - 2 * TAB_TRAVEL, center=(0, 0, grip_z(SKIN_TOP + 1.0)), yaw=0.0)]
    else:
        x, y = corner_xy(0)
        info = dict(
            short="Squeeze-release bore pins, flat face", derived_from="C15 (C7's grasp)", variant="RD", variant_of="R3",
            family="Grasp = actuation (squeeze; one arm), flat face",
            tagline="R3's tabs moved flush into a corner pocket: one arm squeezes the corner, places, releases.",
            principle=(
                "R3's mechanism with the squeeze tabs in the upper-left corner pocket, flush with the skin, sliding along "
                "the chamfer. The cables run from the corner, through the centre, to the four pins. The panel is held "
                "only at that corner, so the tab rails carry the panel's weight as a ~3 N·m moment on a vertical wall. "
                "That is fine for a ~1.5 kg panel, and the opposite corner has a fixed key for a second arm when "
                "panels get heavier or the placement needs to be stiffer. The squeeze direction is still symmetric "
                "about the grasp point, so the panel does not move in the gripper as it locks."),
            actuation="Grasp the corner tabs (squeeze) → place → release.",
            install=["Grasp the corner tabs (dogs retract).",
                     "Approach coarsely; the petals steer it in, the pins locate it, seat (~0 N).",
                     "Open the gripper: the dogs spring out.", "Retract."],
            remove=["Grasp the corner tabs (dogs retract), lift straight off (~0 N)."],
            arms="1 (2 for heavy panels)", actions="1 arm · grasp corner, place, release",
            parts_note="R3's pins, dogs and cables; corner tab pair on the frame lug; a fixed key in the opposite corner.",
            calc_text=("As R3: ~40–60 N squeeze, ~300 N retention (boss-limited). Corner hold: ~1.5 kg × 0.19 m ≈ 3 N·m "
                       "on the tab rails on a vertical wall."),
            pros=pros + ["Flat face; one arm."],
            cons=["The panel is held off-centre: a moment on the tab rails and a less stiff placement than a centre grasp.",
                  "Cables are longer (corner to centre to pins).", "Corner pockets cost ~9 % of the face area."],
            variants=["Two tab pairs on diagonal corners squeezed by two arms (centred, stiffer)."],
            tests=["Tab-rail stiffness under the corner moment.", "Fingertip clearance in the pocket with neighbours."],
            ratings=dict(posed=4, robot_simplicity=5, mechanism=3, retention=4, removability=5, tolerance=5, face=5,
                         robustness=3, insertion_force=5))
        grasp = [dict(jaw=TAB_JAW_LOCK - 2 * TAB_TRAVEL, center=(x, y, grip_z(DRIVE_KEY_Z0)), yaw=corner_yaw(0))]
    info.update(_shared_info(rd, retention="Pin dogs", push=0.0, retain=300.0, note="+ (boss-limited, est.)"))
    return Concept(k, f"{k} · {info['short']}", locked, states={"insert": insert}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp, sweep_state="insert")


# ---------------------------------------------------------------------------------------
# R4: push-in bevelled dogs, gripper-powered SMA release (C20 rev C)
def r4_parts(locked: bool, rd: bool) -> list[Part]:
    act_xy = (0.0, 46.0)
    if rd:
        parts = F.base_parts(True, lugs=(0, 1, 2))
        x, y = corner_xy(0)
        parts.append(Part("Corner hold key (contact pads)", corner_key(0), "PETG (FDM)", "fdm", C_FDM, explode=80))
        parts.append(Part("Gold contact pads", contact_pads(F.FLUSH_KEY_Z0, F.FLUSH_KEY_H, x, y, corner_yaw(0)),
                          "Stainless", "cots", "#d4af37", explode=80))
        parts.append(Part("Corner hold key (second arm, optional)", corner_key(2), "PETG (FDM)", "fdm", C_FDM, explode=80))
        ox, oy = corner_xy(1)
        parts += override(ox, oy, corner_yaw(1), F.FLUSH_KEY_Z0, F.FLUSH_KEY_H, cable_to=(ox * 0.75, oy * 0.75))
        org = (x * 0.8, y * 0.8)
        wire = bar((x * 0.92, y * 0.92), act_xy, 2.0, 14.5, 16.5)
    else:
        parts = F.base_parts(False, skin_holes=[(0.0, 0.0, 6.0), (-50.0, -50.0, 5.0)])
        parts.append(Part("Centre post", disc(0, 0, 12, Z_FRAME[1], Z_SKIN[0]), "Al 6061-T6", "machined", C_MACH, explode=30))
        parts.append(Part("Hold key (contact pads)", key(SKIN_TOP, 12.0, 0.0), "PETG (FDM)", "fdm", C_FDM, explode=90))
        parts.append(Part("Gold contact pads", contact_pads(SKIN_TOP, 12.0), "Stainless", "cots", "#d4af37", explode=90))
        parts += override(-50.0, -50.0, -45.0, SKIN_TOP, 12.0, cable_to=(-10.0, -10.0))
        org = (0.0, 0.0)
        wire = bar((0, 0), act_xy, 2.0, 14.5, 16.5)
    sma = Pos(act_xy[0], act_xy[1], 13.0) * Box(15, 52, 8)
    parts += [Part("SMA linear actuator (twin wire)", sma, "Electronics", "cots", C_SMA, explode=40),
              Part("Contact wiring", wire, "Electronics", "cots", "#b03a2e", explode=40),
              Part("Bowden cables + yoke", cables(org) + yoke(*org), "Steel", "cots", "#2b2b2b", explode=-8)]
    parts += F.pins("dog")
    parts += dog_parts("Bevelled dogs", locked, bevel=True, rigid=False)
    return parts


def build_r4(rd: bool = False) -> Concept:
    k = "R4-RD" if rd else "R4"
    locked, released = r4_parts(True, rd), r4_parts(False, rd)
    pros = ["Install is a plain push on a fixed grasp: no actuation input to hold or guess.",
            "Bevelled below, flat on top: seating cams the dogs in, a pull presses them on the boss ends (rigid in the load direction).",
            "No battery or radio: the release can only come through a robot grasp. SMA pin pullers and release "
            "mechanisms are flight-proven (TiNi/EBAD pin pullers, Frangibolt, NASA ALBus).",
            "A purely mechanical override key releases a panel whose pulse fails."]
    cons_env = ("SMA is thermal: a 70–90 °C NiTi wire can trigger itself in lunar-day sun or a hot bay; a hot site needs "
                "a high-temperature alloy (NiTiHf) or a shade, and the wire takes seconds to cool before the dogs can re-latch.")
    if not rd:
        info = dict(
            short="Push-in dogs, SMA release", derived_from="C20", variant="standard",
            family="Push only; powered release through the grasp",
            tagline="C20 in the Soll-E frame, actuator under the skin: push to lock; grasp + 1 s pulse through the fingertips to release.",
            principle=(
                "The panel is carried by a fixed centre key, so nothing moves relative to the grasp. Seating it pushes "
                "the four dog pins into the bores: each dog's 45° lower bevel cams it in, and below the boss end it "
                "springs out, so its flat top bears on the boss end face. To release, the fingertips' spring contacts "
                "meet two gold pads on the key flats and ~2 A for ~1 s heats a twin-wire SMA linear actuator (now "
                "inside the bay, not on the skin). It pulls the cable yoke and draws all eight dogs in, and the panel "
                "lifts off at ~0 N. The red override key pulls the same yoke mechanically if the pulse fails. Kept "
                "because SMA release devices are accepted, flight-proven practice (pin pullers and Frangibolt-type "
                "releases have flown since the 1990s, and NASA's ALBus CubeSat used SMA release and hinge "
                "mechanisms) and because it is the only family with a push-only install."),
            actuation="Install: push (~40 N). Remove: grasp (contacts close), 1 s pulse, lift.",
            install=["Grasp the centre key; approach coarsely; the petals steer it in.",
                     "Push to seat (~40 N): eight clicks as the dogs pass the boss ends.", "Release and retract."],
            remove=["Grasp the key (contacts meet the pads), ~2 A for ~1 s: the dogs retract.",
                    "Lift straight off (~0 N); current off.",
                    "Backup: grasp the red override key and pull ~10 mm (~25 N)."],
            arms="1", actions="1 arm · 1 push (grasp + 1 s pulse to remove)",
            parts_note="Frame, 4 petals, 4 feet, 4 dog pins, 8 bevelled dogs, cables + yoke, twin-wire SMA actuator, contact key, override key.",
            calc_text=("Rough sizing: ~5 N per bevelled dog to cam in, so ~40 N to seat. Retention ~300 N (boss-limited). "
                       "Release: ~40 N SMA actuator against ~16 N of dog springs plus cable friction, ~2.5x margin; ~2 A, ~1 s."),
            pros=pros, cons=[cons_env, "Needs contact fingertips and a current source on the arm.",
                             "Two keys on the face (hold + override); ~40 N push."],
            variants=["Solenoid instead of SMA (fast, heavier).", "Shade + NiTiHf wire for hot sites."],
            tests=["Release reliability versus contact force and ambient temperature.", "Pull-out on printed bosses.",
                   "Override pull force with the 2F-85."],
            ratings=dict(posed=5, robot_simplicity=5, mechanism=3, retention=4, removability=4, tolerance=5, face=2,
                         robustness=2, insertion_force=3))
        grasp = [dict(jaw=KEY_JAW, center=(0, 0, grip_z(SKIN_TOP)), yaw=0.0)]
    else:
        x, y = corner_xy(0)
        info = dict(
            short="Push-in dogs, SMA release, flat face", derived_from="C20", variant="RD", variant_of="R4",
            family="Push only; powered release through the grasp, flat face",
            tagline="R4 with its contact key, spare hold key and override in three corner pockets; the face is clean.",
            principle=(
                "R4's push-in dogs and SMA release with every robot feature flush in a corner pocket: the contact key "
                "(upper-left), a plain hold key (lower-right) and the mechanical override key (lower-left). Pushing "
                "from one corner puts a ~7 N·m tilting moment on the seating, so for the ~40 N push the robot should "
                "use both corner keys (two arms, a centred push), or one arm with the push spread over a slower, "
                "compliant seat. Removal needs only the contact corner."),
            actuation="Install: push (two arms on diagonal corners). Remove: grasp the contact corner, 1 s pulse, lift.",
            install=["Arms 1 and 2 hold the two diagonal corner keys.",
                     "Approach coarsely; the petals steer it in.",
                     "Push evenly to seat (~40 N): the dogs click behind the bosses.", "Release."],
            remove=["Grasp the contact corner key, ~2 A for ~1 s, lift off (~0 N).",
                    "Backup: pull the lower-left override key ~10 mm."],
            arms="2 to push (1 to remove)", actions="2 arms · push (1 arm + 1 s pulse to remove)",
            parts_note="R4's pins, dogs, cables and SMA; three flush corner keys (contact, hold, override); octagonal skin.",
            calc_text="As R4: ~40 N to seat, ~300 N retention, ~2 A for ~1 s to release.",
            pros=pros + ["Flat face."],
            cons=[cons_env, "A one-corner push tilts the panel: two arms to install.", "Three corner pockets in use."],
            variants=["Contact pads on both diagonal keys (either arm can release)."],
            tests=["Seating with a one-arm corner push versus two arms.", "Release temperature margin."],
            ratings=dict(posed=4, robot_simplicity=4, mechanism=3, retention=4, removability=4, tolerance=5, face=5,
                         robustness=2, insertion_force=3))
        cx, cy = corner_xy(2)
        grasp = [dict(jaw=KEY_JAW, center=(x, y, grip_z(F.FLUSH_KEY_Z0)), yaw=corner_yaw(0)),
                 dict(jaw=KEY_JAW, center=(cx, cy, grip_z(F.FLUSH_KEY_Z0)), yaw=corner_yaw(2))]
    info.update(_shared_info(rd, retention="Bevelled dogs", push=40.0, retain=300.0, note="+ (boss-limited, est.)"))
    return Concept(k, f"{k} · {info['short']}", locked, states={"insert": released}, info=info,
                   section=("X", BORES[0], 30.0), grasp=grasp)


# ---------------------------------------------------------------------------------------
TAXONOMY = {
    "R1": dict(actuation="Grasp = actuation: wrist twist", input="Centre key (on a bearing)"),
    "R1-RD": dict(actuation="Hold + actuate (second arm)", input="Corner drive key"),
    "R2": dict(actuation="Hold + actuate (second arm)", input="Key on each bore cam"),
    "R2-RD": dict(actuation="Hold + actuate (second arm)", input="Two corner drive keys (two cams each)"),
    "R3": dict(actuation="Grasp = actuation: squeeze", input="Centre squeeze tabs"),
    "R3-RD": dict(actuation="Grasp = actuation: squeeze", input="Corner squeeze tabs"),
    "R4": dict(actuation="Push only (powered release)", input="Centre contact key"),
    "R4-RD": dict(actuation="Push only (powered release)", input="Corner contact key"),
}
RETENTION_NAME = {"Cam dogs": "Cam-driven dogs (positive both ways)", "Pin dogs": "Spring dogs, rigid in the load direction",
                  "Bevelled dogs": "Bevelled spring dogs, rigid in the load direction"}


def _shared_info(rd: bool, retention: str, push: float, retain: float, note: str) -> dict:
    return dict(
        retention_part=retention,
        capture=("About ±27 mm along each diagonal from the petals' 45° funnels (they enter the 215 mm face window); their "
                 "straight sections bring it to ±2.5 mm before the pins touch the bosses (rev C petals, checked in the "
                 "Newton contact sim), then ±0.2 mm from the round datum + diamond pins; the relieved pins float ±0.6 mm."),
        voxel_interface="4 × Ø20 boss bores only: feet on the boss tops, pins in the bores, dogs under the boss end faces. "
                        "Petals guide in the open face window and carry no load once seated.",
        face=("Flat: all robot features flush in corner pockets" + (" and edge notches" if False else "")) if rd
             else "Keys stand 12 mm proud on the skin",
        summary=dict(push_N=push, retain_N=retain, force_note=note),
    )


FALLBACK = {"R1": "cams are driven both ways: twist back harder (A7 has ~40x the torque needed)",
            "R2": "each cam (R2) or cam pair (R2-RD) has its own key: work a stuck one alone, the rest still release",
            "R3": "squeeze harder; the cable yoke can also be pulled through the skin by a tool",
            "R4": "mechanical override key pulls the same yoke (~25 N, 10 mm)"}
BUILDERS = {"R1": lambda: build_r1(False), "R1-RD": lambda: build_r1(True), "R2": lambda: build_r2(False),
            "R2-RD": lambda: build_r2(True), "R3": lambda: build_r3(False), "R3-RD": lambda: build_r3(True),
            "R4": lambda: build_r4(False), "R4-RD": lambda: build_r4(True)}
ORDER = list(BUILDERS)


def build(key_: str) -> Concept:
    c = BUILDERS[key_]()
    c.info["fallback"] = FALLBACK[key_.split("-")[0]]
    c.info["taxonomy"] = dict(TAXONOMY[key_], retention=RETENTION_NAME[c.info["retention_part"]],
                              face="Flat face (RD)" if c.info["variant"] == "RD" else "Keys on the face")
    return c
