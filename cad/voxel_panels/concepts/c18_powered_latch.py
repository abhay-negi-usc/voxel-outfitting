"""C18 - Powered latch: an on-board micro-servo turns the bayonet spider (seat switch + BLE).

C5's spider, but driven by a small servo through a pinion and a ring gear on the hub, powered by
two 18650 cells and an ESP32-class board. A seat microswitch tells the controller the panel is
down; it then drives the arms 15 deg under the diamond bars and reports 'locked' over BLE. The
robot only places the panel and releases it; removal is a wireless 'unlock', then lift."""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Rot

from ..common import C_COTS, Concept, HANDLE_JAW, Part, Z_SHEET_BOT, Z_SHEET_TOP, common_parts, handle_center_z
from ._joins import override_key
from ._shared import capture_range, locating_feet
from .c5_twist_lock import ARM_T, DTHETA, THETA_INS, Z_ARM_TOP, spider, static_parts

C_ELEC, C_PCB, C_BATT = "#2c3e50", "#1e8449", "#2471a3"
SERVO_ANG, BATT_ANG, PCB_ANG = 70.0, 160.0, 250.0
# rev B mechanical override: a cable wound on a drum under the hub, over an idler, up to a pull key on the skin
R_DRUM, Z_DRUM = 26.0, (-12.8, -8.8)
R_IDLER, ANG_IDLER = 48.0, 272.5        # free sector between the PCB and arm 4's sweep
Z_CABLE = sum(Z_DRUM) / 2
OVR_PULL_MM = math.radians(DTHETA) * R_DRUM          # ~6.8 mm of pull turns the arms back 15 deg


def polar(r, ang_deg, z=0.0):
    a = math.radians(ang_deg)
    return Pos(r * math.cos(a), r * math.sin(a), z) * Rot(0, 0, ang_deg)


def rotor(theta: float) -> list[Part]:
    sp, pads = spider(theta)
    zt = Z_ARM_TOP - ARM_T
    ring = Pos(0, 0, Z_ARM_TOP - ARM_T / 2) * (Cylinder(31, ARM_T) - Cylinder(27.5, ARM_T + 1))
    shaft = Pos(0, 0, (zt + Z_SHEET_BOT) / 2) * Cylinder(6.0, Z_SHEET_BOT - zt)
    return [Part("Twist spider (waterjet 3 mm)", sp, "Al 6061-T6", "machined", "#c8c8cc", explode=-30),
            Part("Wedge pads", pads, "Acetal", "machined", "#e5e5e5", explode=-30, intended_contact=True),
            Part("Ring gear (on hub)", Rot(0, 0, theta) * ring, "Acetal", "machined", "#d4ac0d", explode=-30),
            Part("Stub shaft Ø12", shaft, "Al 6061-T6", "machined", "#9aa0a6", explode=-10)]


def electronics() -> list[Part]:
    pinion = polar(37, SERVO_ANG, Z_ARM_TOP - ARM_T / 2) * Cylinder(6, ARM_T)
    servo = polar(45, SERVO_ANG, -23.5) * Box(23, 12.5, 29)
    bracket = polar(58, SERVO_ANG, (Z_SHEET_BOT - 40) / 2) * Box(2.5, 28, Z_SHEET_BOT + 40)
    bracket = bracket + polar(46, SERVO_ANG, -39) * Box(26, 28, 2.5)
    holder = polar(62, BATT_ANG, -23) * Box(42, 70, 22)
    cells = polar(62, BATT_ANG, -23) * (Pos(-10, 0, 0) * Rot(90, 0, 0) * Cylinder(9.25, 65) +
                                        Pos(10, 0, 0) * Rot(90, 0, 0) * Cylinder(9.25, 65))
    post = polar(62, BATT_ANG, (Z_SHEET_BOT - 12) / 2) * Box(8, 8, Z_SHEET_BOT + 12)
    pcb = polar(62, PCB_ANG, 1.8) * Box(52, 28, 1.6)
    chips = polar(62, PCB_ANG, 3.2) * (Pos(-12, 0, 0) * Box(18, 16, 1.2) + Pos(12, 4, 0) * Box(10, 8, 1.2))
    switch = Pos(14, 108, 2.0) * Box(12, 6, 4)          # beside foot 2, lever reaches over the strut
    lever = Pos(14, 114, 0.6) * Box(8, 6, 0.8)
    return [Part("Pinion", pinion, "Acetal", "cots", "#d4ac0d", explode=-30),
            Part("Micro servo (MG90-class)", servo, "Electronics", "cots", C_ELEC, explode=-40),
            Part("Servo bracket", bracket, "Al 6061-T6", "machined", "#9aa0a6", explode=-40),
            Part("2 × 18650 cells + holder", holder + cells, "Electronics", "cots", C_BATT, explode=-40),
            Part("Battery post", post, "PETG (FDM)", "fdm", "#4fa3a5", explode=-40),
            Part("Controller board (ESP32-class, BLE)", pcb + chips, "Electronics", "cots", C_PCB, explode=-25),
            Part("Seat microswitch", switch + lever, "Electronics", "cots", C_COTS, explode=-25,
                 intended_contact=True)]


def override_parts() -> list[Part]:
    """Unpowered unlock the 2F-85 can do: pull the key ~7 mm, the cable unwinds the drum 15 deg (arms open)."""
    a_i = math.radians(ANG_IDLER)
    xi, yi = R_IDLER * math.cos(a_i), R_IDLER * math.sin(a_i)
    phi = math.radians(ANG_IDLER) + math.acos(R_DRUM / R_IDLER)          # tangent point on the drum
    xc, yc = R_DRUM * math.cos(phi), R_DRUM * math.sin(phi)
    L = math.hypot(xi - xc, yi - yc)
    run = Pos((xi + xc) / 2, (yi + yc) / 2, Z_CABLE) * Rot(0, 0, math.degrees(math.atan2(yi - yc, xi - xc))) * \
        Box(L, 1.5, 1.5)
    rise = Pos(xi, yi, (Z_CABLE + Z_SHEET_BOT) / 2) * Cylinder(0.75, Z_SHEET_BOT - Z_CABLE)
    drum = Pos(0, 0, sum(Z_DRUM) / 2) * (Cylinder(R_DRUM, Z_DRUM[1] - Z_DRUM[0]) - Cylinder(6.0, 10))
    drum = drum - Pos(0, 0, Z_CABLE) * (Cylinder(R_DRUM + 1, 1.6) - Cylinder(R_DRUM - 1.0, 1.6))   # cable groove
    idler = Pos(xi, yi, Z_CABLE) * Cylinder(3.0, 4.0) + \
        Pos(xi + 4.5 * math.cos(a_i), yi + 4.5 * math.sin(a_i), (Z_CABLE - 2 + Z_SHEET_BOT) / 2) * \
        Box(2.0, 6.0, Z_SHEET_BOT - Z_CABLE + 2)
    key = override_key(xi, yi, yaw=0.0)
    key[1] = Part("Override cable (steel)", key[1].shape + run + rise, "Steel", "cots", "#2b2b2b", explode=-8)
    return [Part("Override drum (on hub)", drum, "Al 6061-T6", "machined", "#9aa0a6", explode=-30),
            Part("Override idler + post", idler, "Stainless", "cots", C_COTS, explode=-30)] + key


def build() -> Concept:
    a_i = math.radians(ANG_IDLER)
    base = common_parts(feet=False, extra_holes=[(R_IDLER * math.cos(a_i), R_IDLER * math.sin(a_i), 4.0)]) + \
        locating_feet(length=18.0) + override_parts()
    # rev B: the steel wave spring is back, so the clamp preload is carried by metal (thrust washer stays out)
    statics = [p for p in static_parts() if not p.name.startswith("Thrust washer")]
    locked = base + statics + electronics() + rotor(THETA_INS + DTHETA)
    insert = base + statics + electronics() + rotor(THETA_INS)
    info = dict(
        short="Powered latch (servo + BLE)",
        family="Powered (on-board actuator)",
        tagline="Place and let go: a seat switch wakes an on-board servo that turns the bayonet arms under the bars.",
        principle=(
            "This is C5's laser-cut spider with a small servo turning it instead of the robot's wrist. "
            "The servo hangs below the sheet in a sector the arms never sweep and drives a pinion on an "
            "acetal ring gear fixed to the hub. Two 18650 cells and an ESP32-class board sit on the "
            "underside. A microswitch near one foot closes when the panel seats; the controller then "
            "turns the arms 15° under the diamond bars and reports 'locked' over BLE, so the robot "
            "knows. Removal is a BLE 'unlock' (arms back to the insertion angle), then lift. The carry "
            "handle is fixed. A steel wave spring under the hub carries the clamp preload, so the PLA bars are not "
            "left holding a wedge interference. If the cells are flat or the servo or firmware has failed, the robot "
            "has a purely mechanical override: a red pull key (a standard 31 mm grasp key) on the skin is tied to a "
            "steel cable that runs over an idler and wraps a drum under the hub. Pulling the key ~7 mm unwinds the "
            "drum 15° and swings the arms back to the insertion angle (back-driving the unpowered metal-gear "
            "servo); the panel then lifts off by its handle."),
        actuation="Place → release. Lock happens on board. Removal: BLE command, then lift.",
        install=["Grasp the fixed handle; approach; pilot noses locate the panel.",
                 "Seat the panel (~10 N); the seat switch closes.",
                 "The controller drives the servo 15° (~0.5 s) and reports 'locked' over BLE.",
                 "Release and retract once the BLE status confirms."],
        remove=["Send 'unlock' over BLE (arms back to the insertion angle), grasp the handle, lift.",
                "No BLE reply or no motion: grasp the red override key, pull ~7 mm (~60 N), release, then lift by the handle."],
        arms="1",
        parts_note="Spider + ring gear, servo + pinion + bracket, 2 × 18650 + holder, controller board, seat switch, housing, wave spring, override drum + idler + cable + pull key, 4 feet.",
        calc=dict(seat_N=10.0, servo_Nm=0.2, retain_N=150.0, override_pull_N=60.0,
                  override_pull_mm=round(OVR_PULL_MM, 1)),
        calc_text=("Rough sizing: seating ~10 N. Turning the spider against the wedge-pad friction needs "
                   "~0.5 N·m at the hub; a ~5:1 pinion/ring ratio lets an MG90-class servo (~0.2 N·m) do it. "
                   "A lock or unlock is a fraction of a watt-second, so two cells last thousands of cycles. "
                   "Retention is the same as C5: roughly 150 N, set by the frame bars; the wave spring's ~20 N preload "
                   "follows any bar creep instead of being lost. Override: ~0.5 N·m of pad friction plus ~1 N·m to "
                   "back-drive the unpowered servo through 5:1, on a 26 mm drum, is roughly 60 N over ~7 mm at the key."),
        capture=f"About ±{capture_range(18.0):.1f} mm (pilot noses), then ~2 mm arm-to-window margin as for C5.",
        pros=["Simplest robot program possible: place and let go; no twist, squeeze or second arm.",
              "Lock state is reported, not inferred (BLE), which helps autonomy and verification.",
              "Can re-lock, unlock or report a fault remotely; the panel could also carry sensors."],
        cons=["Batteries, charging, electronics and firmware in every panel.",
              "Flat cells or a dead servo need the mechanical override (pull key): slower, ~60 N pull, but no human.",
              "Same diamond-bar loading and window margin as C5."],
        variants=["Shape-memory-alloy wire actuator (silent, no gears).",
                  "Power and command through gripper fingertip contacts instead of a battery and BLE.",
                  "Solenoid-released spring latch (C12 with an electric trigger)."],
        tests=["Servo torque margin at lock.", "Battery life and BLE reliability inside a metal lattice.",
               "Override pull force with the servo unpowered; servo gear wear after override pulls."],
        revision=("Rev B: a 2F-85-pullable override key on a cable drum unlocks the spider with no power, and the steel "
                  "wave spring is restored to carry the preload, removing the dead-battery lockout (F11) and "
                  "printed-preload creep (F7)."),
        ratings=dict(robot_simplicity=5, insertion_force=5, retention=4, removability=5,
                     tolerance=3, parts=1, robustness=3, bar_loading=2),
    )
    grasp = [dict(jaw=HANDLE_JAW, center=(0, 0, handle_center_z()), yaw=0)]
    return Concept("C18", "C18 · Powered latch (servo + BLE)", locked, states={"insert": insert}, info=info,
                   section=("Y", (110.0, -24.3), 16.0, -45.0), grasp=grasp, sweep_state="insert")
