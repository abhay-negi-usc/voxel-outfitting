"""Reversibility audit: how each panel concept comes off again, done by the robot.

Every concept is rated on what removal costs the robot, what it costs the voxel, and what it
costs the panel. The score replaces the old 'removability' rating in the comparison:

  5  robot-only, ~0 N through the voxel, nothing that wears, 10,000+ cycles
  4  robot-only and low voxel load, but a wear part, a dependency (battery, air, tool) or
     a state that needs checking; ~1,000 cycles
  3  pull-off through stiff nodes or with metal springs; the voxel takes the full retention
     load every removal; hundreds of cycles
  2  pull-off that loads slender members or wears plastic/elastomer; tens of cycles
  1  not removable by the robot without destroying something

Values are approximate, concept-level estimates (like the force numbers), meant for ranking.
voxel_load_N = peak load pushed through the voxel frame during a removal.
"""
from __future__ import annotations

REV: dict[str, dict] = {
    "C1": dict(steps="Pull the handle straight off", actions=1, voxel_load_N=100, life="~100",
               wear="PETG barbs round off and creep", verify="Force drop as the barbs pass",
               fallback="Pull harder; worst case the barbs shear (reprint the feet)", score=3),
    "C2": dict(steps="Pull straight off", actions=1, voxel_load_N=75, life="~50",
               wear="Printed clip lips; the slender struts are bent each time", verify="Force drop",
               fallback="Pull harder (risk to the struts)", score=2),
    "C3": dict(steps="Pull straight off", actions=1, voxel_load_N=100, life="~500",
               wear="Steel balls polish and round the PLA bore edge", verify="Force drop",
               fallback="Pull harder", score=3),
    "C4": dict(steps="Arm 2 pulls 4 plungers up, then lift", actions=5, voxel_load_N=15, life="~1,000",
               wear="Collet legs flex lightly at every install", verify="Plunger heights (D415)",
               fallback="Plungers can be pulled one at a time by either arm", score=4),
    "C5": dict(steps="Grasp, twist A7 −15°, lift", actions=2, voxel_load_N=0, life="10,000+",
               wear="Acetal wedge pads (slow)", verify="Detent click + A7 torque", fallback="Manual twist", score=5),
    "C6": dict(steps="Arm 2 turns 4 knobs back 90°, then lift", actions=5, voxel_load_N=0, life="10,000+",
               wear="Catalogue latches (rated for many cycles)", verify="Knob angles (D415)",
               fallback="Knobs turn by hand", score=5),
    "C7": dict(steps="Grasp (squeeze the tabs), lift", actions=1, voxel_load_N=0, life="10,000+",
               wear="Compression springs (long life)", verify="Tab gap / jaw width", fallback="Squeeze by hand", score=5),
    "C8": dict(steps="Unsnap the far edge, swing up, slide back 9 mm, lift", actions=3, voxel_load_N=25,
               life="~100", wear="One PETG snap pin", verify="Path force profile",
               fallback="Pull the snap edge harder", score=3),
    "C9": dict(steps="Pull straight off", actions=1, voxel_load_N=65, life="~1,000",
               wear="Steel bows scrape the PLA diamond bars", verify="Force drop",
               fallback="Pull harder (bars take the load)", score=3),
    "C10": dict(steps="Flip 4 cam levers back, then lift", actions=5, voxel_load_N=0, life="~1,000",
                wear="Urethane sleeves take a compression set", verify="Lever positions (D415)",
                fallback="Levers flip by hand", score=4),
    "C11": dict(steps="Not robot-removable: cut or peel the tape, clean the voxel", actions=0, voxel_load_N=200,
                life="single use", wear="Tape destroyed; residue left on the voxel", verify="–",
                fallback="Manual removal with a wire saw and solvent", score=1),
    "C12": dict(steps="Twist the reset knob −15° (re-cocks the spring), lift", actions=2, voxel_load_N=0,
                life="~1,000", wear="Torsion spring + catch", verify="Knob angle + torque",
                fallback="Manual reset", score=4),
    "C13": dict(steps="Pull straight off", actions=1, voxel_load_N=120, life="~20",
                wear="TPU ribs tear and abrade", verify="Force drop", fallback="Pull harder; replace plugs", score=2),
    "C14": dict(steps="Push the handle again (click), lift", actions=2, voxel_load_N=10, life="~1,000",
                wear="Heart-cam track", verify="Handle height (D415) — state can be ambiguous",
                fallback="Push again if the click was missed", score=4),
    "C15": dict(steps="Grasp (squeeze the tabs), lift", actions=1, voxel_load_N=0, life="10,000+",
                wear="Cables and dog springs (long life)", verify="Tab gap / jaw width", fallback="Squeeze by hand",
                score=5),
    "C16": dict(steps="Pull the handle (bolts retract), keep pulling", actions=1, voxel_load_N=30, life="~1,000",
                wear="Bolts slide out under ~30 N on the struts; cables stretch", verify="Handle travel",
                fallback="Pull harder on the handle", score=4),
    "C17": dict(steps="Pull straight off", actions=1, voxel_load_N=60, life="~1,000",
                wear="Tongues scrape the PLA bars; tongue root fatigue", verify="Force drop",
                fallback="Pull harder", score=3),
    "C18": dict(steps="BLE 'unlock', then lift", actions=1, voxel_load_N=0, life="10,000+",
                wear="Servo gears; battery must be charged", verify="BLE status + seat switch",
                fallback="Dead battery = locked panel (needs a manual override)", score=4),
    "C19": dict(steps="Grasp, twist A7 −90°, lift", actions=2, voxel_load_N=0, life="10,000+",
                wear="None significant (cams drive the dogs both ways)", verify="Crank angles (D415) + A7 torque",
                fallback="Turn the handle by hand", score=5),
    "C20": dict(steps="Grasp (contacts close), 1 s current pulse, lift", actions=1, voxel_load_N=0, life="10,000+",
                wear="SMA actuator (long life at low strain); contacts", verify="Actuator current + jaw/handle force",
                fallback="Pull-ring on the cable yoke as a manual override", score=5),
    "C21": dict(steps="Lift 4 levers (grasp each knob), then lift", actions=5, voxel_load_N=0, life="10,000+",
                wear="None significant (over-centre toggles)", verify="Lever positions (D415)",
                fallback="Levers lift by hand", score=5),
    "C22": dict(steps="Grasp (nozzle docks), vent ~2 s, lift", actions=1, voxel_load_N=0, life="~1,000",
                wear="Bladder ageing; a leak loosens the panel", verify="Line pressure",
                fallback="Puncture the bladders", score=4),
    "C23": dict(steps="Fetch the key, press it on, lift (panel comes away in the key)", actions=3,
                voxel_load_N=0, life="~1,000", wear="Tongues flex (no bar scraping)", verify="Key catch + press force",
                fallback="Pull straight off like C17 (~60 N)", score=4),
    "C24": dict(steps="Grasp, twist A7 −90°, lift", actions=2, voxel_load_N=0, life="10,000+",
                wear="None significant (gear-driven cams, both ways)", verify="Handle angle + A7 torque",
                fallback="Turn the handle by hand", score=5),
    "C25": dict(steps="Grasp (contacts close), 1 s current pulse, lift", actions=1, voxel_load_N=0, life="10,000+",
                wear="SMA actuator (long life at low strain); contacts", verify="Actuator current + handle force",
                fallback="Pull-ring on the cable yoke as a manual override", score=5),
    "C26": dict(steps="Grasp, twist A7 +21° back to the seams, lift", actions=2, voxel_load_N=0, life="10,000+",
                wear="Acetal wedge pads (slow)", verify="Detent click + A7 torque", fallback="Manual twist", score=5),
}

# reversible approaches investigated and set aside for this voxel (PLA, open frame, as-is)
RULED_OUT = [
    ("Switchable / electro-permanent magnets", "The voxel is PLA: nothing ferrous to hold, and the voxel stays as-is."),
    ("Hook-and-loop or 3M Dual Lock", "Needs a mating strip bonded to the voxel (a voxel modification); peel strength drops with cycles."),
    ("Gecko-type dry adhesive", "Only ~5 mm-wide bar tops to stick to, and printed PLA is too rough: a few newtons, less than the panel's weight with margin."),
    ("Debond-on-demand or hot-melt adhesive", "Electrically debondable adhesives are single-use; hot-melts release near 60 °C, where the PLA voxel softens too."),
    ("Suction cups", "The face is an open lattice with no sealing surface."),
    ("Self-tapping screws into the bosses", "Reversible only ~5–10 times before the PLA threads strip; C19's cams give the same positive clamp with no threads."),
]


def score(key: str) -> int:
    return REV[key]["score"]
