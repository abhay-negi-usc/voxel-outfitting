"""How the panel-fastening concepts are categorised. Add a new concept here when you add it.

Four independent axes:
  actuation  - what the robot has to do to lock it (the axis that matters most for the cell)
  retention  - what physically holds the panel on
  feature    - which voxel feature carries the load
  removal    - how it comes off again
  registration - where the panel sits on the lattice: one voxel, a seam (2 voxels) or a corner (4)
"""
from __future__ import annotations

AXES: dict[str, dict[str, str]] = {
    "actuation": {
        "Push only": "The robot only pushes the panel on (and pulls it off).",
        "Grasp / release only": "The carrying grasp itself locks and unlocks; no extra motion.",
        "Push + wrist twist": "Seat, then one wrist rotation locks it.",
        "Push + per-element locks": "Seat, then lock each fastener with a small push or lever flip.",
        "Tilt, slide and swing": "A planned Cartesian path does the locating and locking.",
        "Second arm turns hardware": "Arm 1 holds while arm 2 operates catalogue fasteners.",
        "Push and hold (dwell)": "Press and hold while an adhesive bonds.",
        "Powered (on-board actuator)": "An actuator on the panel locks it; the robot only places it.",
        "Place + inflate (air via the grasp)": "A fingertip nozzle docks on the handle; the robot inflates to lock.",
    },
    "retention": {
        "Elastic snap (printed)": "Printed cantilevers flex and spring back behind a voxel feature.",
        "Metal spring snap / detent": "Steel springs (catalogue or formed) snap over a voxel edge.",
        "Spring-held positive lock": "Springs drive rigid latches under the frame; pulling can't back-drive them.",
        "Positive lock (robot-set)": "The robot moves rigid parts into a blocking position.",
        "Hook + snap (hybrid)": "A rigid hook on one edge and a snap on the other.",
        "Friction / expansion": "An elastomer is squeezed so it grips and bulges.",
        "Adhesive bond": "Pressure-sensitive tape bonds to the flat face.",
        "Positive lock (powered)": "A motor on the panel moves rigid latches into place.",
        "Over-centre clamp (preloaded)": "A toggle linkage passes dead centre: preloaded and self-holding.",
        "Pneumatic expansion": "Air pressure bulges a bladder behind a voxel feature.",
    },
    "feature": {
        "Boss bores": "The four Ø20 bores (load goes into the stiff corner nodes).",
        "Corner struts": "The short 5 × 5 struts beside each boss.",
        "Diamond bars": "The long 5 × 5 frame bars, engaged near their nodes.",
        "Struts + bores": "A strut on one edge, bores elsewhere.",
        "Flat face": "Whatever is coplanar under the feet.",
    },
    "removal": {
        "Pull off": "A straight pull overcomes the retention, so the voxel takes the full pull-off load and the snaps wear.",
        "Reverse the lock motion": "The robot undoes its own locking motion (twist back, lift levers, grasp), then lifts at ~0 N.",
        "Separate release trigger": "A different action (pull the handle, push again, reset twist) frees it, then ~0 N lift.",
        "Powered release (electric / air)": "A command, current pulse or vent releases it, then ~0 N lift.",
        "Release tool": "A robot-carried tool frees the retention, then ~0 N lift.",
        "Permanent": "Not removable by the robot without destroying the bond.",
    },
    "registration": {
        "Voxel-centred": "Centred on one voxel face; the panel grid matches the voxel grid.",
        "Seam-centred (2 voxels)": "Straddles the seam between two voxels; grips both and ties them together.",
        "Corner-centred (4 voxels)": "Centred where four voxels meet; grips all four and ties the corner.",
    },
}

ASSIGN: dict[str, dict[str, str]] = {
    "C1": dict(actuation="Push only", retention="Elastic snap (printed)", feature="Boss bores", removal="Pull off"),
    "C2": dict(actuation="Push only", retention="Elastic snap (printed)", feature="Corner struts", removal="Pull off"),
    "C3": dict(actuation="Push only", retention="Metal spring snap / detent", feature="Boss bores", removal="Pull off"),
    "C4": dict(actuation="Push + per-element locks", retention="Positive lock (robot-set)", feature="Boss bores",
               removal="Reverse the lock motion"),
    "C5": dict(actuation="Push + wrist twist", retention="Positive lock (robot-set)", feature="Diamond bars",
               removal="Reverse the lock motion"),
    "C6": dict(actuation="Second arm turns hardware", retention="Positive lock (robot-set)", feature="Corner struts",
               removal="Reverse the lock motion"),
    "C7": dict(actuation="Grasp / release only", retention="Spring-held positive lock", feature="Diamond bars",
               removal="Reverse the lock motion"),
    "C8": dict(actuation="Tilt, slide and swing", retention="Hook + snap (hybrid)", feature="Struts + bores",
               removal="Pull off"),
    "C9": dict(actuation="Push only", retention="Metal spring snap / detent", feature="Diamond bars", removal="Pull off"),
    "C10": dict(actuation="Push + per-element locks", retention="Friction / expansion", feature="Boss bores",
                removal="Reverse the lock motion"),
    "C11": dict(actuation="Push and hold (dwell)", retention="Adhesive bond", feature="Flat face", removal="Permanent"),
    "C12": dict(actuation="Push only", retention="Spring-held positive lock", feature="Diamond bars",
                removal="Separate release trigger"),
    "C13": dict(actuation="Push only", retention="Friction / expansion", feature="Boss bores", removal="Pull off"),
    "C14": dict(actuation="Push only", retention="Positive lock (robot-set)", feature="Corner struts",
                removal="Separate release trigger"),
    "C15": dict(actuation="Grasp / release only", retention="Spring-held positive lock", feature="Boss bores",
                removal="Reverse the lock motion"),
    "C16": dict(actuation="Push only", retention="Spring-held positive lock", feature="Corner struts",
                removal="Separate release trigger"),
    "C17": dict(actuation="Push only", retention="Metal spring snap / detent", feature="Diamond bars",
                removal="Pull off"),
    "C18": dict(actuation="Powered (on-board actuator)", retention="Positive lock (powered)",
                feature="Diamond bars", removal="Powered release (electric / air)"),
    "C19": dict(actuation="Push + wrist twist", retention="Positive lock (robot-set)", feature="Boss bores",
                removal="Reverse the lock motion"),
    "C20": dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                removal="Powered release (electric / air)"),
    "C21": dict(actuation="Push + per-element locks", retention="Over-centre clamp (preloaded)",
                feature="Corner struts", removal="Reverse the lock motion"),
    "C22": dict(actuation="Place + inflate (air via the grasp)", retention="Pneumatic expansion",
                feature="Boss bores", removal="Powered release (electric / air)"),
    "C23": dict(actuation="Push only", retention="Metal spring snap / detent", feature="Diamond bars",
                removal="Release tool"),
    "C24": dict(actuation="Push + wrist twist", retention="Positive lock (robot-set)", feature="Boss bores",
                removal="Reverse the lock motion", registration="Seam-centred (2 voxels)"),
    "C25": dict(actuation="Push only", retention="Spring-held positive lock", feature="Boss bores",
                removal="Powered release (electric / air)", registration="Seam-centred (2 voxels)"),
    "C26": dict(actuation="Push + wrist twist", retention="Positive lock (robot-set)", feature="Diamond bars",
                removal="Reverse the lock motion", registration="Corner-centred (4 voxels)"),
}
for _a in ASSIGN.values():
    _a.setdefault("registration", "Voxel-centred")

AXIS_LABEL = {"actuation": "Robot actuation", "retention": "Retention principle",
              "feature": "Voxel feature", "removal": "Removal", "registration": "Lattice registration"}


def group_order() -> list[str]:
    return list(AXES["actuation"])
