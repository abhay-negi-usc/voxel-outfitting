"""Down-select screen: every panel concept from round 1 (C1-C26) against the rules that came out of the
design review of 2026-12-09. Verdicts: "pass", "partly", "fail"."""
from __future__ import annotations

RULES = [
    ("load", "Intended attachment points only",
     "Loads go only into the four boss bores and boss end faces (where a screw would go). The voxel is a "
     "metamaterial: clamping or hooking its bars and struts changes the very properties that make it a unit."),
    ("rigid", "Rigid in the load direction",
     "Retention is a positive form fit that service loads cannot open. No snaps, detents, friction or pressure that "
     "only hold because the robot's push or pull is much larger than what the panel sees in service."),
    ("posed", "Well-posed grasp and actuation",
     "The panel's pose in the gripper is known when it locks, and no spring-held actuation DOF carries the panel's "
     "weight (the centre push-plunger problem). Centre twist is acceptable: its axis passes through the centre of "
     "mass, so gravity puts no torque on it."),
    ("reg", "Voxel-centred, four points",
     "Centred on one voxel face, with up to four attachment points, one at the middle of each side. Seam- or "
     "corner-centred panels reach only two (shared) bosses or the truss, and offset the panel grid."),
    ("rev", "Robot-reversible at ~0 N",
     "The robot undoes its own lock and lifts at ~0 N; nothing is pulled through the voxel or worn out."),
]

P, H, F = "pass", "partly", "fail"
# key: ((load, rigid, posed, reg, rev), outcome, note)
SCREEN = {
    "C1": ((P, F, P, P, F), "Dropped", "Printed snaps: retention = pull-off force, through the voxel on every removal."),
    "C2": ((F, F, P, P, F), "Dropped", "Clips the corner struts."),
    "C3": ((P, F, P, P, F), "Dropped", "Ball detents: held only by spring preload."),
    "C4": ((P, P, P, P, H), "Merged into R2",
           "Passes, and is already local actuation at each bore. R2's cams replace the collets: a cam drives the dogs "
           "both ways, a collet needs ~15 N to flex back out."),
    "C5": ((F, P, H, P, P), "Dropped (twist kept in R1)", "Bayonet arms bear on the diamond bars."),
    "C6": ((F, P, P, P, P), "Re-based as R2", "Two-arm hold + turn is kept; the cam arms move from the corner struts into the bores."),
    "C7": ((F, P, P, P, P), "Re-based as R3",
           "Squeeze grasp kept. Its cross-heads bear on the corner strut and the two diamond bars beside each node, "
           "not on the boss itself, so R3 uses C15's dogs in the bores."),
    "C8": ((F, H, F, P, F), "Dropped", "Hooks the bottom strut; tilt-slide-swing path; snap pin pulled to remove."),
    "C9": ((F, F, P, P, F), "Dropped", "Spring-steel clips on the diamond bars."),
    "C10": ((P, F, P, P, P), "Dropped", "Elastomer sleeves: retention depends on preload that creeps."),
    "C11": ((H, F, P, P, F), "Dropped", "Adhesive: creeps, not removable by the robot."),
    "C12": ((F, P, F, P, H), "Dropped", "Spring-cocked spider on the bars, fired by the push."),
    "C13": ((P, F, P, P, F), "Dropped", "Friction plugs pulled through the bores."),
    "C14": ((F, P, F, P, H), "Dropped", "Centre push-push plunger; bolts under the corner struts."),
    "C15": ((P, P, P, P, P), "Carried forward as R3", "Squeeze tabs + bore dogs; the user's pick of the spring options."),
    "C16": ((F, P, F, P, H), "Dropped", "Slam bolts under the struts; centre release plunger."),
    "C17": ((F, F, P, P, F), "Dropped", "Integral skin tongues on the diamond bars."),
    "C18": ((F, P, P, P, H), "Dropped", "Servo bayonet on the diamond bars; battery on the panel."),
    "C19": ((P, P, H, P, P), "Carried forward as R1", "Centre twist through the CoM; cams positive both ways."),
    "C20": ((P, P, P, P, H), "Carried forward as R4", "Push-in bore dogs, SMA release through the grasp."),
    "C21": ((F, P, P, P, P), "Dropped (two-arm idea kept in R2)", "Draw hooks under the corner struts."),
    "C22": ((P, F, P, P, P), "Dropped", "Bladders: a leak releases the panel."),
    "C23": ((F, F, P, P, H), "Dropped", "Skin tongues on the bars; release tool."),
    "C24": ((P, P, H, F, P), "Folded into R1", "Same cams on a seam: only two bosses, shared with the neighbour."),
    "C25": ((P, P, P, F, H), "Folded into R4", "Same dogs on a seam: only two bosses."),
    "C26": ((F, P, H, F, P), "Dropped", "Corner spider on the diamond bars of four voxels."),
}


def survivors() -> list[str]:
    return [k for k, (v, *_rest) in SCREEN.items() if all(x != F for x in v)]
