"""Failure-mode study: shared taxonomy, rating scales and risk rules.

Every design (panels C1-C26, single-voxel boxes B1-B7, 3 x 2 boxes M1-M6) is rated against the
same failure-mode FAMILIES, so a mode that appears in several designs lands in one family and can be
compared and fixed once. Per-design entries live in failure/data/*.json (schema in SCHEMA below).

Concept-level FMEA: 1-5 scales, approximate, meant for ranking and for choosing what to redesign.
Operating context: Earth lab demonstration with the real robot (2 x iiwa 14 + 2F-85 + D415 on a
Super Mega Bot base), indoor ambient; lunar exposure is rated separately in family F15 only.
"""
from __future__ import annotations

# id -> (phase, short name, what goes wrong, typical causes, how the robot could notice, generic fixes)
FAMILIES: dict[str, dict] = {
    "F1": dict(phase="Install", name="Capture failure / jam on insertion",
               what="The locators do not find their bores or wedge part-way in; the insertion stalls or needs a retry.",
               causes="Base + arm + D415 pose error larger than the lead-in capture; short or blunt lead-ins; tight "
                      "fits; several rigid pins that must all line up; yaw error on long panels.",
               detect="F/T force rise before the expected travel, A7 torque, stalled Cartesian progress.",
               fixes="Longer cone lead-ins, one primary locator + relieved secondaries, floating/compliant pins, "
                     "search-and-insert routine with force feedback."),
    "F2": dict(phase="Install", name="Partial or false lock",
               what="The joint looks installed but a snap, dog, cam or latch has not fully engaged.",
               causes="Seating stops short (friction, debris), cam turned short of its detent, dog held back by a burr, "
                      "no positive end-of-travel feature, no indicator the robot can read.",
               detect="Only if the design gives a click/torque signature or a visible state flag; else a pull test.",
               fixes="Over-centre or detented end positions, visible state flags under the D415, "
                     "post-install pull/twist verification step."),
    "F3": dict(phase="Install / remove", name="Grasp loss or grasp-key overload",
               what="The part slips, rotates or drops in the 2F-85, or the grasp key / its mount breaks.",
               causes="Moment from an offset CoM, twist torque through the key, insertion force through a small key, "
                      "FDM key in shear, key placed far from the stiff structure.",
               detect="Jaw width change, F/T mismatch, D415 pose drift.",
               fixes="Key on stiff structure near the CoM, metal insert or bonded key root, two-arm carry for heavy parts."),
    "F4": dict(phase="Install", name="Over-constraint with lattice error",
               what="Several rigid locators across bosses or voxels fight the real (imperfect) lattice; parts preload, "
                    "crack or will not all engage.",
               causes="Multi-voxel registration (seam, corner, 3 x 2), round pins in more than one bore, voxel pitch "
                      "and flatness error, thermal growth of a long part.",
               detect="Insertion force much higher than nominal, one locator not seated (hidden).",
               fixes="Exact constraint: one round pin + one slot (diamond) + float elsewhere; floating dog modules; "
                     "compliant mounts."),
    "F5": dict(phase="Install / remove", name="Actuation load beyond the mobile robot",
               what="Push-in, pull-off, twist or latching load is too high for an arm on a wheeled base and a light "
                    "lattice: the base slides, the voxel deflects or the arm hits a limit.",
               causes="High snap / detent forces, pull-off removal, preloaded latches, friction locks.",
               detect="F/T and base odometry; arm torque limits.",
               fixes="Zero-force insertion with a separate locking motion (twist, second arm, trigger), "
                     "react loads inside the part (squeeze), lower detent forces."),
    "F6": dict(phase="Install / remove", name="Two-arm coordination failure",
               what="A design that needs one arm to hold or trigger while the other acts fails when the arms are "
                    "out of step, out of reach, or one arm is busy.",
               causes="Bimanual release/latch steps, reach to far-side features, timing of hold vs actuate.",
               detect="Usually immediate (motion fails), but recovery is awkward.",
               fixes="Single-arm actuation through the grasp key; second arm only for carry."),
    "F7": dict(phase="In service", name="Preload loss: polymer creep / relaxation",
               what="Retention or preload provided by a printed (FDM) flexure, snap or friction fit decays over days "
                    "and temperature; the joint loosens without anyone noticing.",
               causes="PETG/PLA under constant strain, warm ambient, print-orientation weakness.",
               detect="Hidden until a pull test or until the part rattles.",
               fixes="Carry preload in metal springs (steel leaf, wave or coil springs) and use plastic only for "
                     "geometry; no sustained plastic strain."),
    "F8": dict(phase="In service", name="Loosening / back-drive under vibration",
               what="A rotary or friction lock walks back under vibration, shocks or load reversal.",
               causes="Cams or twist locks without a detent or over-centre, friction-only retention.",
               detect="Hidden until the part is loose.",
               fixes="Detent or over-centre end positions, self-locking cam angle, positive stops."),
    "F9": dict(phase="In service", name="Overload fracture of the retention element",
               what="The element that carries the part (snap barb, dog, hook, tab, adhesive) breaks under a shock or "
                    "peel load.",
               causes="FDM in shear/peel, small barbs, load path through a thin feature.",
               detect="After the fact.",
               fixes="Metal retention elements, larger bearing areas, load paths into stiff voxel nodes."),
    "F10": dict(phase="Life", name="Wear-out over install/remove cycles",
                what="Snaps, detents, SMA wires, seals, springs or the bore contact wear out; retention and "
                     "release become unreliable after tens to hundreds of cycles.",
                causes="Plastic strain each cycle, sliding steel on PLA bores, SMA fatigue, elastomer wear.",
                detect="Gradual; trend of insertion / release forces.",
                fixes="Hardened or metal contact faces, wear parts as replaceable inserts, lower cycle strain."),
    "F11": dict(phase="Remove", name="Release failure / seized joint",
                what="The robot cannot release the part: the actuator, trigger, tool or power fails, or the joint "
                     "has seized.",
                causes="Single powered release path (SMA, motor, air) with no mechanical backup; lost release tool; "
                       "permanent or adhesive joints; debris-jammed sliders.",
                detect="Immediate (part does not come off) but recovery may need a human.",
                fixes="Mechanical override reachable by the 2F-85, redundant actuators, no permanent joints."),
    "F12": dict(phase="In service", name="Unintended release",
                what="The part releases when it should not: a squeeze tab is bumped, a trigger is pressed by a "
                     "neighbour, heat or a power glitch fires an SMA.",
                causes="Release triggers exposed on the front face, low trigger force, SMA transition near ambient.",
                detect="After the fact.",
                fixes="Recessed or two-motion triggers, trigger force above handling loads, high-temperature SMA, "
                      "lock-out."),
    "F13": dict(phase="Install / remove", name="Damage to the voxel",
                what="Install or removal loads, scraping, or residue damage the voxel bosses, struts or bars, which "
                     "the project must use as-is.",
                causes="Pull-off through slender struts, steel balls or dogs scoring PLA bores, adhesive residue, "
                       "high clamp loads.",
                detect="Late (visible damage).",
                fixes="Load only stiff nodes/bosses, soft or rolling contacts, no adhesives, zero-force release."),
    "F14": dict(phase="In service", name="Thermal effects (lab range)",
                what="Ambient or sun heating softens printed parts, shifts fits through CTE mismatch, or moves an "
                     "SMA towards its transition.",
                causes="PLA/PETG near Tg, Al vs polymer CTE over a long span, low-temperature SMA.",
                detect="Hidden.",
                fixes="Higher-Tg polymers or metal, slots for differential growth, high-As SMA."),
    "F15": dict(phase="Environment (lunar only)", name="Dust, vacuum and thermal extremes (if deployed on the Moon)",
                what="Regolith in sliding interfaces, cold welding of clean metal contacts, lubricant loss, polymer "
                     "outgassing and embrittlement over -170 to +120 °C.",
                causes="Exposed sliders and detents, metal-on-metal sliding, FDM structure, liquid lubricants, "
                       "elastomers (bladders), SMA cooling by radiation only.",
                detect="Hidden until a jam.",
                fixes="Sealed or shrouded mechanisms, dissimilar/coated metal pairs, dry lubricants, space-rated "
                      "polymers; avoid pneumatics and elastomers."),
}

PHASE_ORDER = ["Install", "Install / remove", "In service", "Life", "Remove", "Environment (lunar only)"]

SCALES = {
    "S": {5: "Part falls off or the voxel is damaged",
          4: "Cannot install or cannot remove without a human or a part replacement",
          3: "Needs a retry or fallback action, or retention margin clearly reduced",
          2: "Minor: extra time, small margin loss",
          1: "Negligible"},
    "O": {5: "Expected: about 1 in 10 cycles or certain over the design life",
          4: "Likely: 1 in 10-100 cycles",
          3: "Occasional: 1 in 100-1,000",
          2: "Rare: 1 in 1,000-10,000",
          1: "Remote"},
    "D": {1: "Caught at once by a signal already in the loop (F/T step, A7 torque/detent, jaw width)",
          2: "Caught by a planned check step (pull test, D415 look at a feature)",
          3: "Detectable only with a check the design does not yet provide",
          4: "Hard to detect (hidden inside the joint)",
          5: "Not detectable before the consequence"},
}

HIGH_RPN = 36            # S x O x D on 1-5 scales (max 125)
MED_RPN = 18


def risk_class(S: int, O: int, D: int) -> str:
    rpn = S * O * D
    if rpn >= HIGH_RPN or (S >= 5 and O >= 3):
        return "high"
    return "medium" if rpn >= MED_RPN else "low"


SCHEMA = """
[
 {"key": "C1",                       # design key
  "evidence": {                      # approximate numbers, from concepts.json info / reversibility / code
     "capture_mm": 3.0,              # lateral lead-in capture (+/-), null if unknown
     "insertion_N": 57,              # robot push to install (total)
     "retention_N": 100,             # pull-off / holding capacity
     "removal_N": 100,               # force through the voxel during removal (REV voxel_load_N)
     "release": "pull-off",          # pull-off | reverse motion | trigger | powered (SMA/motor/air) | tool | permanent
     "release_backup": false,        # true if a second, independent way to release exists that the robot can do
     "printed_preload": true,        # retention/preload carried by strained FDM
     "rigid_locators": 4,            # rigid round locators that must all line up
     "voxels_spanned": 1,
     "arms": 1,
     "cycle_life": "~100"},
  "modes": [
     {"family": "F7", "mode": "PETG legs relax; pull-off drops", "cause": "...", "effect": "...",
      "S": 3, "O": 4, "D": 4, "evidence": "calc: 1.8 % strain vs 2.5 % limit; cons: FDM creep",
      "mitigation": "steel spring clip carries the preload; PETG only shapes the barb"}
  ]}
]
"""
