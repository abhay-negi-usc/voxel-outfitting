# Mobile manipulator: mechanical design package (layout H)

This package defines the mechanical parts still to be designed and built for a dual-arm mobile manipulator. The robot assembles hardware (panels and boxes) onto a voxel-lattice wall. It covers the concept, the geometry, the loads and the open engineering items. It is a concept-level definition, not a set of released manufacturing drawings. Dimensions and masses come from the simulation model; the open items below list everything that still needs proper engineering.

Start with `drawings/01_general_arrangement.pdf`, then `drawings/02_arm_tower_detail.pdf` and `BOM.csv`.

![Layout H](images/render_front_three_quarter.jpg)

## 1. The system and what is in scope

| Purchased (off the shelf) | To be designed and built (this package) |
|---|---|
| Super Mega Bot (SMB) mobile base | **A. Arm mount structure**: two T-slot towers with machined flat plates |
| 2 × KUKA LBR iiwa 14 R820 + 2 Sunrise cabinets | **B. Adapter deck** on the SMB top (838 × 838 mm) |
| 2 × Robotiq 2F-85 (custom V-groove fingertips) + 2 × RealSense D415 on the wrists | **C. Ballast bins**, front and rear, bolted to the chassis ends |
| 2 × Luxonis OAK-D (front and rear) | **D. Equipment mounts**: cabinet stack, battery, inverter, compute, E-stop, OAK-D brackets, cable routing |
| Marine battery, DC→AC inverter, compute/network | |

The robot drives up to the wall, then one or both arms install a part:

| Task | Payload | Arms | Push to seat |
|---|---|---|---|
| C24 panel, on a seam between two voxels (4 rows) | 0.6 kg | 1 | ~10 N |
| B3 single-voxel box (5 rows) | 5 kg | 1 | ~40 N |
| M1 box, 3 voxels wide × 2 high (4 heights) | 20 kg | 2 | **~220 N** |

The mission environment is the lunar surface (g = 1.62 m/s²). **The first build will be tested on Earth, so size the structure for Earth gravity (9.81 m/s²).** See §5.

## 2. Chosen configuration: layout H

Each arm bolts to a flat **adapter plate** on the front face of a **four-post 45 × 45 T-slot tower**. The arm's base axis (A1) is **horizontal**. Each tower is **turned 60° outward** on the deck. The angle comes from where the tower's flat base plate is drilled and bolted down, so there are no wedges, angled brackets or compound-angle parts. Every extrusion cut is square.

| Key dimension (robot frame: X forward, Y left, Z up, origin at chassis centre on the ground) | Value |
|---|---|
| Arm mount centre (where A1 meets the adapter plate face) | X 380, Y ±320, Z 890 mm (450 mm above the deck) |
| A1 direction | horizontal, 60° outward from +X (left arm toward +Y, right arm toward −Y) |
| Tower | 4 posts 45×45 × 520 mm on a 205 × 115 mm post pattern (c-c); plate 250 × 250 × 15 mm on the front face |
| Deck top | Z 440 mm |
| Overall size (incl. ballast bins and iiwa base columns) | 1297 (L) × 1203 (W) mm; structure top Z 1015 mm |
| SMB wheelbase / track | 432 / 673 mm |
| Ballast | lunar: 140 kg front + 100 kg rear; Earth testing: ~30 kg rear only (§5) |

Layout H was chosen from a design study. Each candidate was scored on all 13 install tasks above with a collision-checked motion planner, and the leaders were then simulated in the Newton physics engine. The comparison of which way the arm base axis should point (`images/arm_direction_comparison.jpg`):

| Arm base axis | Result | Verdict |
|---|---|---|
| Forward | arms share the space in front of the robot; arms 30–44 mm apart, low manipulability (0.43) | rejected |
| Diagonal 45° | all 13 tasks; arms ~260 mm apart, manipulability 0.77 (corrected model); an earlier, narrower version had the parked arms touching | close second |
| **Diagonal 60° (layout H)** | all 13 tasks; arms ≥ 480 mm apart in the planner and ≥ 338 mm in the simulation; best manipulability | **chosen** |
| Sideways | arms far apart, but every job needs a 90° swing; the carried box passes 43 mm from the robot | rejected |
| Upward (flat plates on low rails) | simplest structure, but the arms cannot reach the bottom row of the wall (11 of 13 tasks) | fallback, if bottom-row access is not needed |

> **Status:** after this study, the planner's arm collision model was made more conservative (it now fully encloses the simulated iiwa). A re-run of the direction comparison with that model was paused part-way. Layout H still plans all three simulated installs under the new model, and the partial results agree with the ranking above. Treat the ranking as firm and the exact clearance numbers as provisional.

## 3. Work packages

### A. Arm mount structure (2 towers, mirror images)

Per tower (see `drawings/02_arm_tower_detail.pdf`, `cut_list.csv`):

| Part | Profile / material | Length or size | Qty per tower |
|---|---|---|---|
| Post | 45×45 T-slot | 520 | 4 |
| Plate rail (the adapter plate bolts to these) | 45×45 | 160 | 2 |
| Top tie rails | 45×45 | 160 / 70 | 1 / 2 |
| Knee rails at mid-height | 45×45 | 160 / 70 | 2 / 2 |
| Outrigger, laid flat across the deck | 45×90 | 275 | 2 |
| Adapter plate | Al 6061-T6, 15 mm | 250 × 250 | 1 |
| Tower base plate | Al 6061-T6, 10 mm | ~304 × 277 | 1 |
| Corner brackets, T-nuts, M8 SHCS | 45-series | | ~30 sets |

Both towers: 7.4 m of extrusion, about 23 kg. Profiles are generic 45-series with a 10 mm slot (e.g. item Profile 8 45×45, or the 80/20 45 mm series); choose the heavy section if the stiffness check (§6) needs it.

Interfaces:
- **iiwa base → adapter plate:** use the bolt circle, dowel pins and torque from KUKA's LBR iiwa 14 R820 mounting specification; the drawings do not define it. `cad/adapter_plate.dxf` gives the outline, the six M8 holes to the plate rails and the A1 centre mark. Mount the iiwa with its base connector facing down.
- **Adapter plate → tower:** the plate bolts to the two horizontal plate rails (205 mm c-c) across the two front posts.
- **Tower → deck:** posts stand on the 10 mm base plate (`cad/base_plate_L.dxf` / `_R.dxf`), which is drilled at the 60° tower heading. It bolts onto two 45×90 outriggers laid flat across the deck grid.

### B. Adapter deck

838 × 838 mm, 40×40 T-slot grid with a 3 mm aluminium skin, top at Z 440. It carries everything above the SMB and needs a bolt pattern to match the SMB top interface. The grid should put members under the tower outriggers and the cabinet feet.

### C. Ballast bins

There are two bins, front and rear, each about 200 (X) × 640 (Y) × 340 (Z) mm, bolted to the chassis ends below the deck lip (centres X ±525, Z 230). Each holds 43 L. The OAK-D cameras sit on the top outer edge of each bin.
- **Lunar design ballast:** 140 kg front, 100 kg rear. Steel plate fills the bins to about 40% (steel could reach ~340 kg per bin). Regolith (~1.5 t/m³, ~65 kg per bin) is **not** dense enough, so a lunar version needs bigger bins or a denser ballast.
- **Earth testing:** about 30 kg in the rear bin is enough (§5).
- Design the bins and their chassis brackets for the ballast plus 2 g vertical and 0.5 g lateral driving loads (suggested starting point; confirm against the SMB's driving profile).

### D. Equipment mounts

| Item | Size (mm) | Mass | Location |
|---|---|---|---|
| 2 Sunrise cabinets, stacked with a 20 mm gap | 500 × 483 × 190 each | 23 kg each | rear-centre of the deck; keep the fan faces clear |
| Marine battery | 330 × 173 × 240 | 28 kg | rear-left strip |
| Inverter (on its side) | 420 × 110 × 220 | 6 kg | rear-right strip |
| Compute / network | 300 × 200 × 100 | 4 kg | on top of the cabinet stack |
| E-stop | | | rear of the cabinet stack, easy to reach |

All positions are in `data/layout_H_geometry.json`. Arm cables (iiwa ↔ Sunrise) run from the base connector, under the tower, to the cabinets at the rear.

## 4. Mass budget

`mass_budget.csv`: **535 kg** total without payload, of which **426 kg sits on the SMB deck** (lunar ballast case). That is far above the SMB's 113 kg payload rating. The project accepted this for the concept; it must be resolved with the SMB vendor before the build. With Earth-test ballast (30 kg) the deck load is about 216 kg, which is still above the rating.

## 5. Design loads

| Load | Value | Notes |
|---|---|---|
| Arm self-weight | 29.9 kg each + 1.1 kg tool | cantilevered from the vertical adapter plate |
| Payload | up to 20 kg, shared by both arms (≤ 10 kg per arm) | iiwa 14 rated payload 14 kg |
| Push reaction while seating the M1 box | 220 N horizontal, at ~0.9 m height | lunar case sizes the ballast |
| iiwa base loads | **take from the KUKA LBR iiwa 14 manual** (max base force/moment incl. emergency stop) | rough static check on Earth: about 200 N·m at the mount, arm stretched out with 10 kg; the KUKA dynamic and E-stop values are higher and govern |
| Tip stability | ≥ 50 mm margin at every task state | lunar: needs 140 / 100 kg; Earth: needs ~30 kg rear (without it, −5 mm: the arms reaching forward with the 20 kg box put the centre of mass past the front axle, because the wheelbase is only 432 mm) |

## 6. Open engineering items

1. **Tower stiffness and strength** under the KUKA base loads at Earth gravity: post bending, joint slip at the corner brackets, base-plate bending. Find the first natural frequency (arm accuracy). Add gussets, a back diagonal or the heavy profile if needed. The tower is 175 mm deep along A1 and 250 mm wide.
2. **Front overhang:** the front outrigger rail (centre X 443 mm) and the front ~70 mm of each tower base plate overhang the deck's front edge (X 419) above the front ballast bin. Support them with a deck extension or a bracket off the bin mount, or move the outrigger inboard and stiffen the base plate.
3. **iiwa mounting details** (bolt circle, dowels, torque, connector clearance) on the adapter plate, from KUKA's spec.
4. **SMB payload rating** (§4) and the SMB top bolt pattern for the adapter deck.
5. **Ballast bins** and their brackets; lunar ballast density (§3C).
6. **Cable routing** iiwa ↔ Sunrise and power distribution; arm cable slack with A1 turned 60° outward.
7. **Lunar-specific items** (dust, thermal, vacuum) are out of scope for the Earth prototype.

## 7. How it was checked

- **Motion planner:** analytic 7-DoF IK for the iiwa 14, collision-checked against the platform, the wall and the other arm. Each arm picks a stand-off and a base pose for every task, then plans the carry, insert, seat/push, release, retract and park moves.
- **Newton physics simulation:** Newton 1.8, MuJoCo-Warp solver, lunar gravity, MuJoCo Menagerie iiwa 14 and 2F-85 models.
  - Layout H, three installs: arms at least 338 mm apart, at least 26 mm from the platform, joint tracking within 6.2°, every part placed within 1.3 mm. See the images and `video/2x3_box_install_layout_H.mp4`.
  - Not simulated: contact forces, structural compliance of the towers, and cable drag.
- **Full results page (all videos and the comparison):** https://claude.ai/artifact/G4U84QmFYTC1rXyfyvYiAg

## 8. Files

| File | Contents |
|---|---|
| `drawings/01_general_arrangement.pdf` | top / front / side views of the whole robot with key dimensions |
| `drawings/02_arm_tower_detail.pdf` | arm tower in its own frame (side, front, top) with dimensions and the per-tower parts list |
| `cad/mount_structure_H.step` | towers, plates, outriggers, ballast bins as solids, in the robot frame (mm) |
| `cad/full_layout_envelopes_H.step` | the whole layout as simple envelopes (deck, cabinets, battery, inverter, iiwa base columns, bins) |
| `cad/adapter_plate.dxf`, `cad/base_plate_L.dxf`, `cad/base_plate_R.dxf` | flat plate outlines and hole positions (mm) |
| `BOM.csv` | parts list by work package (A–D + purchased) |
| `cut_list.csv` | extrusion cut list for both towers |
| `mass_budget.csv` | mass by item, total, on-deck load |
| `data/layout_H_geometry.json` | every part as an oriented box/cylinder with mass, plus the arm mount frames (source of all of the above) |
| `images/`, `video/` | renders of layout H, the three install tasks, and the arm-direction comparison |

STEP solids are simple prisms, so the T-slot profiles are not modelled in detail. Replace them with the vendor's profile models in your CAD tool.

To regenerate after a layout change: `cd sim && PYTHONPATH=../cad .venv/bin/python -m lunar.design_dump ../Mobile_Manipulator_Design_Package/data/layout_H_geometry.json`, then `cd .. && .venv/bin/python cad/mm_design_package.py`.
