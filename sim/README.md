# Lunar voxel assembly in Newton

Platform layout H (`assets/platform.json`): both iiwa 14 arms on four-post 45-series T-slot towers, A1 horizontal
on a flat 15 mm adapter plate, each tower turned 60° outward on the deck; built by `lunar/tslot.py` (cut list via
`tslot.bom`), chosen by `python -m lunar.conops tslot` / `tslot_refine` over the 13 install tasks. History: F
(platform study) -> G (`assets/platform_G.json`, compound-angle mounts) -> H. On a Super Mega Bot with ballast
bins, assembling the hardware study's top candidates onto an
existing Hex Box voxel wall on procedurally generated lunar terrain. Physics: **Newton 1.8**
(`SolverMuJoCo`, MuJoCo-Warp on the GPU), lunar gravity 1.62 m/s². Rendering: Newton's OpenGL viewer,
headless, to MP4.

| Video | Candidate (from `out/`, hardware study) | Robot actions |
|---|---|---|
| `out/sim/panel_C24.mp4` | C24 seam-centred twin bore cams (panel, top at 4.47; centred on the seam between two voxels) | one arm: seat on the seam, twist A7 +90°, release |
| `out/sim/box1_B3.mp4` | B3 push-in dogs, SMA release (single-voxel box, the study's build-first pick, 4.27) | one arm: push ~40 N to seat, release |
| `out/sim/box2_<key>.mp4` | the hardware study's recommended 2×3 box (2 voxels high × 3 wide), picked automatically from `out/boxes_multi_study.json` | both arms: carry by the two lid handles, then the study's install steps |

```
cd sim
uv sync                                        # Newton 1.8 + MuJoCo-Warp, CUDA 12 Warp (see below)
../.venv/bin/python export_assets.py           # CAD venv: snapshot voxel + candidate meshes -> assets/
.venv/bin/python -m lunar.calib                # analytic iiwa IK vs Newton's Menagerie model -> assets/calib.json
.venv/bin/python -m lunar.run panel            # -> ../out/sim/panel_C19.mp4 (also box1, box2)
.venv/bin/python -m lunar.run box2 --preview   # 960x540 quick pass
.venv/bin/python -m lunar.run panel --window   # interactive Newton viewer
```

**What is simulated and what is scripted.** The two iiwa 14 arms and 2F-85 fingers are articulated
bodies in Newton, tracking joint position targets (PD) under lunar gravity. The targets come from an
analytic 7-DoF inverse kinematics planner (`lunar/plan.py`, reusing `cad/mobile_platform/kin.py`),
calibrated against Newton's import of the Menagerie model (A4 sign flip, 0.1 mm residual). It also
checks collisions against the platform and the wall, searches the base placement and keeps the elbow
continuous along Cartesian insert and retract paths. The base is a kinematic root driven along a
terrain-following path, with the wheels spun to match. Picks are set in `export_assets.py` (`PANEL_KEY`, `BOX1_KEY`; the large box follows the study's recommendation). Payloads are kinematic bodies that follow the
*simulated* gripper while held and stay where the robot left them once fastened. Fastener internals
(dogs, cams, springs) and contact forces are not simulated, so captions quote the hardware study's
steps and estimates.

**Sources.** KUKA iiwa 14 and Robotiq 2F-85 models: MuJoCo Menagerie (`third_party/menagerie`, a git submodule: run `git submodule update --init` after cloning;
BSD-3 / BSD-2; the 2F-85 closed-chain equality is stripped in `assets/robotiq_2f85_open.xml`, and
every linkage joint is driven instead). Voxel, panel and box meshes: snapshot of the hardware study's
STEP files (re-run `export_assets.py` if those change). Platform geometry and masses: `cad/mobile_platform/layout.py`.

**CUDA note.** PyPI's `warp-lang` 1.20 is built for CUDA 13 (driver ≥ 580); this machine has
driver 575 (CUDA 12.9), so `pyproject.toml` pins NVIDIA's `warp_lang-1.20.0+cu12` wheel from the Warp
GitHub release.

## Round 2 top-5 panel demos

`../.venv/bin/python export_r2.py` (CAD venv) adds the five best Round 2 panels to `assets/meta.json`: R2-RD, R3-RD, R1-RD, R3 and R1. Then
`.venv/bin/python -m lunar.run top5:R2-RD --clean` writes `../out/sim/top5_R2-RD_raw.mp4` (no text overlay) and `top5_R2-RD_mech.json` (per-frame mechanism state, camera and panel pose). Then `../cad/lunar_mech_overlay.py R2-RD` (CAD venv) writes the final `../out/sim/top5_R2-RD.mp4`. That video carries only the design name, plus a labelled cutaway inset while the mechanism actuates: an X-ray view with the skin transparent and a section through a bore pin, synced to the logged state. The inset sits in whichever corner is clear of the panel, with an amber pointer to the panel.
`lunar/rdemo.py` plans each install sequence:
- R1: one arm twists the centre key.
- R3 and R3-RD: one arm squeeze-carries the panel, then opens the gripper.
- R1-RD and R2-RD: arm 1 holds a corner key while arm 2 turns the corner drive key(s).

The same design, already locked, is installed on all eight neighbouring sites. `.venv/bin/python -m lunar.validate_top5 <keys>` checks arm-arm and arm-platform clearance against the iiwa's real collision spheres in Newton (`../out/sim/validate_top5.json`).
`../cad/top5_folder.py` collects the videos and CAD images into `../out/top5/`.

## Grasp under contact wrench + install with contact (2026-12-10)

`sim/grasp/` holds contact-dynamics checks in Newton 1.8 with the MuJoCo-Warp solver, run on gpu1 (RTX 3080, `~/abhay_ws/offload/simvenv`, one GPU process at a time).
- `wrench.py --rev B|C --grip N --keys ...`: each design hangs in the 2F-85 fingertips by contact only. The fingers are linked prismatic joints on a fixed palm, pushed closed by a constant grip force. The design gets 10 corner load cases of load–unload cycles from 10 to 150 N. Rev B is the old V-rib/V-groove key; rev C is the peg-lock key.
- `analyze.py`: counts slip only as residual rotation or shift after each cycle, and marks when the part is lost. `run_all.py` runs the whole sweep (rev B at 100 and 235 N, rev C at 100 and 20 N) and writes `results/summary.json`.
- `insert.py --rev C|B`: top-5 install. The panel is carried only by fingertip contact on a 6-dof impedance wrist with payload gravity compensation. The model includes boss rings, window bars, petals, pins and the neighbour skins. The run releases the panel, then presses its centre. Three start errors: nominal, large offset, and corner strike. `insert_report.py` writes the seated/stalled/lost metrics.

The case data comes from `../cad/export_grasp_cases.py` and is copied to `grasp/grasp_cases.json`.

## Lunar showcase (top-4 panels in 2x2, large box)
`lunar.showcase` fits the rover with a lidded panel container on each side of the deck (`robot.CONT`; the panels lie face up, and the top one sits 30 mm above the rim so that corner keys can be picked). It then plans, for each of the top-4 R panels, the following sequence:
1. the shared drive to a staging pose;
2. lid open, top-down pick and straight lift;
3. a transfer to the carry pose, checked for the carried panel against the platform and the other arm;
4. the drive to the wall;
5. lunar.rdemo's install, time-shifted.

Commands:
- `.venv/bin/python -m lunar.run showcase:R2-RD --clean` renders the full run, including the shared transport. For the other three designs, add `--from 12.5`.
- `LUNAR_CONTAINERS=1 .venv/bin/python -m lunar.run box2 --clean --tag showcase` renders the same rover with the lids shut, installing the large box.
- `lunar.validate_showcase` checks the plans against the real sphere model and writes `../out/lunar_showcase/validation.json`.
- `../cad/lunar_showcase.py` composites the videos.
