# Voxel outfitting: panel and box fastening concepts (parametric CAD)

Twenty-three ways for 2 × KUKA iiwa 14 (Robotiq 2F-85, wrist D415, Super Mega Bot base) to fasten a
sheet-metal panel to an unmodified Hex Box voxel face (`assets/Hex Box Cell.step`), and to take it off
again. Every concept is also audited for reversibility (robot-only removal, load through the voxel,
wear, cycle life). Two parallel studies apply the same interfaces to modular boxes: about one voxel
unit (B-series) and multi-voxel, shown on a 2 × 3 example: 3 voxels wide × 2 high (M-series).

```
uv sync                                   # from the repo root, once
cd cad
../.venv/bin/python build_all.py          # all panel concepts: checks + STEP + renders + family image
../.venv/bin/python build_all.py C5       # one concept
../.venv/bin/python animate.py            # out/videos/C*_assembly.mp4: install, then removal (--preview for a fast pass)
../.venv/bin/python build_boxes_single.py # B-series boxes (out/B*/, out/boxes_single*.json)
../.venv/bin/python build_boxes_multi.py  # M-series 2 x 3 boxes (out/M*/, out/boxes_multi*.json)
../.venv/bin/python report.py             # out/comparison.md, out/*.xlsx, out/report/ (tabs) + out/videos_page/
```

**Round 2 (down-select, 2026-12-09).** After the design review, the round-1 concepts were screened against five
rules (load only the boss bores; rigid in the load direction; well-posed grasp/actuation; voxel-centred; robot-
reversible), and the kept families were rebuilt on one shared Soll-E-style frame with alignment petals, each with a
flat-face (reduced-dimension) variant: R1 / R1-RD hub-twist cams, R2 / R2-RD hold + turn cams, R3 / R3-RD squeeze
bore pins, R4 / R4-RD SMA push-in dogs.

```
../.venv/bin/python build_round2.py         # R-series: checks (incl. fingertip clearance) + STEP + renders + out/round2*.json
../.venv/bin/python build_round2.py --figs  # only the shared-architecture / RD-wall / family figures
../.venv/bin/python animate_round2.py       # out/videos/R*_assembly.mp4
```

| Module | What it holds |
|---|---|
| `voxel_panels/voxel.py` | Voxel interface measured from the STEP, in the *face frame* (Z = 0 outer face, +Z out of the voxel, X/Y along the cube edges) |
| `voxel_panels/common.py` | Shared panel: 5052 skin with flanges, standoff feet, 2F-85 spool handle, fiducial decal, Part/Concept containers |
| `voxel_panels/concepts/c1…c23_*.py` | One file per architecture: geometry, force estimate, robot sequence, pros and cons, ratings |
| `voxel_panels/taxonomy.py` | Categories: every concept tagged by robot actuation, retention principle, voxel feature, removal. Add new concepts here |
| `voxel_panels/reversibility.py` | Reversibility audit per concept (removal steps, voxel load, cycle life, wear, verification, fallback, score) and the reversible ideas set aside |
| `voxel_panels/checks.py` | Interference, insertion sweep and pull-out engagement checks against the real voxel geometry |
| `voxel_panels/snapfit.py` | Cantilever snap-fit, ball-detent and frame-bar estimates |
| `voxel_panels/render.py`, `gripper.py` | Offscreen pyvista renders; simplified 2F-85 (housing + parallel four-bar fingers, animated by `group_mats(jaw)`) / iiwa flange / D415 (visual only) |
| `animate.py` | Install + removal videos. Removal is reversed playback captioned from `REV`, or a custom `Setup.rm`; `Setup.scene` sets camera and voxels for boxes |
| `voxel_panels/r2/` | Round 2: `frame.py` (shared back frame, petals, feet, bore pins, skins, flush corner keys), `designs.py` (R1–R4 and their -RD variants), `screening.py` (C1–C26 against the review's rules) |
| `voxel_boxes/single/`, `voxel_boxes/multi/` | Box studies (B- and M-series), with their own build and animate scripts |

Change a parameter at the top of a concept file (for example `RETURN_DEG` in C1, `DTHETA` in C5,
`TWIST` in C19) and re-run the scripts. A concept passes only if it has no unintended interference,
a clear rigid insertion path, and every retention element bears on voxel material when lifted by
1 mm (and is free in its open state).

### Gripper collision audit
`../.venv/bin/python video_collisions.py [keys]` replays every video timeline and reports any gripper overlap with parts, voxels, neighbours or the other gripper. All videos are clean as of 2026-12-09.

`top5_folder.py` builds `out/top5/`: the Round 2 top-5 images and their lunar demo videos.

### Grasp interface rev C (peg-lock) and its validation (2026-12-10)
Every grasp key and squeeze tab now has two reamed Ø4.1 peg sockets per grip face (`common.face_sockets` / `key_sockets`). Every fingertip carries two Ø4 dowel pegs, 13 mm apart and 4 mm proud (`gripper._pegs`, colour `C_PEG`). The grasp is form-closed by the pegs in shear instead of being friction-held, and the jaw must open 10 mm past the grip jaw (`GRIP_OPEN_MIN`). Round 2 petals are rev C: a 45° funnel, then a straight section 2.5 mm inside the window edge (`r2/frame.petal`).
- `export_grasp_cases.py`: mass, CoM, inertia, carry grasps and far-corner load points of all 47 designs, written to `out/sim/grasp_cases.json` for the Newton study in `sim/grasp/`.
- `newton_replay.py wrench|insert <key>`: renders the Newton runs with the CAD geometry to `out/sim/grasp/*.mp4`.
- `grasp_tab.py`: the report's "Grasp validation" tab.
- `top5_videos.py`: one standalone film per top-5 design in `out/top5_videos/`. Each film has title and section cards, stills, grasp close-ups, the bench mechanism animation, the Newton clips, the lunar demo and a results card.

## Lunar demo overlay
`lunar_mech_overlay.py <keys>` finishes the lunar top-5 demos from `sim/lunar.run top5:<key> --clean`. It adds the design name (the only text in the scene) and, during actuation, a labelled mechanism cutaway inset driven by the logged mechanism state. Use `--still 0,0.5,1` to render inset PNGs only. `top5_videos.py` puts the lunar clip in the film full-frame, without a header strip.

## Lunar showcase
`lunar_showcase.py` writes `out/lunar_showcase/`. The first video is the top-4 panels: a shared transport leg, then 2x2 quadrants from the container pick on, with design names only. The second is the M1 large box, held by both arms, with the mechanism cutaway inset from `lunar_mech_overlay.compose`; that module now also handles push-in boxes, using the push depth from the logged pose. 720p copies are written too.

## Slide-deck media (no text in frame)

`deck_clips.py` writes label-free clips and stills for the project slide deck to `out/deck/` (H.264, each under
20 MB): the lunar transport leg, the top-4 2x2 (`lunar_showcase.panels(bare=True)`), the M1 box run, looping
X-ray + section mechanism views (`lunar_mech_overlay.Inset(..., bare=True)`), the rev B vs rev C grasp clip
(`newton_replay.py wrench R2-RD --bare`), and CAD stills with their caption strip cropped off. The slides carry
all the words.
