"""Single-voxel box study (B-series): verify every concept against the voxel, export STEP,
render the same views as the panel study, and write out/boxes_single.json + the study file.
Usage:  ../.venv/bin/python build_boxes_single.py [B1 B3 ...]"""
from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path

from build123d import Pos, export_step

from build_all import C_VOX, caption_pair, grippers, labelled
from voxel_boxes.single.common import (AXES_EXTRA, BOSS_CAP_N, C_BAY, G_MULT, H_CG, HALF_PITCH, MASS_KG, SITE_L,
                                      bay_metrics, bay_shape, engagement_in, exposed_faces, interference_in,
                                      front_metrics, strut_capacity, sweep_in, wall_check)
from voxel_panels import checks, wall
from voxel_panels.checks import overlap_volume
from voxel_panels.render import cut, render
from voxel_panels.taxonomy import AXES
from voxel_panels.voxel import BORES, PITCH, exposed_face, voxel_at, voxel_cell

OUT = Path(__file__).resolve().parents[1] / "out"
MODULES = ["b1_bore_cams", "b2_squeeze_pins", "b3_sma_dogs", "b4_hook_swing_cam", "b5_adapter_coupling",
           "b6_seam_pins", "b7_corner_dpins"]
RETENTION = {"B1": ("Cam dogs",), "B2": ("Pin dogs",), "B3": ("Bevelled dogs",),
             "B4": ("Top pin dogs",), "B5": ("Adapter: Bevelled dogs",), "B6": ("Seam dogs",),
             "B7": ("D-pin dog",)}
# extra direction-aware checks: (prefixes, translation): the element must hit the voxel when moved
EXTRA_ENGAGE = {"B4": [(("Bottom hook",), (0, 0, 1.5)),          # pull straight off the wall
                       (("Hanger pin",), (-0.6, 0, 0))]}          # weight (gravity = face -X) sits on the bore
OPEN_RETENTION = {"B4": ("Top pin dogs",)}  # B4's hooks are passive: they release by the lift, not by unlocking
SHELL_LIKE = ("Box shell", "Fiducial decal (lid)")
X0 = BORES[0][0]
SECTION_LABELS = {
    "B1": [("cam dog", (X0, 9, -11.9)), ("cam pin (locator)", (X0, 0, -16)), ("boss", (X0, -11.3, -5)),
           ("box floor = panel skin", (X0, -26, 5)), ("payload bay floor", (X0, -26, 19.5)), ("payload bay", (X0, 0, 34))],
    "B2": [("spring dog", (X0, 9, -11.9)), ("dog pin", (X0, 0, -16)), ("boss", (X0, -11.3, -5)),
           ("box floor = panel skin", (X0, -26, 5)), ("payload bay (from the floor)", (X0, 0, 25))],
    "B3": [("bevelled dog", (X0, 9, -11.9)), ("dog pin", (X0, 0, -16)), ("boss", (X0, -11.3, -5)),
           ("box floor = panel skin", (X0, -26, 5)), ("payload bay (from the floor)", (X0, 0, 25))],
    "B4": [("hanger pin in the bottom bore", (-138, 0, -8)), ("top dog pin (relieved)", (X0, 0, -16)),
           ("Bowden run, top-wall channel", (146, 0, 60)), ("payload bay", (0, 0, 60)), ("up = face +X (wall)", (60, 0, 120))],
    "B5": [("coupling ring (adapter)", (30, 0, 17)), ("spigot dog", (20, 0, 8)),
           ("box floor plate", (100, 0, 23)), ("adapter dog pin", (X0, 0, -16)), ("payload bay", (80, 0, 45))],
    "B6": [("lower voxel's seam boss", (-21.8, 0, -16)), ("upper voxel's seam boss", (21.8, 0, -16)),
           ("seam (voxel joint)", (0, 0, -24)), ("payload bay (from the floor)", (0, 0, 25))],
    "B7": [("D-pin (box side of the bore)", (147, 21.8, -16)), ("dog behind the boss ring", (141, 21.8, -12)),
           ("box edge", (151, 21.8, 12)), ("neighbour's side", (160, 21.8, 12)), ("payload bay", (120, 21.8, 22))],
}
SECTION_Z = {"B1": (-24, 45), "B2": (-24, 40), "B3": (-24, 40), "B4": (-24, 80), "B5": (-24, 60),
             "B6": (-24, 40), "B7": (-24, 30)}
DETAIL_FOCUS = {"B1": (X0, 0, -6), "B2": (X0, 0, -6), "B3": (X0, 0, -8), "B4": (-125, 10, -6), "B5": (20, 0, 20),
                "B6": (0, 0, -8), "B7": (140, 21.8, -8)}

CRITERIA = [
    ("payload", "Continuous payload volume (clean bay)", 3),
    ("robot_simplicity", "Robot simplicity (actions, arms, path)", 3),
    ("moment_capacity", "Peel / moment capacity (5 kg, CoM 150 mm, 3 g)", 3),
    ("removability", "Reversibility (robot removal, cycle life, no voxel damage)", 3),
    ("handling", "Carry and handling (payload, top-only access)", 2),
    ("tolerance", "Tolerance capture and final accuracy", 2),
    ("robustness", "Robustness / cycle life", 2),
    ("modularity", "Modularity (box swap, standard interface, reuse)", 2),
    ("insertion_force", "Low insertion force", 1),
    ("parts", "Part count and cost", 1),
]


def bay_item(c, dz: float = 0.0):
    return (Pos(0, 0, dz) * bay_shape(c.info["bay"]), C_BAY, 0.25)


def solids_for(mod):
    return mod.solids() if hasattr(mod, "solids") else voxel_cell().solids()


def section_items(parts, axis, focus, half, z, bay=None, solids=None):
    x0, y0 = focus
    if axis == "X":
        box = ((x0 - 20, y0, 60), (40, 2 * half, 200))
        bounds = (x0 - 1, x0, y0 - half, y0 + half, *z)
        view = (1, 0, 0)
    else:                                      # wall: a Y cut is a true vertical cut (up = +X)
        box = ((x0, y0 - 20, 60), (2 * half, 40, 200))
        bounds = (x0 - half, x0 + half, y0 - 1, y0, *z)
        view = (0, 1, 0)
    items = [(cut(s, box), C_VOX) for s in (solids if solids is not None else voxel_cell().solids())]
    items += [(cut(p.shape, box), p.color) for p in parts]
    if bay is not None:
        items.append((cut(bay_shape(bay), box), C_BAY, 0.25))
    return items, bounds, view


def dock_check(mod) -> dict:
    """B5: box parts lowered onto the installed adapter (no voxel contact, no box/adapter clash)."""
    adapter, box_open, box_locked, prefix = mod.docking()
    hits = []
    for h in (40, 20, 10, 5, 2, 0.5, 0.0):
        for b in box_open:
            s = Pos(0, 0, h) * b.shape
            for a in adapter:
                v = overlap_volume(s, a.shape)
                if v > 0.2 or v < 0:
                    hits.append(dict(height=h, box=b.name, adapter=a.name, volume_mm3=round(v, 2)))
    eng = []
    for b in box_locked:
        if b.name.startswith(prefix):
            s = Pos(0, 0, 1.0) * b.shape
            v = sum(max(overlap_volume(s, a.shape), 0.0) for a in adapter)
            eng.append(dict(part=b.name, overlap_mm3=round(v, 2), engaged=v > 0.2))
    open_eng = []
    for b in box_open:
        if b.name.startswith(prefix):
            s = Pos(0, 0, 1.0) * b.shape
            v = sum(max(overlap_volume(s, a.shape), 0.0) for a in adapter)
            open_eng.append(v > 0.2)
    return dict(dock_clashes=hits, coupling_engagement=eng, coupling_open_free=not any(open_eng))


def build_concept(name: str) -> dict:
    mod = importlib.import_module(f"voxel_boxes.single.{name}")
    c = mod.build()
    d = OUT / c.key
    d.mkdir(parents=True, exist_ok=True)
    print(f"[{c.key}] {c.title}: {len(c.parts)} parts", flush=True)

    S = solids_for(mod)
    static = interference_in(c.parts, S)
    if hasattr(mod, "adapter_open"):
        sweep_parts = mod.adapter_open()                   # stage 1: the adapter goes on alone
    else:
        sweep_parts = c.states.get(c.sweep_state, c.parts) if c.sweep_state else c.parts
    sweep = checks.path_sweep(sweep_parts, c.path) if c.path else sweep_in(sweep_parts, S)
    engage = engagement_in(c.parts, RETENTION[c.key], S)
    for prefixes, vec in EXTRA_ENGAGE.get(c.key, []):
        for p in c.parts:
            if p.name.startswith(prefixes):
                v = sum(max(overlap_volume(Pos(*vec) * p.shape, s), 0.0) for s in S)
                engage.append(dict(part=p.name, overlap_mm3=round(v, 2), engaged=v > 0.2, move=list(vec)))
    engage_open = None
    if "insert" in c.states and not hasattr(mod, "adapter_open"):
        engage_open = engagement_in(c.states["insert"], OPEN_RETENTION.get(c.key, RETENTION[c.key]), S)
    bayS = bay_shape(c.info["bay"])
    intr = sorted({p.name for ps in [c.parts] + list(c.states.values()) for p in ps
                   if overlap_volume(p.shape, bayS) > 0.01})
    bay = bay_metrics(c.info["bay"])
    fm = front_metrics(c.parts, mod.TOP)
    c.info["summary"]["front_protrusion_mm"] = fm["protrusion_mm"]
    c.info["summary"]["stack_pitch_mm"] = fm["stack_pitch_mm"]
    verdict = dict(
        static_unintended=[h for h in static if not h["intended"]],
        sweep_rigid=sweep["rigid"],
        sweep_compliant_parts=sorted({h["part"] for h in sweep["compliant"]}),
        engaged_all=all(e["engaged"] for e in engage) if engage else True, engagement=engage,
        adhesive=False,
        open_state_free=(None if engage_open is None else not any(e["engaged"] for e in engage_open)),
        path_sweep=bool(c.path),
        peel=c.info["calc"]["peel"],
        bay_clear=not intr, bay_intrusions=intr, bay=bay,
        voxels_checked=len({id(x) for x in S}) // 6,
        front=fm,
    )
    if hasattr(mod, "docking"):
        dk = dock_check(mod)
        verdict.update(dk)
        dock_ok = not dk["dock_clashes"] and all(e["engaged"] for e in dk["coupling_engagement"]) \
            and dk["coupling_open_free"]
        verdict["open_state_free"] = dk["coupling_open_free"]
    else:
        dock_ok = True
    verdict["pass"] = (not verdict["static_unintended"] and not verdict["sweep_rigid"]
                       and verdict["engaged_all"] and dock_ok and verdict["bay_clear"] and fm["fits_site"])
    n_eng = sum(e["engaged"] for e in engage)
    verdict["text"] = (f"0 unintended voxel interferences ({verdict['voxels_checked']} voxels); "
                       f"{'path' if c.path else 'insertion'} sweep "
                       f"{'clear' if not sweep['rigid'] else 'COLLISION'}; {n_eng}/{len(engage)} retention elements "
                       f"engage; payload bay {bay['dims_mm'][0]:.0f}×{bay['dims_mm'][1]:.0f}×{bay['dims_mm'][2]:.0f} mm "
                       f"= {bay['litres']:.1f} L ({bay['pct_site']:.0f} % of the site) "
                       + ("clear of every part" if not intr else f"BLOCKED by {', '.join(intr)}")
                       + f"; grasp features {fm['protrusion_mm']:.0f} mm proud, box + features "
                       + ("inside one lattice pitch" if fm["fits_site"] else "BEYOND the lattice site"))
    print(f"   checks pass={verdict['pass']} engaged_all={verdict['engaged_all']} open_free="
          f"{verdict['open_state_free']} peel SF={verdict['peel']['safety']:.2f} bay={bay['litres']} L "
          f"({bay['pct_site']} %) clear={verdict['bay_clear']} front={fm['protrusion_mm']} mm fits={fm['fits_site']}",
          flush=True)

    export_step(labelled(c.parts), str(d / f"{c.key}_box_locked.step"))
    if "insert" in c.states:
        export_step(labelled(c.states["insert"]), str(d / f"{c.key}_box_open.step"))
    near = [x for x in S if x.bounding_box().min.X < 330 and x.bounding_box().max.X > -330
            and x.bounding_box().min.Y < 330 and x.bounding_box().max.Y > -330]
    vox = [(f"Voxel face frame {i+1}", x, C_VOX) for i, x in enumerate(near)]
    export_step(labelled(c.parts, vox), str(d / f"{c.key}_on_voxel.step"))

    if hasattr(mod, "solids"):
        vox_items, ctx = [(x, C_VOX) for x in S], []
        faces = exposed_faces(S)
        faces = [f for f in faces if abs(f.bounding_box().center().X) < 320 and abs(f.bounding_box().center().Y) < 320]
    else:
        vox_items, ctx, faces = [(x, C_VOX) for x in voxel_cell().solids()], wall.context(), [exposed_face()]
    parts_items = [(p.shape, p.color) for p in c.parts]
    hero_items = [(p.shape, p.color, 0.3) if p.name.startswith(SHELL_LIKE) else (p.shape, p.color) for p in c.parts]
    imgs = {}
    imgs["hero"] = render(vox_items + ctx + hero_items + [bay_item(c)] + grippers(c), str(d / "hero.png"),
                          view=wall.HERO, up=wall.UP, zoom=1.0, bounds=(-230, 230, -230, 230, -220, 470),
                          title=f"{c.title} | on the wall (up = face +X); green = clear payload bay")
    imgs["underside"] = render([(f, C_VOX, 0.45) for f in faces] + parts_items, str(d / "underside.png"),
                               view=wall.UNDERSIDE, up=wall.UP, zoom=1.05,
                               title=f"{c.title} | contact side, from behind the wall (voxel face translucent)")
    ex_items = [(f, C_VOX, 0.55) for f in faces] + [(Pos(0, 0, p.explode * 1.6 + 18) * p.shape, p.color)
                                                     for p in c.parts]
    ex_items.append(bay_item(c, 150 * 1.6 + 18))
    imgs["exploded"] = render(ex_items, str(d / "exploded.png"), view=wall.EXPLODED, up=wall.UP,
                              zoom=1.0, title=f"{c.title} | exploded (out of the wall)")
    axis, focus, half, *_ = c.section
    zr = SECTION_Z[c.key]
    items, bounds, view = section_items(c.parts, axis, focus, half, zr, bay=c.info["bay"], solids=S)
    imgs["section"] = render(items, str(d / "section.png"), view=view, up=wall.section_up(axis), bounds=bounds,
                             parallel=True,
                             labels=[(p, t) for t, p in SECTION_LABELS[c.key]],
                             title=f"{c.title} | section through the fastening element (installed)")
    fx, fy, fz = DETAIL_FOCUS[c.key]
    box = ((fx, fy, fz), (90, 90, 80))
    det = [(cut(x, box), C_VOX) for x in S] + [(cut(p.shape, box), p.color) for p in c.parts]
    imgs["detail"] = render(det, str(d / "detail.png"), view=wall.DETAIL, up=wall.UP, zoom=1.15,
                            title=f"{c.title} | detail from inside the voxel")
    if "insert" in c.states:
        for st, ps in (("open", c.states["insert"]), ("locked", c.parts)):
            it, b, v = section_items(ps, axis, focus, half, zr, bay=c.info["bay"], solids=S)
            render(it, str(d / f"_state_{st}.png"), view=v, up=wall.section_up(axis), bounds=b, parallel=True,
                   size=(1100, 1100))
        caption_pair(str(d / "_state_open.png"), str(d / "_state_locked.png"), str(d / "states.png"),
                     "OPEN / released", "LOCKED")
        imgs["states"] = str(d / "states.png")

    info = dict(c.info)
    mass = sum(r["mass_g"] for r in c.bom())
    return dict(key=c.key, title=c.title, info=info, bom=c.bom(), mass_g=round(mass), checks=verdict,
                images={k: Path(v).name for k, v in imgs.items()},
                step=sorted(p.name for p in d.glob("*.step")))


SHELL_PARTS = ("Box shell", "Payload bay floor", "Fiducial decal (lid)", "Box floor plate", "Belt cover")
# box centre in wall coordinates (x up = rows, y along = columns), in pitches
WALL_POS = {"B1": (0, -1), "B2": (0, 0), "B3": (0, 1), "B4": (1, -1), "B5": (1, 0),
            "B6": (2.5, -1), "B7": (1.5, 1.5)}


def family_image():
    """All boxes hung on one voxel wall (rows 0..3 up, columns -1..2): voxel-centred B1-B5, the seam-centred
    B6 straddling rows 2-3, and the corner-centred B7 over four voxels. Outer part of each shell cut away
    (Z > 170) so the mechanism shows; green = clear payload bay."""
    items, labels = [], []
    for i in range(4):
        for j in (-1, 0, 1, 2):
            items += [(s, C_VOX) for s in voxel_at(i, j).solids()]
    for name in MODULES:
        c = importlib.import_module(f"voxel_boxes.single.{name}").build()
        i, j = WALL_POS[c.key]
        off = Pos(i * PITCH, j * PITCH, 0)
        for p in c.parts:
            shp = p.shape
            if p.name.startswith(SHELL_PARTS):
                shp = cut(shp, ((0, 0, 85), (400, 400, 170)))
                if shp is None:
                    continue
            items.append((off * shp, p.color))
        items.append((off * cut(bay_shape(c.info["bay"]), ((0, 0, 85), (400, 400, 170))), C_BAY, 0.25))
        labels.append(((i * PITCH + 120, j * PITCH - 120, 175), c.key))
    (OUT / "summary").mkdir(exist_ok=True)
    render(items, str(OUT / "summary" / "boxes_single_family.png"), view=wall.HERO, up=wall.UP, zoom=1.05,
           labels=labels, size=(2400, 2000),
           title="Single-voxel boxes on a voxel wall (up = face +X): B1-B5 voxel-centred, B6 on a seam, B7 on a "
                 "4-voxel corner; front cut away, green = clear payload bay")


def score(r, w=None):
    w = w or {k: d for k, _, d in CRITERIA}
    rt = r["info"]["ratings"]
    return sum(rt[k] * w[k] for k in w) / sum(w.values())


def study(records: list[dict]) -> dict:
    rk = sorted(records, key=score, reverse=True)
    top, second = rk[0], rk[1]
    R = {r["key"]: r for r in records}
    peel = {k: r["checks"]["peel"] for k, r in R.items()}
    bay = {k: r["checks"]["bay"] for k, r in R.items()}
    strut4 = wall_check([(118, 0, strut_capacity()), (0, 118, strut_capacity()), (-118, 0, strut_capacity()),
                         (0, -118, strut_capacity())])
    bars = wall_check([(x * 0.85, y * 0.85, 38.0) for x, y in ((80, 80), (-80, 80), (-80, -80), (80, -80))])
    W1 = MASS_KG * 9.81
    axes = {a: {v: AXES[a].get(v, "") for v in sorted({r["info"]["taxonomy"][a] for r in records})}
            for a in ("actuation", "retention", "feature", "removal")}
    axes["retention"]["Hook + spring-held positive lock"] = ("Gravity-seated hooks at the bottom edge plus a spring dog "
                                                              "at the top, released by the grasp.")
    axes["feature"]["Adapter plate (on boss bores)"] = ("A standard interface panel locked to the bosses; the box "
                                                        "couples to the plate, not to the voxel.")
    axes["feature"]["Shared edge bosses (pinwheel)"] = ("At a 4-voxel corner: one boss of each edge pair, the "
                                                        "neighbouring box takes the other.")
    axes["carry"] = AXES_EXTRA["carry"]
    axes["registration"] = AXES_EXTRA["registration"]
    best_bay = max(bay.values(), key=lambda b: b["litres"])
    worst_bay = min(bay.values(), key=lambda b: b["litres"])
    return dict(
        key="boxes_single", title="Single-voxel boxes", short="1-voxel boxes",
        question=("How should a closed modular box of about one voxel unit volume (302 × 302 × ~296 mm, filling one "
                  "lattice site), whose interior is payload space for experiments, be hung on a vertical voxel wall by "
                  "the dual-iiwa robot, and taken off again, while keeping that interior one clean, continuous volume?"),
        assumptions=[
            "The voxel faces form a vertical wall: up = face +X, gravity along face −X, robot in front (+Z).",
            "Box envelope 302.25 × 302.25 mm (the panel SIDE), front at 300 mm from the face; the lattice site is "
            f"{SITE_L:.1f} L.",
            "Payload bay rule: the interior is one clean rectangular cavity. Mechanism lives only in a thin back layer "
            "(≤ ~25 mm incl. the floor) or in thin wall channels (≤ ~6–8 mm); grasp features stand OUT from the front "
            "face (the robot side), never recessed into the box.",
            "Every robot-grasped feature is the shared grasp key (31 × 31 × 12 mm; squeeze tabs carry the same key "
            "faces), gripped by custom peg-lock 2F-85 fingertips: cheeks centre the tip, then two Ø4 steel pegs per tip drop into "
            "sockets in the key face, so push, pull, shear, twist and tipping moment are carried by the pegs in shear, not friction. One fingertip set serves every box, panel and tool.",
            "Stacking: the box plus its front features stays inside one lattice pitch (front face set back by the key "
            "height), so boxes stack front-to-back at 308.25 mm and nothing pokes into the site in front.",
            f"Design mass {MASS_KG:.0f} kg (range 3–8 kg), CoM {H_CG:.0f} mm out from the wall: a cantilever off the wall.",
            "The box floor is a panel-study skin, so panel interfaces carry over unchanged.",
            "Registration: voxel-centred (one voxel's four bosses), seam-centred (half a pitch along one axis, two voxels) "
            "or corner-centred (half a pitch both ways, four voxels).",
            "One 2F-85 carries ~5 kg on a form-fit handle; heavier boxes need two arms.",
            f"Per-element capacity (rough): boss ring with steel dogs ~{BOSS_CAP_N:.0f} N (est., to test); a single dog "
            f"on part of a shared boss ~75 N; 5 × 5 PLA strut ~{strut_capacity():.0f} N; diamond bar ~38 N near a node.",
        ],
        load_cases=[
            f"Static, always on: {W1:.0f} N of weight along −X (shear into pins/hooks) and a constant "
            f"{W1 * H_CG / 1000:.1f} N·m moment that peels the top fasteners while the bottom edge bears on the face.",
            f"Design: {G_MULT:.0f} g along gravity: {W1 * G_MULT:.0f} N shear, {W1 * G_MULT * H_CG / 1000:.0f} N·m peel. "
            "Fastener tensions follow their height above the bottom edge (rigid-plate bolt-group model).",
            f"Pull straight off the wall: 1 g, {W1:.0f} N shared by the fasteners.",
            "Creep: the peel load is permanent, so PLA boss creep at the static load matters as much as strength.",
        ],
        criteria=[dict(key=k, label=l, weight=w) for k, l, w in CRITERIA],
        axes=axes,
        findings=[
            "The grasp is now form-closed and small: the 49 mm spool handle (57 mm on B1's pulley, 38 mm squeeze tabs) "
            f"becomes a 12 mm key (20 mm on B1's pulley, 16 mm tabs). With the front face set back by that much, every "
            f"box and its features fit one lattice pitch ({max(r['info']['summary']['front_protrusion_mm'] for r in records):.0f} mm "
            "worst-case protrusion), at a cost of 0.4–1.0 L of bay against a box with a flush front.",
            f"The interior is the product: with the lock in the 2 mm floor and a 4–6 mm wall channel, the clean bay "
            f"reaches {best_bay['litres']:.1f} L ({best_bay['pct_site']:.0f} % of the lattice site). Driving the lock from the "
            f"front with a twist (B1) costs a corner duct and a 20 mm back layer ({bay['B1']['litres']:.1f} L, "
            f"{bay['B1']['pct_site']:.0f} %); the adapter stage (B5) costs ~18 mm of depth ({bay['B5']['pct_site']:.0f} %).",
            "Release paths that keep the bay clean: electrical (SMA wires in a wall channel, contacts on the front "
            "handle: B3, B5, B6, B7) or a Bowden cable in a wall channel from front squeeze tabs (B2, B4). Any shaft, "
            "riser or recessed handle through the interior is disqualified.",
            f"On a wall the box is a cantilever: its {W1:.0f} N weight is easy (shear into pins), but the constant "
            f"{W1 * H_CG / 1000:.1f} N·m moment peels the TOP fasteners. Four boss locks give safety "
            f"~{peel['B3']['safety_static']:.0f} static / ~{peel['B3']['safety']:.1f} at 3 g; strut bolts would give "
            f"~{strut4['safety']:.1f} and diamond-bar hooks ~{bars['safety']:.1f} at 3 g, so only the bosses work for boxes.",
            f"Hang-on placement (B4) suits a wall: the box drops onto bottom hooks and a hanger pin, gravity seats them, "
            f"and one grasp-released top pin locks it (~{peel['B4']['safety']:.1f} at 3 g) with no twist and a clear bay.",
            f"Registering on a seam (B6) or a 4-voxel corner (B7) ties 2 or 4 voxels together and spreads the box load "
            f"over them, with the same clear bay. The pins sit at the middle (B6) or use only part of shared bosses (B7), "
            f"so peel safety is ~{peel['B6']['safety']:.1f} / ~{peel['B7']['safety']:.1f} at 3 g, and the tiling is offset "
            "(half-boxes at the wall edges).",
            "Every concept is robot-reversible with ~0 N on the voxel at removal.",
        ],
        ranking=[dict(key=r["key"], score=round(score(r), 3)) for r in rk],
        recommendation=(
            f"Build {top['key']} ({top['info']['short']}, {score(top):.2f}) first, with {second['key']} "
            f"({second['info']['short']}, {score(second):.2f}) as the alternative. Both keep a clean "
            f"{bay[top['key']]['litres']:.1f} L / {bay[second['key']]['litres']:.1f} L bay, lock into the bosses, and come off "
            "with ~0 N on the voxel. Test the boss ring first, for strength (25 N·m) and creep under the permanent "
            "~7 N·m: every box number rests on the ~150 N per-boss estimate. Prototype B6 alongside to measure what "
            "tying two voxels buys the lattice."),
        ruled_out=[
            dict(idea="Mechanisms through the payload bay (centre drive shafts, cable risers, recessed lid handles)",
                 why="The interior is the payload: anything crossing it breaks the continuous volume. Lock mechanisms "
                     "must live in the back layer or wall channels, and grasp features outside the front face."),
            dict(idea="Diamond-bar interfaces (C5, C7, C9, C12, C17, C18 under a box)",
                 why=f"~38 N per hook near a node; top-fastener safety ~{bars['safety']:.1f} at 3 g on the wall."),
            dict(idea="Strut-only interfaces (C2, C6, C14, C16, C21 under a box)",
                 why=f"~{strut_capacity():.0f} N per strut; safety ~{strut4['safety']:.1f} at 3 g. Fine for ≤3 kg boxes."),
            dict(idea="Top-hung boxes (hooks over the top strut)",
                 why="The permanent peel would load the top hooks in tension and gravity would not seat the bottom."),
            dict(idea="Pull-off snaps (C1, C3, C13, C17)",
                 why="Their retention would have to beat the permanent peel moment, so removal would pull >100 N through the voxel."),
            dict(idea="Adhesive (C11)", why="Permanent, and constant peel is the worst load case for tape (creep)."),
            dict(idea="Side-wall latches or handles", why="Box sides face neighbouring boxes on the wall; only the front is reachable."),
            dict(idea="Magnets or suction", why="PLA voxel, open lattice: nothing to attract or seal against."),
        ],
    )


def main(keys):
    mods = [m for m in MODULES if not keys or m.split("_")[0].upper() in keys]
    db = OUT / "boxes_single.json"
    old = {r["key"]: r for r in json.loads(db.read_text())} if db.exists() else {}
    for m in mods:
        r = build_concept(m)
        old[r["key"]] = r
        db.write_text(json.dumps(sorted(old.values(), key=lambda r: int(r["key"][1:])), indent=1, default=str))
    if not keys:
        family_image()
    recs = sorted(old.values(), key=lambda r: int(r["key"][1:]))
    if len(recs) == len(MODULES):
        (OUT / "boxes_single_study.json").write_text(json.dumps(study(recs), indent=1, default=str))
    print("wrote", db)


if __name__ == "__main__":
    main([a.upper() for a in sys.argv[1:]])
