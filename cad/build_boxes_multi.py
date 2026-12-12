"""Multi-voxel box study (M-series, 2 x 3 example: 3 voxels wide x 2 high on a vertical voxel wall).

Verifies every concept against the six (or nine) voxels behind it, checks the continuous payload bay,
re-runs everything with lattice error on all non-datum voxels, exports STEP, renders on the wall
(translucent payload bay), and writes out/boxes_multi.json + out/boxes_multi_study.json for the report.
Usage:  ../.venv/bin/python build_boxes_multi.py [M1 M3 ...]"""
from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path

from build123d import Pos, export_step

from build_all import caption_pair, labelled
from voxel_panels import wall
from voxel_panels.common import Part
from voxel_panels.gripper import gripper_2f85
from voxel_panels.render import cut, render
from voxel_panels.voxel import PITCH, voxel_at
from voxel_boxes.multi import common as cm

OUT = Path(__file__).resolve().parents[1] / "out"
MODULES = ["m1_backplate_modules", "m2_hang_on", "m3_kinematic_sma", "m4_adapter_couplings",
           "m5_two_arm_squeeze", "m6_seam_clamps"]
C_VOX = "#8c8f94"
P = PITCH

CRITERIA = [  # key, label, default weight (2 x 3 box on a vertical wall, mobile dual-arm platform)
    ("payload", "Continuous payload volume (one clear bay across all six voxels)", 3),
    ("robot_simplicity", "Robot program simplicity (arms, actions, coordination)", 3),
    ("removability", "Reversibility (robot removal, cycles, no voxel damage)", 3),
    ("cross_voxel", "Accepts voxel-to-voxel error (±1.5 mm, ±0.3° per voxel) without fighting", 3),
    ("insertion_force", "Low insertion force (base + light lattice react it)", 2),
    ("retention", "Pull-off retention (20 kg × 3 g = 589 N)", 2),
    ("moment", "Peel / tipping capacity (CoM 150 mm off the wall)", 2),
    ("handling", "Handling (payload margin, arms needed)", 2),
    ("robustness", "Robustness / cycle life", 2),
    ("scalability", "Scales to N × M boxes and mixes with panels", 2),
    ("tolerance", "Vision-error capture and final accuracy", 1),
    ("parts", "Part count and cost", 1),
    ("bar_loading", "Load path into stiff voxel nodes", 1),
]
REGISTRATION = {"Voxel-centred": "The box outline follows voxel boundaries; its interface sits over voxel centres.",
                "Seam-centred (2 voxels)": "Shifted half a pitch: the interface clamps the boss pairs across voxel seams.",
                "Corner-centred (4 voxels)": "Shifted half a pitch both ways: the interface sits over 4-voxel corner windows."}


def lay_of(c):
    return getattr(c, "layout", cm.DEFAULT)


def voxel_of(name: str, lay):
    """Voxel a part belongs to, from its r<i>c<j> tag (None if not tagged)."""
    import re
    m = re.search(r"r(\d)c([+-]\d)", name)
    if not m:
        return None
    v = (int(m.group(1)), int(m.group(2)))
    return v if v in lay.voxels else None


def grippers(c):
    items = []
    for g in c.grasp:
        items += gripper_2f85(g["jaw"], g["center"], yaw=g["yaw"])
    return items


def section_items(parts, axis, focus, half, solids, extra=()):
    x0, y0 = focus
    if axis == "X":
        box = ((x0 - 20, y0, 0), (40, 2 * half, 200))
        bounds = (x0 - 1, x0, y0 - half, y0 + half, -26, 30)
    else:
        box = ((x0, y0 - 20, 0), (2 * half, 40, 200))
        bounds = (x0 - half, x0 + half, y0 - 1, y0, -26, 30 if half < 30 else 44)
    items = [(cut(s, box), C_VOX) for s in solids]
    items += [(cut(p.shape, box), p.color) for p in parts]
    items += [(cut(s, box), col, op) for s, col, op in extra]
    view = (1, 0, 0) if axis == "X" else (0, 1, 0)
    return items, bounds, view


# ---------------------------------------------------------------------------------------
def run_checks(c) -> dict:
    lay = lay_of(c)
    sol = cm.vox_solids(None, lay)
    sweep_parts = c.states.get(c.sweep_state, c.parts) if c.sweep_state else c.parts
    path = c.path or cm.straight_path()
    bay, bay_info = cm.payload_bay(c.bay_spec)
    two_stage = bool(getattr(c, "adapter_prefix", None))
    if two_stage:
        ad = [p for p in c.parts if p.name.startswith(c.adapter_prefix)]
        bx = [p for p in c.parts if not p.name.startswith(c.adapter_prefix)]
        bxo = [p for p in sweep_parts if not p.name.startswith(c.adapter_prefix)]
        env = list(sol) + [p.shape for p in ad if p.rigid]
        static = cm.interference(ad, sol) + cm.interference(bx, env)
        sw_a, sw_b = cm.sweep(ad, sol, path), cm.sweep(bxo, env, path)
        sweep = dict(rigid=sw_a["rigid"] + sw_b["rigid"], compliant=sw_a["compliant"] + sw_b["compliant"])
        balls = [p.shape for p in ad if "coupling balls" in p.name]
        eng = cm.engagement_spec(ad, c.retention, sol) + cm.engagement(bx, c.box_retention, balls)
        open_balls = [p.shape for p in c.states["insert"] if "coupling balls" in p.name]
        eng_open = cm.engagement(bxo, c.box_retention, open_balls)
        bay_parts = bx
    else:
        static = cm.interference(c.parts, sol)
        sweep = cm.sweep(sweep_parts, sol, path)
        eng = cm.engagement_spec(c.parts, c.retention, sol)
        eng_open = cm.engagement_spec(c.states["insert"], c.retention, sol) if "insert" in c.states else []
        bay_parts = c.parts
    bay_nom = cm.bay_hits(bay_parts, bay)

    tol = []
    for err in cm.tolerance_cases(lay):
        sol_e = cm.vox_solids(err, lay)
        if two_stage:
            mv = lambda p: cm.move_with_voxel(p.shape, voxel_of(p.name, lay), err, lay) if voxel_of(p.name, lay) else p.shape
            ad_e = [Part(p.name, mv(p), p.material, p.kind, p.color, rigid=p.rigid) for p in ad]
            env_e = list(sol_e) + [p.shape for p in ad_e if p.rigid]
            sw = cm.sweep([p for p in bxo if p.rigid], env_e, cm.straight_path((13, 5, 2, 0.3)))
            # floating studs follow their adapter (needed float = that voxel's centre error)
            need = max((err[v][0] ** 2 + err[v][1] ** 2) ** 0.5 for v in err)
            studs_e = [Part(p.name, mv(p), p.material, p.kind, p.color) if not p.rigid else p for p in bx]
            balls_e = [p.shape for p in ad_e if "coupling balls" in p.name]
            e = cm.engagement_spec(ad_e, c.retention, sol_e) + cm.engagement(studs_e, c.box_retention, balls_e)
            bh = cm.bay_hits(studs_e, bay)
            ok = not sw["rigid"] and all(x["engaged"] for x in e) and need <= 3.0 and not bh
            tol.append(dict(case=cm.describe(err), rigid_hits=len(sw["rigid"]), float_needed_mm=round(need, 2),
                            float_available_mm=3.0, engaged=sum(x["engaged"] for x in e), of=len(e), bay_clear=not bh, ok=ok))
        else:
            sw = cm.sweep([p for p in sweep_parts if p.rigid], sol_e, cm.straight_path((13, 5, 2, 0.3)))
            e = cm.engagement_spec(c.parts, c.retention, sol_e)
            ok = not sw["rigid"] and all(x["engaged"] for x in e)
            tol.append(dict(case=cm.describe(err), rigid_hits=len(sw["rigid"]),
                            rigid_parts=sorted({h["part"] for h in sw["rigid"]})[:4],
                            engaged=sum(x["engaged"] for x in e), of=len(e), bay_clear=not bay_nom, ok=ok))
    loads = cm.load_estimate(c.elements)
    v = dict(static_unintended=[h for h in static if not h["intended"]], sweep_rigid=sweep["rigid"],
             sweep_compliant_parts=sorted({h["part"] for h in sweep["compliant"]}),
             engaged_all=all(e["engaged"] for e in eng), engagement=eng, adhesive=False,
             open_state_free=(None if not eng_open else not any(e["engaged"] for e in eng_open)),
             bay=bay_info, bay_hits=bay_nom, bay_clear=not bay_nom and all(t["bay_clear"] for t in tol),
             tolerance=tol, tolerance_pass=all(t["ok"] for t in tol), loads=loads)
    v["pass"] = (not v["static_unintended"]) and (not v["sweep_rigid"]) and v["engaged_all"] and \
        v["tolerance_pass"] and v["bay_clear"]
    v["text"] = (f"{'0' if not v['static_unintended'] else len(v['static_unintended'])} unintended interferences with the "
                 f"{len(lay.voxels)} voxels; insertion sweep {'clear' if not v['sweep_rigid'] else 'COLLISION'}; "
                 f"{sum(e['engaged'] for e in eng)}/{len(eng)} retention elements engage; payload bay "
                 f"{bay_info['bay_mm'][0]:.0f} × {bay_info['bay_mm'][1]:.0f} × {bay_info['bay_mm'][2]:.0f} mm = "
                 f"{bay_info['payload_L']:.0f} L ({bay_info['payload_pct']:.0f} % of the envelope) "
                 f"{'clear' if v['bay_clear'] else 'BLOCKED'}; {sum(t['ok'] for t in tol)}/{len(tol)} lattice-error cases pass")
    return v


def payload_rating(pct: float) -> int:
    return 5 if pct >= 92 else 4 if pct >= 89 else 3 if pct >= 85 else 2


def build_concept(mod: str) -> dict:
    c = importlib.import_module(f"voxel_boxes.multi.{mod}").build()
    lay = lay_of(c)
    d = OUT / c.key
    d.mkdir(parents=True, exist_ok=True)
    for f in d.glob("*"):
        f.unlink()
    print(f"[{c.key}] {c.title}: {len(c.parts)} parts, layout {lay.name}", flush=True)
    chk = run_checks(c)
    print("   " + chk["text"], flush=True)
    bi = chk["bay"]
    box_parts = [p for p in c.parts if not p.name.startswith("Adapter")]
    bi["front_protrusion_mm"] = round(cm.front_protrusion(box_parts), 1)
    c.info["summary"].update(payload_L=bi["payload_L"], payload_pct=bi["payload_pct"],
                             front_protrusion_mm=bi["front_protrusion_mm"])
    c.info["ratings"]["payload"] = payload_rating(bi["payload_pct"])
    c.info["payload"] = bi

    sol = cm.vox_solids(None, lay)
    export_step(labelled(c.parts), str(d / f"{c.key}_box_locked.step"))
    if "insert" in c.states:
        export_step(labelled(c.states["insert"]), str(d / f"{c.key}_box_open.step"))
    vox = [(f"Voxel face frame {i+1}", s, C_VOX) for i, s in enumerate(sol)]
    bay, _ = cm.payload_bay(c.bay_spec)
    export_step(labelled(c.parts, vox + [("Payload bay (envelope, not a part)", bay, cm.C_BAY)]),
                str(d / f"{c.key}_on_voxels.step"))

    body = lambda p: p.name.startswith(("Box body", "Bay floor"))
    bay_item = [(bay, cm.C_BAY, 0.25)]
    imgs = {}
    imgs["hero"] = render([(s, C_VOX) for s in sol] + [(p.shape, p.color, 0.3 if body(p) else 1.0) for p in c.parts] +
                          bay_item + grippers(c), str(d / "hero.png"), view=wall.HERO, up=wall.UP, zoom=1.0,
                          title=f"{c.title} | on the wall (shell translucent, payload bay green)")
    faces = cm.exposed_faces(None, lay)
    low = lambda p: not body(p) and p.shape.bounding_box().min.Z < cm.Z_BASE_TOP + 40
    imgs["underside"] = render([(f, C_VOX, 0.45) for f in faces] + [(p.shape, p.color) for p in c.parts if low(p)],
                               str(d / "underside.png"), view=wall.UNDERSIDE, up=wall.UP, zoom=1.05,
                               title=f"{c.title} | back interface layer (voxel faces translucent)")
    ex = [(f, C_VOX, 0.55) for f in faces] + [(Pos(0, 0, p.explode * 1.6 + 18) * p.shape, p.color, 0.35 if body(p) else 1.0)
                                              for p in c.parts] + [(Pos(0, 0, 18) * bay, cm.C_BAY, 0.2)]
    imgs["exploded"] = render(ex, str(d / "exploded.png"), view=wall.EXPLODED, up=wall.UP, zoom=1.0,
                              title=f"{c.title} | exploded (payload bay green)")
    axis, focus, half = c.section[:3]
    items, bounds, view = section_items(c.parts, axis, focus, half, sol, extra=[(bay, cm.C_BAY, 0.25)])
    imgs["section"] = render(items, str(d / "section.png"), view=view, up=wall.section_up(axis), bounds=bounds,
                             parallel=True, title=f"{c.title} | section through a fastening element (installed)")
    fx, fy = focus
    box = ((fx, fy, -4), (90, 90, 80))
    det = [(cut(s, box), C_VOX) for s in sol] + [(cut(p.shape, box), p.color) for p in c.parts if not body(p)]
    imgs["detail"] = render(det, str(d / "detail.png"), view=wall.DETAIL, up=wall.UP, zoom=1.15,
                            title=f"{c.title} | detail from inside the voxel")
    if "insert" in c.states:
        for st, ps in (("open", c.states["insert"]), ("locked", c.parts)):
            it, b, v = section_items(ps, axis, focus, half, sol)
            render(it, str(d / f"_state_{st}.png"), view=v, up=wall.section_up(axis), bounds=b, parallel=True,
                   size=(1100, 1100))
        caption_pair(str(d / "_state_open.png"), str(d / "_state_locked.png"), str(d / "states.png"),
                     "OPEN / released", "LOCKED")
        imgs["states"] = str(d / "states.png")
    mass = sum(r["mass_g"] for r in c.bom())
    return dict(key=c.key, title=c.title, study="boxes_multi", info=c.info, bom=c.bom(), mass_g=round(mass),
                checks=chk, images={k: Path(v).name for k, v in imgs.items()},
                step=sorted(p.name for p in d.glob("*.step")))


def tight_pin_control() -> dict:
    """Control: a rigid 2 x 3 box with tight pins (Ø19.6) in all 24 bores, i.e. no float anywhere."""
    lay = cm.DEFAULT
    parts = [Part(f"Tight pin {cm.tag(v, k)}", cm.datum_nose(v, k, "round", lay=lay), "PETG", "fdm", "#4fa3a5")
             for x, y, v, k in cm.bores_under(lay)]
    failed, hits = 0, 0
    cases = cm.tolerance_cases(lay)
    for err in cases:
        sw = cm.sweep(parts, cm.vox_solids(err, lay), cm.straight_path((13, 5, 2, 0.3)))
        hits += len(sw["rigid"])
        failed += bool(sw["rigid"])
    return dict(cases=len(cases), failed=failed, rigid_hits=hits)


def family_image(records):
    """The 2 x 3 boxes (3 wide x 2 high) on one wall: three rows of two boxes; M6 (seam-registered) sits
    half a pitch higher, leaving a half-voxel strip below it."""
    items, labels = [], []
    place = {"M1": (0, 0), "M2": (0, 3), "M3": (2, 0), "M4": (2, 3), "M5": (4, 0), "M6": (4, 3)}
    rows, cols = range(0, 7), range(0, 6)
    for i in rows:
        for j in cols:
            items += [(s, C_VOX) for s in voxel_at(i, j).solids()]
    for mod in MODULES:
        c = importlib.import_module(f"voxel_boxes.multi.{mod}").build()
        r, col = place[c.key]
        seam = lay_of(c) is cm.SEAM
        off = Pos(r * P + (P / 2 if seam else 0.0), (col + 1) * P, 0)
        items += [(off * p.shape, p.color, 0.45 if p.name.startswith("Box body") else 1.0) for p in c.parts
                  if not p.name.startswith("Bay floor")]
        bay, _ = cm.payload_bay(c.bay_spec)
        items.append((off * bay, cm.C_BAY, 0.25))
        labels.append(((r * P + (P / 2 if seam else 0.0) + cm.XC + 330, (col + 1) * P, cm.Z_TOP + 40), c.key))
    render(items, str(OUT / "summary" / "boxes_multi_family.png"), view=wall.HERO, up=wall.UP, zoom=1.25,
           labels=labels, size=(2600, 1800),
           title="2 × 3 boxes on a voxel wall (3 wide × 2 high; payload bays green; M6 sits half a pitch up, on the seams)")


def score(r, w=None):
    w = w or {k: d for k, _, d in CRITERIA}
    rt = r["info"]["ratings"]
    return sum(rt[k] * w[k] for k in w) / sum(w.values())


def _rng(v) -> str:
    a, b = min(v), max(v)
    return f"≈{a:.1f}" if abs(a - b) < 0.05 else f"{a:.1f}–{b:.1f}"


def write_study(results, control):
    rk = sorted(results, key=score, reverse=True)
    lo = {r["key"]: r["checks"]["loads"] for r in results}
    bays = {r["key"]: r["checks"]["bay"] for r in results}
    tol_ok = all(r["checks"]["tolerance_pass"] for r in results)
    best = score(rk[0])
    tied = [r for r in rk if abs(score(r) - best) < 1e-6]
    seam = next((r for r in results if r["info"]["taxonomy"]["registration"] != "Voxel-centred"), None)
    names = lambda rs: ", ".join(r["title"] for r in rs[:-1]) + (" and " if len(rs) > 1 else "") + rs[-1]["title"]
    head = (f"{names(tied)} {'tie' if len(tied) > 1 else 'scores highest'} at {best:.2f} under the default weights"
            + (f", with {rk[len(tied)]['title']} next ({score(rk[len(tied)]):.2f})" if len(rk) > len(tied) else "") + ". ")
    study = dict(
        title="Modular boxes, multi-voxel (2 × 3: 3 voxels wide × 2 high)",
        question=("How should a robot mount, and later remove, a closed box that spans six voxel units (3 wide × 2 high) on a "
                  "vertical voxel wall, keeping one continuous payload bay, when the six voxels are never exactly where the "
                  "CAD says?"),
        orientation=("Vertical wall: up = face +X, gravity along −X, robot in front (+Z). The example box covers voxel_at(i, j) "
                     "for rows i = 0, 1 (up) and columns j = 0, 1, 2: 919 mm wide × 610 mm high × ~294 mm deep. M6 shows the "
                     "same box registered half a pitch up, on the voxel joins."),
        assumptions=["Box envelope 918.75 wide × 610.5 high × 294 mm deep (six lattice sites: 3 wide × 2 high, 3 mm edge gaps), front lid toward the robot.",
                     "Design mass 20 kg (range 12–30 kg), CoM 150 mm off the wall; dynamic factor 3 g in any direction.",
                     "Lattice error relative to the datum voxel: ±1.5 mm in x and y and ±0.3° about z per voxel (≤2.8 mm at a bore).",
                     "Robot: 2 × iiwa 14 (≈12 kg usable each with 2F-85 + D415) → two-arm carry, one handle over each outer column; one tag per column for the D415.",
                     "Grasp interface: the standard 31 × 31 × 12 mm grasp key (custom peg-lock 2F-85 fingertips; side cheeks centre the tips and two Ø4 pegs per tip in "
                     "the key's sockets make the grasp form-closed, so a corner load cannot turn the box out of the fingers) on the outside of the "
                     "front lid. Keys stand 12 mm proud (squeeze tabs 16 mm) instead of the earlier 49 mm spool, so stacked "
                     "neighbours and the robot's approach are not obstructed.",
                     "The box interior is payload space: one continuous bay across all six voxels; mechanism only in a thin back "
                     "layer, in side-wall channels (≤8 mm) or outside the front lid.",
                     "Voxels used as-is; removal must be robot-only and must not load the voxels."],
        load_cases=["Wall (design): weight 196 N in the face plane (−X) into the bottom-centre datum boss, on the CoM line; "
                    "constant peel 29 N·m about the bottom edge (88 N·m at 3 g) on the upper-row fasteners only ~0.45 m above it.",
                    "Any direction at 3 g: 589 N straight off the wall; 88 N·m tipping about the weakest edge (the top or bottom "
                    "edge; side tipping is easy across the 0.9 m wide base).",
                    "Racking of the 2 mm closed shell under the 3 g moment (Bredt): negligible (~0.0005°).",
                    "Assembly: placement force reacted by the mobile base and the lattice."],
        criteria=[dict(key=k, label=l, weight=w) for k, l, w in CRITERIA],
        axes={"actuation": {}, "retention": {}, "feature": {}, "removal": {},
              "carry": {"Two arms, coordinated": "Each arm holds one handle (over each outer column, mid-height); 20 kg is beyond one iiwa."},
              "datum": {}, "registration": REGISTRATION},
        findings=[
            (f"Over-constraint is still the defining problem. A control box with tight pins in all 24 bores collides in "
             f"{control['failed']} of {control['cases']} lattice-error cases ({control['rigid_hits']} rigid contacts). Every M "
             f"concept {'passes all' if tol_ok else 'is checked against the'} {len(results[0]['checks']['tolerance'])} cases (all "
             "non-datum voxels at ±1.5 mm diagonals, ±0.3°, and combined extremes) with all retention engaged."),
            ("Put the whole datum in one voxel, the bottom-centre one. An angular reference in another voxel rotates the box with "
             "that voxel's error (~1.5 mm extra at the far columns), which slim floating pins in Ø20 bores cannot absorb. Weight "
             "(round pin, saddle, ball or keyed stud) and angle (diamond pin or vee, 265 mm lever) both in voxel_at(0, 1) put the "
             "weight-bearing boss on the CoM line (no in-plane couple) and make error accumulate symmetrically to both sides. "
             "Every floating pin then only sees its own voxel's error (≤2.8 mm), so Ø14 pins with dogs that throw 8.6 mm to Ø30 "
             "cover it."),
            (f"The payload bay stays clear in every concept once the mechanism is confined: back layers of "
             f"{min(b['interface_mm'] for b in bays.values()):.0f}–{max(b['interface_mm'] for b in bays.values()):.0f} mm and "
             f"≤8 mm wall channels leave {min(b['payload_L'] for b in bays.values()):.0f}–{max(b['payload_L'] for b in bays.values()):.0f} L "
             f"({min(b['payload_pct'] for b in bays.values()):.0f}–{max(b['payload_pct'] for b in bays.values()):.0f} % of the "
             "165 L envelope). Twist drives from lid handles to the back layer (the earlier twin-hub cams) and central "
             "squeeze-tab conduits are disqualified. The adapter concept (M4) pays ~22 mm of depth for its two stages."),
            (f"Loads: 1200–1800 N pull capacity against 589 N (3 g). The wall's gravity peel about the bottom edge is carried by "
             f"the upper row only ~0.45 m above it: SF {_rng([lo[k]['wall_sf_static'] for k in lo])} static and "
             f"{_rng([lo[k]['wall_sf_3g'] for k in lo])} at 3 g. The weakest 3 g tipping case is the top or bottom edge (SF "
             f"{_rng([lo[k]['moment_sf'] for k in lo])}); side tipping is easy across the 0.9 m base. Racking of the 919 mm wide "
             f"2 mm shell under 88 N·m: ~{lo['M1']['racking_twist_deg']:.4f}° (closed section)."),
            ("Registration: with three columns the voxel-registered box already has a full column on its centreline. Shifting "
             "it half a pitch up (M6) puts its back layer over the two horizontal seams: six seam clamps tie three voxel rows "
             "together (load spread over nine voxels), and the box's centre voxel becomes a whole voxel that carries the datum "
             "at the box centre. The price is half-voxel strips at the wall's top and bottom edges. A 4-voxel corner is one "
             "large open window (~105 mm to the four diamond bars, bosses only at the seam midpoints), so corner-registered "
             "interfaces reduce to the same seam boss pairs."),
            ("Handling: 20 kg needs both arms (one handle over each outer column, ~10 kg each). With vertical squeeze "
             "tabs (M5) each arm carries its share on the lower finger as a form fit, but the squeeze force for 11 dogs per "
             "cable is close to the 2F-85's limit."),
        ],
        recommendation=(head + "All the leaders confine the mechanism to a ~10–17 mm back layer, keep the whole datum in the "
                        "bottom-centre voxel, and float everything else. For a wall that will mix panels and boxes of many sizes, "
                        "use the standard back-plate module (M1), one identical module per voxel unit, as the building block. "
                        + (f"Where boxes may sit on the joins, {seam['title']} shows the seam-registered variant: datum at the box "
                           "centre and three rows tied together, at the cost of half-pitch tiling at the wall's top and bottom edges."
                           if seam else "")),
        ruled_out=[
            dict(idea="Mechanisms through the payload bay (torque shafts from lid handles, central cable conduits, lid recesses)",
                 why="The box interior is payload space; anything crossing it splits the bay. Drives must stay in the back "
                     "layer, side-wall channels or outside the front lid."),
            dict(idea="Twin-hub twist cams driven from the lid (the earlier M1)",
                 why="Needs a shaft through the bay; routing it round the bay (a wall torque tube plus a linkage on the lid) "
                     "doubles the mechanism. Replaced by the standard back-plate module."),
            dict(idea="Rigid pins in all six voxels (no float)",
                 why=f"Fights the lattice: {control['failed']}/{control['cases']} tolerance cases collide in the check."),
            dict(idea="An angular reference in a second voxel (strut fork / diamond pin far from the datum)",
                 why="Rotates the box with that voxel's error and adds ~1.5 mm at the far columns; the floating pins cannot absorb it."),
            dict(idea="One-arm carry (centre squeeze handle)",
                 why="20 kg exceeds one iiwa 14 with the 2F-85 and D415 (≈12 kg usable)."),
            dict(idea="Hooks on the bottom strut carrying the weight (C8 style)",
                 why="20 kg on a 5 × 5 PLA strut is ~80 MPa; the weight must bear in a boss bore."),
            dict(idea="Passive snaps (C1/C2/C9/C17) or adhesive (C11)",
                 why="Holding 589 N means ~600 N of pull through the voxels at every removal, or a permanent bond."),
        ],
        ranking=[dict(key=r["key"], title=r["title"], score=round(score(r), 3),
                      registration=r["info"]["taxonomy"]["registration"], payload_L=r["checks"]["bay"]["payload_L"]) for r in rk],
        control=control,
    )
    from voxel_panels.taxonomy import AXES
    for ax in ("actuation", "retention", "feature", "removal"):
        used = {r["info"]["taxonomy"][ax] for r in results}
        study["axes"][ax] = {v: AXES[ax].get(v, "") for v in sorted(used)}
    study["axes"]["datum"] = {r["info"]["taxonomy"]["datum"]: f"{r['key']}" for r in results}
    (OUT / "boxes_multi_study.json").write_text(json.dumps(study, indent=1, ensure_ascii=False))
    return study


def main(keys):
    mods = [m for m in MODULES if not keys or m.split("_")[0].upper() in keys]
    results = [build_concept(m) for m in mods]
    db = OUT / "boxes_multi.json"
    old = {r["key"]: r for r in json.loads(db.read_text())} if (db.exists() and keys) else {}
    old.update({r["key"]: r for r in results})
    allr = sorted(old.values(), key=lambda r: int(r["key"][1:]))
    db.write_text(json.dumps(allr, indent=1, default=str, ensure_ascii=False))
    print("wrote", db, flush=True)
    if not keys:
        (OUT / "summary").mkdir(exist_ok=True)
        control = tight_pin_control()
        print("control (no float):", control, flush=True)
        st = write_study(allr, control)
        print("ranking:", st["ranking"], flush=True)
        family_image(allr)
        print("family image done", flush=True)


if __name__ == "__main__":
    main([a.upper() for a in sys.argv[1:]])
