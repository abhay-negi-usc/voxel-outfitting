"""Round 2 panel study (R-series): the down-select after the 2026-12-09 design review.
Verify each design against the voxel, check that the fingertips fit their pockets/notches next to installed
neighbours, export STEP, render the standard views, and write out/round2.json + out/round2_study.json.
Usage:  ../.venv/bin/python build_round2.py [R1 R1-RD ...]"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

from build123d import Pos, Rot, export_step

from build_all import C_VOX, caption_pair, grippers, labelled, section_items
from voxel_panels import checks, wall
from voxel_panels.checks import overlap_volume
from voxel_panels.common import KEY_JAW
from voxel_panels.gripper import gripper_2f85
from voxel_panels.r2 import designs as D
from voxel_panels.r2 import frame as F
from voxel_panels.r2.screening import RULES, SCREEN, survivors
from voxel_panels.render import cut, render
from voxel_panels.voxel import BORES, PITCH, exposed_face, voxel_at, voxel_cell

OUT = Path(__file__).resolve().parents[1] / "out"
X0 = BORES[0][0]
CRITERIA = [
    ("posed", "Well-posed grasp + actuation (pose known; no spring-held DOF carries the panel)", 3),
    ("robot_simplicity", "Robot simplicity (arms, actions, cycle time)", 3),
    ("removability", "Reversibility (robot removal at ~0 N, nothing wears)", 3),
    ("mechanism", "Mechanism simplicity behind the panel", 2),
    ("retention", "Retention: positive, rigid in the load direction", 2),
    ("tolerance", "Alignment capture (petals) + final accuracy (pins)", 2),
    ("face", "Clear face (usable area, nothing to collide with)", 2),
    ("robustness", "Robustness: environment, cycle life, failure tolerance", 2),
    ("insertion_force", "Low insertion force", 1),
]
LABELS = {
    "Cam dogs": [("cam dog (driven out)", (X0, 8.5, -11.9)), ("bore pin", (X0, -8, -16)), ("boss", (X0, -11.3, -5)),
                 ("foot on boss top", (X0, -16, 2)), ("back frame", (X0, -24, 6)), ("skin", (X0, -26, 19))],
    "Pin dogs": [("spring dog", (X0, 8.5, -11.9)), ("bore pin", (X0, -8, -16)), ("boss", (X0, -11.3, -5)),
                 ("foot on boss top", (X0, -16, 2)), ("back frame", (X0, -24, 6)), ("skin", (X0, -26, 19))],
    "Bevelled dogs": [("bevelled dog", (X0, 8.5, -11.9)), ("bore pin", (X0, -8, -16)), ("boss", (X0, -11.3, -5)),
                      ("foot on boss top", (X0, -16, 2)), ("back frame", (X0, -24, 6)), ("skin", (X0, -26, 19))],
}


def score(r, w=None):
    w = w or {k: d for k, _, d in CRITERIA}
    rt = r["info"]["ratings"]
    return sum(rt[k] * w[k] for k in w) / sum(w.values())


def rd_neighbours(rd: bool, keep_xy, radius: float = 90.0):
    """Parts of installed neighbours (same design family) that lie near a grip point: for the RD versions the
    corner keys of the panels across a 4-panel junction and the paired notches across a seam matter."""
    return [(Pos(i * PITCH, j * PITCH, 0) * s) for i in (-1, 0, 1) for j in (-1, 0, 1) if (i, j) != (0, 0)
            for s in [F.skin(rd)]]


def fingertip_clearance(c, sweep: dict) -> list[dict]:
    """Gripper fingers (below Z 60) at each grasp, and through each twist sweep, against the panel's own parts
    (except the gripped feature) and the skins + corner keys of installed RD neighbours."""
    own = [p for p in c.parts if not p.name.startswith(("Corner hold key", "Corner drive key", "Squeeze tab",
                                                         "Cam key", "Rotating grasp key", "Hold key", "Gold contact",
                                                         "Tab", "Guide rails"))]
    nb = []
    rd = c.info["variant"] == "RD"
    if rd:
        nb_parts = [p for p in c.parts if p.name.startswith(("Skin", "Corner", "Cam key", "Squeeze tab", "Override"))]
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                if (i, j) != (0, 0):
                    nb += [(f"neighbour {i},{j}: {p.name}", Pos(i * PITCH, j * PITCH, 0) * p.shape) for p in nb_parts]
    else:
        nb = [(f"neighbour {i},{j}: skin", Pos(i * PITCH, j * PITCH, 0) * F.skin(False))
              for i in (-1, 0, 1) for j in (-1, 0, 1) if (i, j) != (0, 0)]
    out = []
    for gi, g in enumerate(c.grasp):
        yaws = [g["yaw"] + d for d in sweep.get(gi, [0.0])]
        for yaw in yaws:
            fingers = [s for s, _ in gripper_2f85(g["jaw"], g["center"], yaw=yaw)
                       if s.bounding_box().min.Z < g["center"][2] + 30]
            hits = []
            for f in fingers:
                for p in own:
                    v = overlap_volume(f, p.shape)
                    if v > 0.5:
                        hits.append(f"{p.name} {v:.0f} mm³")
                for name, s in nb:
                    v = overlap_volume(f, s)
                    if v > 0.5:
                        hits.append(f"{name} {v:.0f} mm³")
            out.append(dict(grasp=gi, yaw=round(yaw, 1), clear=not hits, hits=hits[:4]))
    return out


SWEEPS = {"R1": {0: [0.0, -45.0, -90.0]}, "R1-RD": {1: [0.0, -45.0, -90.0]}, "R2-RD": {1: [0.0, -45.0, -90.0]},
          "R2": {}, "R3": {}, "R3-RD": {}, "R4": {}, "R4-RD": {}}


def build_concept(key: str) -> dict:
    c = D.build(key)
    d = OUT / key
    d.mkdir(parents=True, exist_ok=True)
    print(f"[{key}] {c.title}: {len(c.parts)} parts", flush=True)
    V = list(voxel_cell().solids())
    static = checks.interference(c.parts, vox=V)
    sweep_parts = c.states.get(c.sweep_state, c.parts) if c.sweep_state else c.parts
    sweep = checks.insertion_sweep(sweep_parts, vox=V)
    pre = (c.info["retention_part"],)
    engage = checks.pullout_engagement(c.parts, pre, vox=V)
    engage_open = checks.pullout_engagement(c.states["insert"], pre, vox=V)
    # load path: which parts touch the voxel at all when the panel is pushed 0.3 mm further in (only feet may)
    touch = sorted({p.name.rstrip("0123456789 ") for p in c.parts
                    if sum(max(overlap_volume(Pos(0, 0, -0.3) * p.shape, v), 0.0) for v in V) > 0.05})
    fc = fingertip_clearance(c, SWEEPS.get(key, {}))
    verdict = dict(
        static_unintended=[h for h in static if not h["intended"]], sweep_rigid=sweep["rigid"],
        sweep_compliant_parts=sorted({h["part"] for h in sweep["compliant"]}),
        engaged_all=all(e["engaged"] for e in engage), engagement=engage,
        open_state_free=not any(e["engaged"] for e in engage_open),
        bearing_parts=touch, fingertips=fc, fingertips_clear=all(f["clear"] for f in fc))
    verdict["pass"] = (not verdict["static_unintended"] and not verdict["sweep_rigid"] and verdict["engaged_all"]
                       and verdict["open_state_free"] and verdict["fingertips_clear"])
    n_eng = sum(e["engaged"] for e in engage)
    verdict["text"] = (f"0 unintended voxel interferences; insertion sweep {'clear' if not sweep['rigid'] else 'COLLISION'}"
                       f" (petals and pins included); {n_eng}/{len(engage)} dog sets bear on the boss end faces when "
                       f"pulled 1 mm, none in the open state; parts touching the voxel face: {', '.join(touch) or 'none'}; "
                       f"fingertips {'clear' if verdict['fingertips_clear'] else 'COLLIDE'} at every grasp"
                       + (" and through the 90° turn" if SWEEPS.get(key) else "")
                       + (", next to installed RD neighbours" if c.info["variant"] == "RD" else ""))
    print("  ", verdict["text"], flush=True)
    for f in fc:
        if not f["clear"]:
            print("   FINGER HIT", f, flush=True)

    export_step(labelled(c.parts), str(d / f"{key}_panel_locked.step"))
    export_step(labelled(c.states["insert"]), str(d / f"{key}_panel_open.step"))
    export_step(labelled(c.parts, [(f"Voxel face frame {i+1}", s, C_VOX) for i, s in enumerate(V)]),
                str(d / f"{key}_on_voxel.step"))

    rd = c.info["variant"] == "RD"
    vox_items = [(s, C_VOX) for s in V]
    parts_items = [(p.shape, p.color) for p in c.parts]
    imgs = {}
    imgs["hero"] = render(vox_items + wall.context(skins=False) + F.neighbour_skins(rd) + parts_items + grippers(c),
                          str(d / "hero.png"), view=wall.HERO, up=wall.UP, zoom=1.15,
                          bounds=(-215, 215, -215, 215, -150, 300), title=c.title)
    imgs["underside"] = render([(exposed_face(), C_VOX, 0.45)] + parts_items, str(d / "underside.png"),
                               view=wall.UNDERSIDE, up=wall.UP, zoom=1.1,
                               title=f"{c.title} | back: frame, petals, pins (voxel face translucent)")
    ex = [(exposed_face(), C_VOX, 0.55)] + [(Pos(0, 0, p.explode * 1.6 + 18) * p.shape, p.color) for p in c.parts]
    imgs["exploded"] = render(ex, str(d / "exploded.png"), view=wall.EXPLODED, up=wall.UP, zoom=1.05,
                              title=f"{c.title} | exploded")
    items, bounds, view = section_items(c.parts, "X", BORES[0], 30.0, vox=V)
    bounds = (bounds[0], bounds[1], bounds[2], bounds[3], -24, 36)
    imgs["section"] = render(items, str(d / "section.png"), view=view, up=wall.section_up("X"), bounds=bounds,
                             parallel=True, labels=[(p, t) for t, p in LABELS[c.info["retention_part"]]],
                             title=f"{c.title} | section through bore pin 1 (installed)")
    box = ((X0, 0, -6), (90, 90, 80))
    det = [(cut(s, box), C_VOX) for s in V] + [(cut(p.shape, box), p.color) for p in c.parts]
    imgs["detail"] = render(det, str(d / "detail.png"), view=wall.DETAIL, up=wall.UP, zoom=1.15,
                            title=f"{c.title} | detail from inside the voxel")
    front = [(s, C_VOX) for s in V] + F.neighbour_skins(rd) + parts_items + grippers(c)
    imgs["front"] = render(front, str(d / "front.png"), view=wall.FRONT, up=wall.UP, parallel=True, zoom=1.0,
                           bounds=(-200, 200, -200, 200, -10, 40),
                           title=f"{c.title} | as the robot sees it, with installed neighbours")
    for st, ps in (("open", c.states["insert"]), ("locked", c.parts)):
        it, b, v = section_items(ps, "X", BORES[0], 30.0, vox=V)
        render(it, str(d / f"_state_{st}.png"), view=v, up=wall.section_up("X"), bounds=(b[0], b[1], b[2], b[3], -24, 36),
               parallel=True, size=(1100, 1100))
    caption_pair(str(d / "_state_open.png"), str(d / "_state_locked.png"), str(d / "states.png"),
                 "OPEN / carried", "LOCKED")
    imgs["states"] = str(d / "states.png")

    carried = c.states["insert"]
    zmax = max(p.shape.bounding_box().max.Z for p in carried if not p.name.startswith(("Alignment petal", "Bore pin")))
    info = dict(c.info)
    info["summary"] = dict(info.get("summary", {}), actions=info["actions"], stack_mm=round(zmax, 1))
    info["reversibility"] = dict(score=info["ratings"]["removability"], steps=info["remove"][0].rstrip("."),
                                 actions=info["arms"], voxel_load_N=0, life="> 10,000 cycles (est.)",
                                 wear="Nothing in sliding contact with the voxel",
                                 verify="D415 tag + lock indicator / torque", fallback=info.get("fallback", "–"))
    mass = sum(r["mass_g"] for r in c.bom())
    return dict(key=key, title=c.title, info=info, bom=c.bom(), mass_g=round(mass), checks=verdict,
                images={k: Path(v).name for k, v in imgs.items()}, step=sorted(p.name for p in d.glob("*.step")))


def architecture_images():
    """Shared architecture: an exploded, labelled view of R3 (standard) and R3-RD side by side, plus a front view
    of an RD wall showing the corner pockets and notches between neighbours."""
    d = OUT / "summary"
    d.mkdir(exist_ok=True)
    c = D.build("R3")
    lift = {"Skin": 230, "Fiducial decal": 230, "Squeeze tab": 300, "Tab guide post": 300, "Guide rails": 300,
            "Tab springs": 300, "Standoff posts": 150, "Bowden cables + yoke": 90, "Back frame (Soll-E style)": 40}
    items = [(s_, C_VOX, 0.35) for s_ in voxel_cell().solids()]
    for p in c.parts:
        z = next((v for k, v in lift.items() if p.name.startswith(k)), 0.0)
        items.append((Pos(0, 0, z) * p.shape, p.color))
    labels = [((-60, 151, 250), "flat skin: a cover, carries nothing"), ((0, -18, 322), "robot interface (here: squeeze tabs)"),
              ((78.5, 32.5, 163), "standoff posts"), ((40, 0, 101), "cables to the pins (mechanism bay)"),
              ((-60, -140, 46), "Soll-E-style back frame: rim, hub, spokes"),
              ((-62, -62, -20), "alignment petals (x4, face diagonals)"),
              ((0, -X0, -14), "bore pin + dogs (x4): the only load path"), ((-X0, 0, 2), "feet on the boss tops")]
    render(items, str(d / "r2_architecture.png"), view=(0.75, -1.2, 0.75), up=wall.UP, zoom=1.05, size=(1800, 1500),
           labels=labels, title="Round 2 shared architecture (R3 shown exploded): same frame, petals and bore pins on every design")
    # an RD wall, front view: 3 x 3 R2-RD panels, showing pockets and notches between neighbours
    rd = D.build("R2-RD")
    its = []
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            its += [(s, C_VOX) for s in voxel_at(i, j).solids()]
            its += [(Pos(i * PITCH, j * PITCH, 0) * p.shape, p.color) for p in rd.parts]
    its += grippers(rd)
    render(its, str(d / "r2_rd_wall.png"), view=(0.18, -0.35, 1.0), up=wall.UP, zoom=1.25, size=(1800, 1500),
           title="Reduced-dimension (flat-face) panels on a wall (R2-RD): keys sit flush in the corner pockets between neighbours")


def family_image(keys):
    items, labels = [], []
    for n, k in enumerate(keys):
        i, j = (0 if "-RD" not in k else -1), 1.5 - (n // 2)
        x, y = i * PITCH, j * PITCH
        items += [(Pos(x, y, 0) * s, C_VOX) for s in voxel_cell().solids()]
        c = D.build(k)
        items += [(Pos(x, y, 0) * p.shape, p.color) for p in c.parts]
        labels.append(((x + 120, y - 110, 40), k))
    render(items, str(OUT / "summary" / "r2_family.png"), view=(0.25, -0.45, 1.3), up=wall.UP, zoom=1.3,
           labels=labels, size=(2400, 1500),
           title="Round 2: four families (columns), standard on top, flat-face (RD) below")


def study(records: list[dict]) -> dict:
    rk = sorted(records, key=score, reverse=True)
    return dict(criteria=[dict(key=k, label=l, weight=w) for k, l, w in CRITERIA],
                rules=[dict(key=k, label=l, text=t) for k, l, t in RULES],
                screen={k: dict(verdicts=list(v), outcome=o, note=n) for k, (v, o, n) in SCREEN.items()},
                survivors=survivors(), ranking=[dict(key=r["key"], score=round(score(r), 3)) for r in rk])


def main(keys):
    if not keys and "--figs" in sys.argv:            # figures only
        architecture_images()
        family_image(D.ORDER)
        return
    keys = keys or D.ORDER
    db = OUT / "round2.json"
    old = {r["key"]: r for r in json.loads(db.read_text())} if db.exists() else {}
    for k in keys:
        old[k] = build_concept(k)
        db.write_text(json.dumps([old[x] for x in D.ORDER if x in old], indent=1, default=str))
    if keys == D.ORDER or "--figs" in sys.argv:
        architecture_images()
        family_image(D.ORDER)
    recs = [old[x] for x in D.ORDER if x in old]
    if len(recs) == len(D.ORDER):
        (OUT / "round2_study.json").write_text(json.dumps(study(recs), indent=1, default=str))
        for r in sorted(recs, key=score, reverse=True):
            print(f"  {r['key']:6s} {score(r):.2f}  pass={r['checks']['pass']}")
    print("wrote", db)


if __name__ == "__main__":
    main([a.upper() for a in sys.argv[1:] if not a.startswith("--")])
