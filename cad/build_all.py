"""Build every panel-fastening concept: verify against the voxel, export STEP, render visuals,
and write the comparison data.  Usage:  ../.venv/bin/python build_all.py [C1 C3 ...]"""
from __future__ import annotations

import copy
import importlib
import json
import math
import sys
from pathlib import Path

from build123d import Color, Compound, Pos, Rot, export_step
from PIL import Image, ImageDraw, ImageFont

from voxel_panels import checks, wall
from voxel_panels.common import Part, Z_SHEET_TOP
from voxel_panels.gripper import gripper_2f85
from voxel_panels.render import cut, render
from voxel_panels.voxel import BORES, PITCH, exposed_face, measure, site_faces, site_voxels, voxel_at, voxel_cell

OUT = Path(__file__).resolve().parents[1] / "out"
MODULES = ["c1_bore_snap", "c2_strut_clip", "c3_ball_detent", "c4_push_lock", "c5_twist_lock",
           "c6_bimanual_latch", "c7_squeeze_release", "c8_hook_swing", "c9_spring_steel_clips",
           "c10_lever_expansion", "c11_vhb_bond", "c12_self_latching", "c13_firtree_plugs",
           "c14_push_push", "c15_squeeze_bore_pins", "c16_slam_latch", "c17_integral_tabs",
           "c18_powered_latch", "c19_quarter_turn_cams", "c20_sma_release", "c21_toggle_latches",
           "c22_bladder_plugs", "c23_release_key", "c24_seam_twin_cams", "c25_seam_sma_dogs",
           "c26_corner_spider"]
C_VOX = "#8c8f94"
RETENTION = {"C1": ("Snap foot",), "C2": ("Strut clip",), "C3": ("M5 ball",),
             "C4": ("Collet foot",), "C5": ("Wedge pads",), "C6": ("Cam arm",),
             "C7": ("Latch cross-head",), "C8": (("Hook bracket", "Snap foot"), 1.5),
             "C9": ("Spring-steel bow",), "C10": ("Expansion sleeve",), "C11": None,
             "C12": ("Wedge pads",), "C13": ("Fir-tree plug",), "C14": ("Latch bolt",),
             "C15": ("Pin dogs",), "C16": ("Slam bolt",), "C17": ("Integral snap tab",),
             "C18": ("Wedge pads",), "C19": ("Cam dogs",), "C20": ("Bevelled dogs",),
             "C21": ("Draw hook",), "C22": ("Bladder",), "C23": ("Integral snap tab",),
             "C24": ("Cam dogs",), "C25": ("Bevelled dogs",), "C26": ("Wedge pads",)}

# annotation points on each section plane: (text, (x, y, z))
X0 = BORES[0][0]
SECTION_LABELS = {
    "C1": [("snap leg + barb", (X0, 9.6, -13)), ("boss (Ø20 bore)", (X0, -11.3, -6)),
           ("standoff foot", (X0, -14, 2)), ("panel skin", (X0, -28, 5))],
    "C2": [("corner strut", (118, 22, -2.5)), ("jaw + lip", (114.5, 22, -7.5)),
           ("clip flange", (118, 22, 7.5)), ("panel skin", (100, 22, 5))],
    "C3": [("ball plunger", (X0, 8.5, -11.2)), ("Al detent pin", (X0, 0, -16)),
           ("boss end edge", (X0, -11.3, -9.5)), ("FDM foot", (X0, -14, 2))],
    "C4": [("lock plunger", (X0, 0, -6)), ("collet leg", (X0, 9.4, -13)),
           ("detent collar", (X0, 13, 9)), ("boss", (X0, -11.3, -5))],
    "C5": [("corner strut 5x5 (cut square)", (118, 8.7, -2.5)), ("spider arm (delta tip)", (108, 8.7, -7.3)),
           ("acetal wedge pad", (116, 8.7, -5.4)), ("boss", (127, 8.7, -5))],
    "C7": [("squeeze tab", (30, 20, 22)), ("latch bar", (60, 20, -7)),
           ("cross-head under strut", (108, 20, -7.2)), ("corner strut", (118, 20, -2.5))],
    "C8": [("hook tongue", (-113, 22, -8)), ("corner strut", (-118, 22, -2.5)),
           ("hook pad", (-108, 22, 2.3)), ("no flange on hook edge", (-95, 22, 5))],
    "C9": [("spring-steel bow clip", (104, -25.85, -10)), ("diamond bar", (110, -25.85, -2.5)),
           ("FDM bracket", (96.5, -25.85, 1)), ("panel skin", (92, -25.85, 5))],
    "C10": [("cam lever (folded)", (X0, 22, 14)), ("urethane sleeve, bulged", (X0, 9, -13)),
            ("boss", (X0, -11.3, -5)), ("centre bolt", (X0, 0, -8))],
    "C11": [("VHB pad", (X0, -14, 0.55)), ("standoff foot", (X0, 14, 2.5)),
            ("pilot nose", (X0, 0, -6)), ("boss end face", (X0, -11.3, -3))],
    "C12": [("corner strut 5x5 (cut square)", (118, 8.7, -2.5)), ("spider arm (delta tip)", (108, 8.7, -7.3)),
           ("acetal wedge pad", (116, 8.7, -5.4)), ("boss", (127, 8.7, -5))],
    "C13": [("TPU fir-tree plug", (X0, 0, -8)), ("bottom rib behind boss", (X0, 9, -12)),
            ("boss", (X0, -11.3, -5)), ("standoff foot", (X0, -14, 2))],
    "C14": [("cone", (26, 0, -10)), ("latch bolt", (70, 0, -7.6)), ("corner strut", (118, 0, -2.5)),
            ("plunger housing", (22, 0, 14)), ("bolt guide", (98, 0, 0))],
    "C15": [("spring dog", (X0, 9, -11.9)), ("dog pin", (X0, 0, -15)), ("boss", (X0, -11.3, -5)),
            ("standoff foot", (X0, -14, 2))],
    "C16": [("bevelled slam bolt", (100, 0, -7.6)), ("corner strut", (118, 0, -2.5)),
            ("release cable", (20, 0, -5)), ("plunger housing", (22, 0, 14))],
    "C17": [("integral tongue (skin)", (104, -25.85, -10)), ("diamond bar", (110, -25.85, -2.5)),
            ("lance window", (113, -25.85, 5)), ("panel skin", (95, -25.85, 5))],
    "C18": [("diamond bar 5x5 (cut square)", (110.0, -24.3, -2.5)), ("spider arm", (100, -24.3, -7.3)),
            ("acetal wedge pad", (114, -24.3, -5.4)), ("panel skin", (101, -24.3, 5))],
    "C19": [("cam dog (thrown out)", (X0, 8.5, -11.9)), ("cam pin (locator)", (X0, -8, -16)),
            ("boss", (X0, -11.3, -5)), ("cam shaft to crank", (X0, 0, 12))],
    "C20": [("bevelled dog", (X0, 8.5, -11.9)), ("dog pin", (X0, 0, -16)), ("boss", (X0, -11.3, -5)),
            ("standoff foot", (X0, -14, 2))],
    "C21": [("hook toe under strut", (116, 0, -7.1)), ("corner strut", (118, 0, -2.5)),
            ("toggle lever (flat = locked)", (108, 0, 18)), ("latch bracket", (92, 0, 12)),
            ("panel skin", (76, 0, 5))],
    "C22": [("inflated bladder", (X0, 12, -13)), ("hollow nose", (X0, 0, -6)), ("boss", (X0, -11.3, -5)),
            ("standoff foot", (X0, -14, 2))],
    "C23": [("integral tongue (skin)", (104, -25.85, -10)), ("diamond bar", (110, -25.85, -2.5)),
            ("lance window (key blade path)", (113, -25.85, 5)), ("panel skin", (95, -25.85, 5))],
    "C24": [("cam pin, lower voxel", (-21.8, 0, -16)), ("cam pin, upper voxel", (21.8, 0, -16)),
            ("seam: the two voxels' side faces", (0, 0, -22)), ("gear train under the handle", (0, 0, 10)),
            ("seam foot", (-38, 0, 2))],
    "C25": [("bevelled dog", (21.8, 8.5, -11.9)), ("dog pin", (21.8, 0, -16)), ("seam boss", (21.8, -11.3, -5)),
            ("seam foot", (21.8, -14, 2))],
    "C26": [("diamond bar (one of four voxels)", (118.0, 0, -2.5)), ("spider arm", (90.0, 0, -7.3)),
            ("acetal wedge pad", (114.0, 0, -5.4)), ("panel skin", (95.0, 0, 5))],
    "C6": [("wing knob", (103, 22, 16)), ("cam arm", (112, 22, -6.5)),
           ("corner strut", (118, 22, -2.5)), ("panel nut", (93, 22, 2))],
}
DETAIL_FOCUS = {"C1": (X0, 0, -6), "C2": (118, 22, -2), "C3": (X0, 0, -6), "C4": (X0, 0, -4),
                "C5": (112, 12, -5), "C6": (110, 22, -4), "C7": (110, 30, -5), "C8": (-115, 22, -4),
                "C9": (94, 58, -5), "C10": (X0, 0, -6), "C11": (X0, 0, -2), "C12": (112, 12, -5),
                "C13": (X0, 0, -8), "C14": (110, 0, -5), "C15": (X0, 0, -10), "C16": (112, 0, -5),
                "C17": (94, 58, -5), "C18": (40, 40, -15), "C19": (X0, 0, -8), "C20": (X0, 0, -10),
                "C21": (112, 0, -3), "C22": (X0, 0, -10), "C23": (94, 58, -5), "C24": (0, 0, -8),
                "C25": (21.8, 0, -10), "C26": (-42.8, -111.6, -5)}


def hex2rgb(h: str):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255 for i in (0, 2, 4))


def labelled(parts: list[Part], extra: list[tuple] = ()) -> Compound:
    kids = []
    for p in parts:
        s = copy.copy(p.shape)
        s.label = p.name
        s.color = Color(*hex2rgb(p.color))
        kids.append(s)
    for name, shape, col in extra:
        s = copy.copy(shape)
        s.label = name
        s.color = Color(*hex2rgb(col))
        kids.append(s)
    return Compound(children=kids)


def grippers(concept) -> list[tuple]:
    items = []
    for g in concept.grasp:
        items += gripper_2f85(g["jaw"], g["center"], yaw=g["yaw"])
    return items


def section_items(parts, axis, focus, half, extra_vox=True, rot=0.0, vox=None):
    """rot: rotate the scene about Z first (deg), so oblique members can be cut square."""
    x0, y0 = focus
    R = Rot(0, 0, rot)
    if axis == "X":
        box = ((x0 - 20, y0, 0), (40, 2 * half, 160))
        bounds = (x0 - 1, x0, y0 - half, y0 + half, -24, 30)
        view = (1, 0, 0)
    else:
        box = ((x0, y0 - 20, 0), (2 * half, 40, 160))
        bounds = (x0 - half, x0 + half, y0 - 1, y0, -24 if half > 20 else -14, 30 if half > 20 else 12)
        view = (0, 1, 0)
    items = [(cut(R * s, box), C_VOX) for s in (vox or voxel_cell().solids())] if extra_vox else []
    items += [(cut(R * p.shape, box), p.color) for p in parts]
    return items, bounds, view


def caption_pair(left: str, right: str, out: str, cap_l: str, cap_r: str):
    a, b = Image.open(left), Image.open(right)
    w, h = a.width + b.width, max(a.height, b.height) + 60
    im = Image.new("RGB", (w, h), "white")
    im.paste(a, (0, 60))
    im.paste(b, (a.width, 60))
    d = ImageDraw.Draw(im)
    try:
        f = ImageFont.truetype("DejaVuSans-Bold.ttf", 34)
    except OSError:
        f = ImageFont.load_default()
    d.text((30, 12), cap_l, fill="#1b2631", font=f)
    d.text((a.width + 30, 12), cap_r, fill="#1b2631", font=f)
    d.line([(a.width, 60), (a.width, h)], fill="#cccccc", width=3)
    im.save(out)


def build_concept(mod: str) -> dict:
    c = importlib.import_module(f"voxel_panels.concepts.{mod}").build()
    d = OUT / c.key
    d.mkdir(parents=True, exist_ok=True)
    print(f"[{c.key}] {c.title}: {len(c.parts)} parts")

    # ---- verification -------------------------------------------------------------------
    V = site_voxels(c.site)                       # the voxel(s) this panel sits on, panel frame
    static = checks.interference(c.parts, vox=V)
    sweep_parts = c.states.get(c.sweep_state, c.parts) if c.sweep_state else c.parts
    sweep = (checks.path_sweep(sweep_parts, c.path, vox=V) if c.path
             else checks.insertion_sweep(sweep_parts, vox=V))
    spec = RETENTION[c.key]
    if spec is None:                                  # adhesive: nothing geometric to engage
        engage, engage_open = [], None
    else:
        prefixes, dz = spec if isinstance(spec[0], tuple) else (spec, 1.0)
        engage = checks.pullout_engagement(c.parts, prefixes, dz, vox=V)
        engage_open = (checks.pullout_engagement(c.states["insert"], prefixes, dz, vox=V)
                       if "insert" in c.states else None)
    verdict = dict(
        static_unintended=[h for h in static if not h["intended"]],
        sweep_rigid=sweep["rigid"],
        sweep_compliant_parts=sorted({h["part"] for h in sweep["compliant"]}),
        engaged_all=all(e["engaged"] for e in engage) if engage else True, engagement=engage,
        adhesive=spec is None,
        open_state_free=(None if engage_open is None else not any(e["engaged"] for e in engage_open)),
    )
    verdict["pass"] = (not verdict["static_unintended"] and not verdict["sweep_rigid"]
                       and verdict["engaged_all"])
    print(f"   checks pass={verdict['pass']} engaged_all={verdict['engaged_all']} "
          f"open_free={verdict['open_state_free']}")

    # ---- STEP ---------------------------------------------------------------------------
    export_step(labelled(c.parts), str(d / f"{c.key}_panel_locked.step"))
    if "insert" in c.states:
        export_step(labelled(c.states["insert"]), str(d / f"{c.key}_panel_open.step"))
    vox = [(f"Voxel face frame {i+1}", s, C_VOX) for i, s in enumerate(V)]
    export_step(labelled(c.parts, vox), str(d / f"{c.key}_on_voxel.step"))

    # ---- renders ------------------------------------------------------------------------
    vox_items = [(s, C_VOX) for s in V]
    parts_items = [(p.shape, p.color) for p in c.parts]
    faces = site_faces(c.site)
    imgs = {}
    imgs["hero"] = render(vox_items + wall.context(site=c.site) + parts_items + grippers(c), str(d / "hero.png"),
                          view=wall.HERO, up=wall.UP, zoom=1.15, bounds=(-215, 215, -215, 215, -150, 300),
                          title=c.title)
    imgs["underside"] = render([(f, C_VOX, 0.45) for f in faces] + parts_items, str(d / "underside.png"),
                               view=wall.UNDERSIDE, up=wall.UP, zoom=1.1,
                               title=f"{c.title} | contact side (voxel face translucent)")
    sc = 1.6
    ex_items = [(f, C_VOX, 0.55) for f in faces] + [(Pos(0, 0, p.explode * sc + 18) * p.shape, p.color)
                                         for p in c.parts]
    imgs["exploded"] = render(ex_items, str(d / "exploded.png"), view=wall.EXPLODED, up=wall.UP,
                              zoom=1.05, title=f"{c.title} | exploded")
    axis, focus, half, *rest = c.section
    rot = rest[0] if rest else 0.0
    items, bounds, view = section_items(c.parts, axis, focus, half, rot=rot, vox=V)
    imgs["section"] = render(items, str(d / "section.png"), view=view, up=wall.section_up(axis), bounds=bounds,
                             parallel=True, labels=[(p, t) for t, p in SECTION_LABELS[c.key]],
                             title=f"{c.title} | section through the fastening element (installed)")
    fx, fy, fz = DETAIL_FOCUS[c.key]
    box = ((fx, fy, fz), (90, 90, 80))
    det = [(cut(s, box), C_VOX) for s in V]
    det += [(cut(p.shape, box), p.color) for p in c.parts]
    imgs["detail"] = render(det, str(d / "detail.png"), view=wall.DETAIL, up=wall.UP, zoom=1.15,
                            title=f"{c.title} | detail from inside the voxel")
    if "insert" in c.states:
        if c.key in ("C4", "C10", "C14", "C15", "C19", "C20", "C21", "C22", "C24", "C25"):
            for st, ps in (("open", c.states["insert"]), ("locked", c.parts)):
                it, b, v = section_items(ps, axis, focus, half, rot=rot, vox=V)
                b = (b[0], b[1], b[2], b[3], -24, 50)
                render(it, str(d / f"_state_{st}.png"), view=v, up=wall.section_up(axis), bounds=b, parallel=True,
                       size=(1100, 1100))
        else:
            for st, ps in (("open", c.states["insert"]), ("locked", c.parts)):
                it = [(f, C_VOX) for f in faces] + [(p.shape, p.color) for p in ps]
                render(it, str(d / f"_state_{st}.png"), view=wall.BEHIND, up=wall.UP,
                       parallel=True, size=(1100, 1100), zoom=1.0,
                       bounds=(-160, 160, -160, 160, -12, 10))
        caption_pair(str(d / "_state_open.png"), str(d / "_state_locked.png"),
                     str(d / "states.png"), "OPEN / insertion state", "LOCKED")
        imgs["states"] = str(d / "states.png")

    # stacking: thickness of the panel as carried (open/insert state), skin top/bottom as the reference
    from voxel_panels.common import Z_SHEET_BOT
    carried = c.states.get("insert", c.parts)
    zmax = max(p.shape.bounding_box().max.Z for p in carried)
    zmin = min(p.shape.bounding_box().min.Z for p in carried)
    stack = dict(above_skin_mm=round(zmax - Z_SHEET_TOP, 1), below_skin_mm=round(Z_SHEET_BOT - zmin, 1),
                 thickness_mm=round(zmax - zmin, 1))
    mass = sum(r["mass_g"] for r in c.bom())
    return dict(key=c.key, title=c.title, info=c.info, bom=c.bom(), mass_g=round(mass),
                checks=verdict, stack=stack, images={k: Path(v).name for k, v in imgs.items()},
                step=sorted(p.name for p in d.glob("*.step")))


def summary_images():
    d = OUT / "summary"
    d.mkdir(parents=True, exist_ok=True)
    face = exposed_face()
    lab = [((BORES[0][0], 0, 0.5), "Ø20 boss bore (x4, 10 mm deep)"),
           ((118.0, -26, 0.5), "corner strut 5x5"),
           ((-77.8, 77.8, 0.5), "diamond bar 5x5"),
           ((135, 135, 0), "open cube-corner window"),
           ((0, 0, 0), "open face window"),
           ((0, -154, 0), "voxel edge (pitch 308.25)")]
    render([(face, C_VOX)], str(d / "voxel_face.png"), view=wall.FRONT, up=wall.UP, parallel=True,
           labels=[(p, t) for p, t in lab], bounds=(-160, 160, -160, 160, -10, 0),
           title="Exposed voxel face, as the robot sees the wall (+Z out of the voxel, up = +X)")
    grasp_key_image(d)
    render([(s, C_VOX) for s in voxel_cell().solids()], str(d / "voxel_iso.png"),
           view=wall.HERO, up=wall.UP, title="Hex Box voxel (assets/Hex Box Cell.step)")


def grasp_key_image(d: Path):
    """The standard grasp key on a patch of skin, gripped by the two peg-lock fingertips (front and
    cut-away side view), next to the old 49 mm spool for scale."""
    from build123d import Box as B_
    from voxel_panels.common import (C_FDM, C_SHEET, HANDLE_JAW, KEY_DEPTH, PAD_L, PAD_T, PAD_W, Z_SHEET_BOT,
                                     grasp_handle, handle_center_z)
    skin = Pos(0, 0, Z_SHEET_BOT + 1) * B_(150, 70, 2)
    key = grasp_handle()
    tips = [it for it in gripper_2f85(HANDLE_JAW, (0, 0, handle_center_z()))]
    tips = [(sh, col) for sh, col in tips if sh.bounding_box().max.Z < handle_center_z() + 60]   # fingers only
    old = Pos(80, 0, 0) * (Pos(0, 0, 6 + 2) * B_(48, 30, 4) + Pos(0, 0, 6 + 4 + 20) * B_(40, 30, 40)
                           + Pos(0, 0, 6 + 46.5) * B_(48, 30, 5))
    items = [(Pos(20, 0, 0) * skin, C_SHEET), (key, C_FDM), (old, "#c9c9c9", 0.55)] + tips
    render(items, str(d / "grasp_key.png"), view=(0.9, -1.6, 0.55), up=(0, 0, 1), zoom=1.25, size=(1500, 1000),
           labels=[((0, -KEY_DEPTH / 2 - 2, 14), "standard grasp key, 12 mm"),
                   ((80, -17, 52), "old spool handle, 49 mm"),
                   ((-HANDLE_JAW / 2 - 4, -11, handle_center_z() + 2), "peg-lock fingertip")],
           title="Standard grasp key + peg-lock fingertips (cheeks centre the tips; two Ø4 pegs per tip carry every load)")
    from voxel_panels.common import PEG_Y
    cut_items = [(cut(sh, ((0, -PEG_Y + 20, 40), (200, 40, 200))), col) for sh, col in
                 [(skin, C_SHEET), (key, C_FDM)] + tips]
    render([it for it in cut_items if it[0] is not None], str(d / "grasp_key_section.png"), view=(0, -1, 0),
           up=(0, 0, 1), parallel=True, bounds=(-30, 30, -PEG_Y, -PEG_Y + 1, 2, 32), size=(1100, 700),
           title="Section through a peg axis: fingertip pegs seated in the key's sockets")


def family_image(concepts):
    """Every concept installed on one voxel wall: 4 rows of voxel-centred panels (up = face +X) x 6
    columns, and below them two more voxel rows carrying the seam- and corner-centred panels."""
    from voxel_panels.voxel import HALF
    items, labels = [], []
    pos = [(i * PITCH, j * PITCH) for i in (1, 0, -1, -2) for j in (3, 2, 1, 0, -1, -2)]
    join_pos = {"seam": [(-3.5 * PITCH, 3 * PITCH), (-3.5 * PITCH, 1 * PITCH)], "corner": [(-3.5 * PITCH, -0.5 * PITCH)]}
    mods = [importlib.import_module(f"voxel_panels.concepts.{m}").build() for m in MODULES]
    for i in (1, 0, -1, -2, -3, -4):
        for j in (3, 2, 1, 0, -1, -2):
            items += [(s, C_VOX) for s in voxel_at(i, j).solids()]
    k = 0
    for c in mods:
        if c.site == "voxel":
            x, y = pos[k]
            k += 1
        else:
            x, y = join_pos[c.site].pop(0)
        off = Pos(x, y, 0)
        items += [(off * p.shape, p.color) for p in c.parts]
        labels.append(((x + 105, y - 95, 60), c.key))
    render(items, str(OUT / "summary" / "family.png"), view=(0.22, -0.5, 1.4), up=wall.UP, zoom=1.35,
           labels=labels, size=(2600, 2300),
           title=f"{len(mods)} fastening architectures on one voxel wall (bottom rows: panels centred on seams and corners)")


def main(keys: list[str]):
    OUT.mkdir(exist_ok=True)
    print("voxel measure:", measure())
    mods = [m for m in MODULES if not keys or m.split("_")[0].upper() in keys]
    results = [build_concept(m) for m in mods]
    if not keys:
        summary_images()
        family_image(results)
    db = OUT / "concepts.json"
    old = {r["key"]: r for r in json.loads(db.read_text())} if db.exists() else {}
    old.update({r["key"]: r for r in results})
    db.write_text(json.dumps(sorted(old.values(), key=lambda r: r["key"]), indent=1, default=str))
    print("wrote", db)


if __name__ == "__main__":
    main([a.upper() for a in sys.argv[1:]])
