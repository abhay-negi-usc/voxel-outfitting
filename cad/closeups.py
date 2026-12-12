"""Close-up renders of the standard grasp key + peg-lock fingertips on a few designs.
Usage: ../.venv/bin/python closeups.py   -> out/summary/closeup_*.png + closeups_sheet.png"""
from __future__ import annotations

import importlib
from pathlib import Path

from build123d import Box, Pos
from PIL import Image, ImageDraw, ImageFont

from voxel_panels import wall
from voxel_panels.common import (C_FDM, C_SHEET, CHEEK_GAP, FT_W, HANDLE_JAW, KEY_DEPTH, KEY_H, KEY_JAW,
                                 KEY_RIB_Z, PEG_Y, Z_SHEET_BOT, Z_SHEET_TOP, grasp_handle, handle_center_z)
from voxel_panels.gripper import C_PEG, gripper_2f85
from voxel_panels.render import cut, render

OUT = Path(__file__).resolve().parents[1] / "out" / "summary"
C_TIP = "#111111"


def gripper_items(g: dict, body_alpha: float = 0.12) -> list[tuple]:
    """2F-85 at a grasp pose; fingertips opaque, the rest translucent so the key stays visible."""
    out = []
    for sh, col in gripper_2f85(g["jaw"], g["center"], yaw=g["yaw"]):
        out.append((sh, col) if col in (C_TIP, C_PEG) else (sh, col, body_alpha))
    return out


def concept(path: str, attr: str = "build"):
    return getattr(importlib.import_module(path), attr)()


def closeup(name, parts, grasps, centre, half, view, title, labels=(), size=(1400, 1050), extra=()):
    cx, cy, cz = centre
    items = [(p.shape, p.color) for p in parts] + [it for g in grasps for it in gripper_items(g)] + list(extra)
    render(items, str(OUT / f"closeup_{name}.png"), view=view, up=wall.UP, size=size, zoom=1.0,
           bounds=(cx - half, cx + half, cy - half, cy + half, cz - half * 0.6, cz + half * 0.9),
           labels=list(labels), title=title)
    return OUT / f"closeup_{name}.png"


def key_anatomy():
    """The key on a patch of skin with both fingertips opened, to show the pegs and the sockets they enter."""
    skin = Pos(0, 0, Z_SHEET_BOT + 1) * Box(110, 80, 2)
    key = grasp_handle()
    tips = [it for it in gripper_2f85(HANDLE_JAW + 34, (0, 0, handle_center_z())) if it[1] in (C_TIP, C_PEG)]
    zr = Z_SHEET_TOP + KEY_RIB_Z
    labels = [((KEY_JAW / 2 + 0.5, -PEG_Y, zr), "Ø4.1 reamed peg socket (x2 per face)"),
              ((KEY_JAW / 2 + 2, -KEY_DEPTH / 2 + 1, Z_SHEET_TOP + 2), "side cheek (centres the tip)"),
              ((-6, 6, Z_SHEET_TOP + KEY_H), f"grasp key {KEY_DEPTH:.0f} x {KEY_DEPTH:.0f} x {KEY_H:.0f} mm"),
              ((-(HANDLE_JAW + 34) / 2 + 4, -PEG_Y, zr), "Ø4 steel dowel pegs, 4 mm proud")]
    return render([(skin, C_SHEET), (key, C_FDM)] + tips, str(OUT / "closeup_key_anatomy.png"),
                  view=(0.65, -1.0, 0.7), up=(0, 0, 1), size=(1400, 1050), zoom=1.45,
                  bounds=(-42, 42, -28, 28, 4, 32), labels=labels,
                  title="Grasp key rev C: cheeks centre the fingertip, then two Ø4 pegs per tip drop into the face sockets")


def key_section():
    """Section through the key and both fingertips on a peg axis: pegs seated in the sockets."""
    skin = Pos(0, 0, Z_SHEET_BOT + 1) * Box(110, 80, 2)
    key = grasp_handle()
    tips = [it for it in gripper_2f85(HANDLE_JAW, (0, 0, handle_center_z())) if it[1] in (C_TIP, C_PEG)]
    box = ((0, -PEG_Y - 20, 30), (120, 40, 120))  # keep y <= -PEG_Y; view from +Y onto the cut through the pegs
    items = [(cut(sh, box), col) for sh, col in [(skin, C_SHEET), (key, C_FDM)] + tips]
    zr = Z_SHEET_TOP + KEY_RIB_Z
    labels = [((KEY_JAW / 2 - 2, -PEG_Y, zr), "peg in socket"), ((0, -PEG_Y, Z_SHEET_TOP + KEY_H / 2), "key"),
              ((KEY_JAW / 2 + 6, 0, zr + 9), "fingertip"), ((-40, 0, Z_SHEET_BOT + 1), "panel skin")]
    return render([it for it in items if it[0] is not None], str(OUT / "closeup_key_section.png"),
                  view=(0, 1, 0), up=(0, 0, 1), parallel=True, size=(1400, 900),
                  bounds=(-26, 26, -PEG_Y - 1, -PEG_Y, 3, 26), labels=labels,
                  title="Section through a peg axis: both pegs seated 4 mm deep, 0.05 mm clearance (form-closed)")


def main():
    shots = [key_anatomy(), key_section()]
    # C19: rotating key gripped for the 90 deg twist
    c = concept("voxel_panels.concepts.c19_quarter_turn_cams")
    g = c.grasp[0]
    shots.append(closeup("c19", c.parts, [g], (0, 0, g["center"][2]), 55, (0.5, -0.95, 0.85),
                         "C19: rotating grasp key on the hub; the cheeks carry the 90° twist by shape",
                         labels=[((0, 0, g["center"][2] + 8), "rotating grasp key")]))
    # C15: squeeze tabs with key faces, gripped in the carry state (tabs squeezed in)
    c = concept("voxel_panels.concepts.c15_squeeze_bore_pins")
    g = dict(c.grasp[0]); g["jaw"] = 44.0
    shots.append(closeup("c15", c.states["insert"], [g], (0, 0, g["center"][2]), 70, (0.5, -0.95, 0.85),
                         "C15: squeeze tabs carry the same key faces; the grasp squeezes them to 44 mm"))
    # C21: arm 2 grips a toggle-lever key to lift the lever
    m = importlib.import_module("voxel_panels.concepts.c21_toggle_latches")
    c = m.build()
    gz = handle_center_z(m.P_LEVER[2] + 2.0)
    shots.append(closeup("c21", c.parts, [dict(jaw=HANDLE_JAW, center=(122, 0, gz), yaw=90)], (110, 0, gz), 60,
                         (0.5, -0.95, 0.85), "C21: each toggle lever carries a key; arm 2 grips it to lift the lever"))
    # B3: box lid key (front face of a single-voxel box)
    c = concept("voxel_boxes.single.b3_sma_dogs")
    g = c.grasp[0]
    shots.append(closeup("b3", c.parts, [g], tuple(g["center"]), 80, (0.5, -0.95, 0.85),
                         "B3 box: lid key 12.5 mm proud of the front face; contact pads sit on its flats"))
    # M1: 3 wide x 2 high box, two keys over the outer columns, two arms
    c = concept("voxel_boxes.multi.m1_backplate_modules")
    gx, gy, gz = c.grasp[0]["center"]
    shots.append(closeup("m1", c.parts, c.grasp[:1], (gx, gy, gz), 75, (0.5, -0.95, 0.85),
                         "M1 box (3 wide x 2 high): one of the two lid keys, gripped by one arm"))
    # contact sheet
    ims = [Image.open(p).convert("RGB") for p in shots]
    W = 900
    tiles = []
    for im in ims:
        im.thumbnail((W, 700))
        t = Image.new("RGB", (W, 700), "white")
        t.paste(im, ((W - im.width) // 2, (700 - im.height) // 2))
        tiles.append(t)
    cols = 2
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * W, rows * 700), "white")
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % cols) * W, (i // cols) * 700))
    sheet.save(OUT / "closeups_sheet.png")
    print("wrote", len(shots), "close-ups + closeups_sheet.png")


if __name__ == "__main__":
    main()
