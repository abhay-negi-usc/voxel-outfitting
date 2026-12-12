"""Snapshot the hardware study's CAD into simulation meshes (run with the CAD venv: build123d).

    cd sim && ../.venv/bin/python export_assets.py

Reads (read-only) the other study's outputs: assets/Hex Box Cell.step (via voxel_panels.voxel) and
out/<key>/<key>_*_open.step for the top candidates, and writes sim/assets/<name>.npz, one mesh per
(group, colour), in metres, in the voxel FACE FRAME (Z = 0 outer face, +Z out of the voxel, X/Y along
the cube edges; for boxes on a wall +X is up). meta.json records groups, colours, grasp points
(2F-85 pad centre, pads closing along face X) and the install steps quoted from the study's JSON.
"""
from __future__ import annotations

import json
import re
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "cad"))
from build123d import import_step  # noqa: E402

from voxel_panels import common as PC  # noqa: E402
from voxel_panels.voxel import PITCH, voxel_cell  # noqa: E402

OUT = Path(__file__).resolve().parent / "assets"
GRASP_DZ = PC.handle_center_z(0.0)                          # key/handle base -> grip point (study's own rule)


def tess(shape, tol=0.35, ang=0.35):
    v, t = shape.tessellate(tol, ang)
    V = np.array([[p.X, p.Y, p.Z] for p in v], np.float32) / 1000.0
    return V, np.asarray(t, np.int32)


def colour(part, default=(0.62, 0.64, 0.66)):
    c = getattr(part, "color", None)
    if c is None:
        return default
    r, g, b, _ = tuple(c)
    return (round(r, 3), round(g, 3), round(b, 3))


def export_parts(step, groups, name):
    """groups: fn(label) -> group name. Merges parts by (group, colour)."""
    s = import_step(str(step))
    buckets = defaultdict(lambda: ([], []))
    labels = defaultdict(list)
    bbox = {}
    for p in s.children:
        if "envelope" in (p.label or "").lower():          # e.g. "Payload bay (envelope, not a part)"
            continue
        g = groups(p.label or "")
        V, F = tess(p)
        if len(F) == 0:
            continue
        key = (g, colour(p))
        vs, fs = buckets[key]
        off = sum(len(x) for x in vs)
        vs.append(V)
        fs.append(F + off)
        labels[g].append(p.label)
        b = p.bounding_box()
        bbox[p.label] = [b.min.X / 1000, b.min.Y / 1000, b.min.Z / 1000, b.max.X / 1000, b.max.Y / 1000, b.max.Z / 1000]
    meshes = []
    for i, ((g, col), (vs, fs)) in enumerate(sorted(buckets.items())):
        fn = f"{name}_{g}_{i}.npz"
        np.savez_compressed(OUT / fn, V=np.concatenate(vs), F=np.concatenate(fs))
        meshes.append(dict(file=fn, group=g, color=col, tris=int(sum(len(f) for f in fs))))
    return meshes, bbox


def handle_grasp(bbox, label):
    b = bbox[label]
    return [0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), b[2] + GRASP_DZ / 1000]


def pick_multi():
    """Key of the multi-voxel box to show: the study's 'build ... (Mx) first' pick, else its top-ranked."""
    st = json.loads((ROOT / "out/boxes_multi_study.json").read_text())
    rec = st.get("recommendation", "")
    m = re.search(r"\((M\d+)\)[^.]{0,40}\bfirst\b", rec) or re.search(r"\b[Bb]uild[^.]*?\b(M\d+)\b[^.]*?\bfirst\b", rec)
    return m.group(1) if m else st["ranking"][0]["key"]


PANEL_KEY = "C24"        # user's choice (2026-12-08): the hardware study's current top panel
BOX1_KEY = "B3"          # ... and its build-first single-voxel box
ROTOR = ("Rotating hub", "Rotating grasp handle", "Drive gear")    # parts that turn with A7


def export_panel(meta, key):
    """Panel: rotating handle/hub/drive gear turn with A7, the rest stays. A seam-centred panel (frame on the
    seam between a lower and an upper voxel) gets cell0 = (-HALF, 0): the lower voxel's centre in its frame."""
    m, bb = export_parts(ROOT / f"out/{key}/{key}_panel_open.step",
                         lambda l: "rotor" if l.startswith(ROTOR) else "panel", key)
    info = study_info(ROOT / "out/concepts.json", key)
    rec = {r["key"]: r for r in json.loads((ROOT / "out/concepts.json").read_text())}[key]
    seam = "seam" in (rec["info"].get("family", "") + " " + info["title"]).lower()
    h = next(k for k in bb if k.startswith(("Rotating grasp handle", "Grasp handle")))
    P_ = PITCH / 1000
    lo = np.min([v[:3] for v in bb.values()], 0)
    hi = np.max([v[3:] for v in bb.values()], 0)
    meta["items"][key] = dict(meshes=m, grasp=[handle_grasp(bb, h)], twist_deg=90.0, kind="panel",
                              bbox=[lo.tolist(), hi.tolist()],
                              mass_kg=(rec.get("mass_g") or 700) / 1000,
                              sites=[(0, 0), (1, 0)] if seam else [(0, 0)],
                              cell0=[-P_ / 2, 0.0] if seam else [0.0, 0.0], seam=seam, **info)
    print(key, sum(x["tris"] for x in m), "tris", "seam" if seam else "", flush=True)


def export_box1(meta, key):
    step = ROOT / f"out/{key}/{key}_box_open.step"
    m, bb = export_parts(step, lambda l: "adapter" if l.startswith("Adapter:") else "box", key)
    h = next(k for k in bb if k.startswith("Grasp handle"))
    info = study_info(ROOT / "out/boxes_single.json", key)
    lo = np.min([v[:3] for v in bb.values()], 0)
    hi = np.max([v[3:] for v in bb.values()], 0)
    meta["items"][key] = dict(meshes=m, grasp=[handle_grasp(bb, h)], mass_kg=5.0, kind="box1", sites=[(0, 0)],
                              bbox=[lo.tolist(), hi.tolist()],
                              cell0=[0.0, 0.0], **info)
    print(key, sum(x["tris"] for x in m), "tris", flush=True)


def study_info(path, key):
    rec = {r["key"]: r for r in json.loads(Path(path).read_text())}[key]
    i = rec["info"]
    return dict(title=rec["title"], tagline=i.get("tagline", ""), install=i.get("install", []),
                remove=i.get("remove", []), arms=i.get("arms", ""), mass_g=rec.get("mass_g"))


def main():
    OUT.mkdir(exist_ok=True)
    t0 = time.time()
    meta = dict(pitch=PITCH / 1000, source_note="snapshot of out/ (hardware study), read-only", items={})
    # voxel cell
    cell = voxel_cell()
    V, F = tess(cell, tol=0.4, ang=0.4)
    np.savez_compressed(OUT / "voxel_cell.npz", V=V, F=F)
    meta["voxel"] = dict(file="voxel_cell.npz", tris=int(len(F)), color=(0.86, 0.84, 0.78))
    print("voxel", len(F), "tris", f"{time.time() - t0:.1f}s", flush=True)

    # Panels: the video's pick (PANEL_KEY) plus C19 for the hardware already on the wall
    for key in dict.fromkeys([PANEL_KEY, "C19"]):
        export_panel(meta, key)
    # Single-voxel box: the video's pick (BOX1_KEY)
    export_box1(meta, BOX1_KEY)
    meta["panel_key"], meta["box1_key"] = PANEL_KEY, BOX1_KEY

    # Large (multi-voxel) box: the study's build-first pick, else its top-ranked concept
    key = pick_multi()
    step = ROOT / f"out/{key}/{key}_box_open.step"
    s0 = import_step(str(step))
    hb = {}
    for p in s0.children:
        if (p.label or "").startswith("Grasp handle"):
            bh = p.bounding_box()
            hb[p.label] = (bh.min.Y + bh.max.Y) / 2000
    order = sorted(hb, key=lambda k: hb[k])            # handles by face Y (world -> +y)
    m, bb = export_parts(step, lambda l: "box", key)
    grasps = [handle_grasp(bb, h) for h in order]
    lo = np.min([v[:3] for v in bb.values()], 0)
    hi = np.max([v[3:] for v in bb.values()], 0)
    P_ = PITCH / 1000
    # lattice cells the box covers: centres at (i*P + ox, j*P + oy) in the box face frame; the study may
    # shift the lattice by half a pitch (e.g. a two-wide box centred on a seam). Keep the offset that
    # covers the most whole cells.
    best = None
    for ox in (0.0, P_ / 2):
        for oy in (0.0, P_ / 2):
            cells = [(i, j) for i in range(-4, 5) for j in range(-4, 5)
                     if lo[0] - 0.012 <= i * P_ + ox - P_ / 2 and i * P_ + ox + P_ / 2 <= hi[0] + 0.012
                     and lo[1] - 0.012 <= j * P_ + oy - P_ / 2 and j * P_ + oy + P_ / 2 <= hi[1] + 0.012]
            if best is None or len(cells) > len(best[0]):
                best = (cells, (ox, oy))
    sites, offset = best
    i_min, j_min = min(i for i, _ in sites), min(j for _, j in sites)
    sites = [(i - i_min, j - j_min) for i, j in sites]          # cell (0, 0) = bottom-left covered voxel
    offset = (offset[0] + i_min * P_, offset[1] + j_min * P_)   # its centre in the box face frame
    info = study_info(ROOT / "out/boxes_multi.json", key)
    rec = {r["key"]: r for r in json.loads((ROOT / "out/boxes_multi.json").read_text())}[key]
    text = " ".join(info["install"]).lower()
    action, extra = "push", {}
    mh = re.search(r"(\d+(?:\.\d+)?)\s*mm (?:above|high)", text)
    if "lower" in text and mh:
        action, extra = "hang", dict(hang_mm=float(mh.group(1)))
    elif re.search(r"\b(twist|rotate)\b", text):
        mt = re.search(r"([+-]?\d+)\s*°", " ".join(info["install"]))
        action, extra = "twist", dict(twist_deg=abs(float(mt.group(1))) if mt else 90.0)
    calc = rec["info"].get("calc", {}) or {}
    mass = float(calc.get("mass_kg", calc.get("design_mass_kg", 20.0)))
    meta["items"][key] = dict(meshes=m, grasp=grasps, handles=order, mass_kg=mass, kind="boxN", sites=sites,
                              cell0=list(offset),
                              bbox=[lo.tolist(), hi.tolist()], action=action, **extra, **info)
    meta["large_key"] = key
    print(key, sum(x["tris"] for x in m), "tris; sites", sites, "cell0", np.round(offset, 4), "handles", order, "action", action, extra, flush=True)
    (OUT / "meta.json").write_text(json.dumps(meta, indent=1))
    print("done", f"{time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
