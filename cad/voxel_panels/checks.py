"""Geometric verification against the real voxel STEP geometry:
  * static interference of every installed part with the voxel (should be ~0)
  * insertion sweep: rigid parts of the 'insert' state translated along +Z must not collide
    with the voxel at any height (compliant snap elements are reported separately)
"""
from __future__ import annotations

from build123d import Pos, Shape

from .common import Part
from .voxel import voxel_cell


def _bb_overlap(a, b, pad=0.0) -> bool:
    return not (a.max.X + pad < b.min.X or b.max.X + pad < a.min.X or
                a.max.Y + pad < b.min.Y or b.max.Y + pad < a.min.Y or
                a.max.Z + pad < b.min.Z or b.max.Z + pad < a.min.Z)


def overlap_volume(a: Shape, b: Shape) -> float:
    if not _bb_overlap(a.bounding_box(), b.bounding_box()):
        return 0.0
    try:
        r = a & b
        return 0.0 if r is None else float(r.volume)
    except Exception:
        return -1.0  # boolean failure -> flag


def interference(parts: list[Part], min_vol: float = 0.2, vox=None) -> list[dict]:
    vox = vox or voxel_cell().solids()
    hits = []
    for p in parts:
        for i, v in enumerate(vox):
            vol = overlap_volume(p.shape, v)
            if vol > min_vol or vol < 0:
                hits.append(dict(part=p.name, voxel_solid=i, volume_mm3=round(vol, 3),
                                 intended=p.intended_contact, rigid=p.rigid))
    return hits


def insertion_sweep(parts: list[Part], heights=(30, 24, 20, 16, 13, 10, 8, 6, 4, 2, 1, 0.3),
                    min_vol: float = 0.2, vox=None) -> dict:
    vox = vox or voxel_cell().solids()
    rigid_hits, compliant_hits = [], []
    for h in heights:
        for p in parts:
            s = Pos(0, 0, h) * p.shape
            for i, v in enumerate(vox):
                vol = overlap_volume(s, v)
                if vol > min_vol or vol < 0:
                    rec = dict(height=h, part=p.name, voxel_solid=i, volume_mm3=round(vol, 3))
                    (rigid_hits if p.rigid else compliant_hits).append(rec)
    return dict(rigid=rigid_hits, compliant=compliant_hits)


def pullout_engagement(parts: list[Part], prefixes: tuple[str, ...], dz: float = 1.0, vox=None) -> list[dict]:
    """Lift each retention element by dz (pull-out direction) and measure overlap with the
    voxel. Every element must collide, or else it is not actually holding anything."""
    vox = vox or voxel_cell().solids()
    out = []
    for p in parts:
        if not p.name.startswith(prefixes):
            continue
        s = Pos(0, 0, dz) * p.shape
        vol = sum(max(overlap_volume(s, v), 0.0) for v in vox)
        out.append(dict(part=p.name, overlap_mm3=round(vol, 2), engaged=vol > 0.2))
    return out


def path_sweep(parts: list[Part], path: list, min_vol: float = 0.2, vox=None) -> dict:
    """Like insertion_sweep, but along an arbitrary path of rigid poses (callables that move a
    shape), for concepts that tilt, slide or swing the panel in."""
    vox = vox or voxel_cell().solids()
    rigid_hits, compliant_hits = [], []
    for i, pose in enumerate(path):
        for p in parts:
            s = pose(p.shape)
            for j, v in enumerate(vox):
                vol = overlap_volume(s, v)
                if vol > min_vol or vol < 0:
                    rec = dict(height=f"pose {i}", part=p.name, voxel_solid=j, volume_mm3=round(vol, 3))
                    (rigid_hits if p.rigid else compliant_hits).append(rec)
    return dict(rigid=rigid_hits, compliant=compliant_hits)
