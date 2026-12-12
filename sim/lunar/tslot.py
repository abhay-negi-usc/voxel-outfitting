"""Arm mounts built from standard 45-series aluminium T-slot extrusion (45x45 posts/rails, 45x90 outriggers),
flat 15 mm adapter plates and stock corner brackets. Tilted arms use two flat machined aluminium cheek plates
(10 mm, top edge cut at the tilt angle) under the adapter plate: still no wedges or compound-angle parts.

Buildable mount orientations (spec params alpha/beta, as in the deck family):
  alpha = 0             A1 vertical, plate flat on top of a 4-post tower ("upright")
  alpha = 90, any beta  A1 horizontal, plate bolted to the face of a 4-post tower; the tower may be turned
                        to any heading on the deck (beta = 0 front-facing, 90 side-facing)
  0 < alpha < 90        any single tilt toward heading beta: the mount (base plate + cheeks) is turned to
                        heading beta on the deck and the cheek plates' cut edge gives the tilt
Mounts whose footprint leaves the deck stand on a 10 mm base plate carried by two 45x90 outrigger rails
laid flat across the deck.
"""
from __future__ import annotations

from collections import Counter

import numpy as np

from mobile_platform import layout as L

P45, H90 = 0.045, 0.090              # profile sizes
KG45, KG90 = 1.6, 2.9                # kg/m (45x45 L, 45x90 L)
PLATE = (0.25, 0.015)                # adapter plate side, thickness
DECK_HALF = 0.419
DEPTH = 0.16                         # tower depth behind a vertical plate
BASEPLATE_T = 0.010
COL = dict(extr="#a3aab0", plate="#7f8c8d", base="#8e969d")


def axis(alpha, beta, s):
    a, b = np.deg2rad(alpha), np.deg2rad(beta)
    return np.array([np.sin(a) * np.cos(b), s * np.sin(a) * np.sin(b), np.cos(a)])


def kind(alpha):
    return "flat" if alpha < 1 else ("wall" if abs(alpha - 90) < 1 else "tilt")


def _lateral(z):
    v = np.cross([0, 0, 1.0], z)
    return v / np.linalg.norm(v) if np.linalg.norm(v) > 1e-6 else np.array([0, 1.0, 0])


def footprint(t_xy, z):
    """Plan-view corner points of the tower under/behind a plate at t_xy with A1 axis z."""
    a = PLATE[0] / 2
    if kind_of(z) == "flat":
        return np.array([t_xy + [i * a, j * a] for i in (-1, 1) for j in (-1, 1)])
    zh = z[:2] / np.linalg.norm(z[:2])
    v = np.array([-zh[1], zh[0]])
    if kind_of(z) == "tilt":
        c = t_xy - z[:2] * PLATE[1]
        return np.array([c + d * zh + u * v for d in (a * z[2], -a * z[2]) for u in (-a, a)])
    back = PLATE[1] + DEPTH
    return np.array([t_xy + d * zh + u * v for d in (0.0, -back) for u in (-a, a)])


def kind_of(z):
    return "flat" if z[2] > 0.99 else ("wall" if abs(z[2]) < 0.02 else "tilt")


def needs_outrigger(fp):
    return bool((np.abs(fp) > DECK_HALF - 0.01).any())


def min_height(alpha, beta, x_m, y_m):
    """Smallest h_p (mount centre above the deck) that the tower can realise."""
    z = axis(alpha, beta, 1)
    fp = footprint(np.array([x_m, y_m]), z)
    z0 = (P45 + BASEPLATE_T) if needs_outrigger(fp) else 0.0
    k = kind_of(z)
    if k == "flat":
        return z0 + PLATE[1]
    if k == "wall":
        return z0 + PLATE[0] / 2 + 0.01
    return z0 + PLATE[1] * z[2] + PLATE[0] / 2 * np.sin(np.arccos(z[2])) + 0.035


def _plan_R(fp):
    e = fp[1] - fp[0]
    e = np.r_[e / np.linalg.norm(e), 0.0]
    return np.stack([e, np.cross([0, 0, 1.0], e), [0, 0, 1.0]], 1)


def _plan_size(fp):
    R = _plan_R(fp)[:2, :2]
    q = (fp - fp.mean(0)) @ R
    return tuple(float(v) for v in (q.max(0) - q.min(0)))


def _bar(name, p0, p1, w=P45, hgt=P45, kgm=KG45, color=COL["extr"], group="structure"):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    n = np.linalg.norm(p1 - p0)
    zz = (p1 - p0) / n
    up = np.array([0, 0, 1.0]) if abs(zz[2]) < 0.95 else np.array([1.0, 0, 0])
    x = np.cross(up, zz)
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(zz, x), zz], 1)
    p = L.obox(name, (p0 + p1) / 2, R, (w, hgt, n), color, mass=kgm * n, group=group)
    p.profile = "45x90" if max(w, hgt) > 0.06 else "45x45"
    return p


def build(d, spec):
    """Replace the box pedestals / round adapters of a deck design with T-slot towers. Returns clashes."""
    pr = spec["params"]
    keep = [p for p in d.parts if not (p.name.endswith(" pedestal") or p.name.endswith(" adapter plate"))]
    new, clash = [], []
    a = PLATE[0] / 2
    for (R, t), lab, s in zip(d.mounts, "LR", (1, -1)):
        z = R[:, 2]
        k = kind_of(z)
        nm = f"{lab} adapter"
        plate = L.obox(f"{lab} adapter plate", t - z * PLATE[1] / 2, R, (PLATE[0], PLATE[0], PLATE[1]),
                       COL["plate"], mass=L.PLATE * 1.5 * PLATE[0] ** 2, group="structure")
        plate.profile = "plate 250x250x15"
        new.append(plate)
        fp = footprint(t[:2], z)
        z0 = L.DECK_Z
        if needs_outrigger(fp):
            # two 45x90 rails laid flat across the deck (along y) under the mount, carrying a 10 mm base plate
            xs = (fp[:, 0].min() + H90 / 2, fp[:, 0].max() - H90 / 2)
            yo = s * (np.abs(fp[:, 1]).max())
            for i, xr in enumerate(xs):
                inner = DECK_HALF - 0.22 if xr > 0.09 else 0.25      # stop short of the cabinet stack
                yi = s * min(np.abs(fp[:, 1]).min(), inner)
                new.append(_bar(f"{nm} outrigger {i}", (xr, yi, z0 + P45 / 2), (xr, yo, z0 + P45 / 2), w=H90,
                                hgt=P45, kgm=KG90))
            lo, hi = fp.min(0), fp.max(0)
            bp = L.box(f"{nm} base plate", (lo[0], lo[1], z0 + P45), (hi[0], hi[1], z0 + P45 + BASEPLATE_T),
                       COL["base"], mass=L.PLATE * (hi - lo).prod(), group="structure")
            bp.profile = f"plate {round((hi - lo)[0] * 1e3)}x{round((hi - lo)[1] * 1e3)}x10"
            new.append(bp)
            z0 += P45 + BASEPLATE_T
        elif k != "flat":
            # turned tower: 10 mm base plate bolted to the deck grid with T-nuts at the tower heading
            lo, hi = fp.min(0), fp.max(0)
            bp = L.obox(f"{nm} base plate", np.r_[fp.mean(0), z0 + BASEPLATE_T / 2], _plan_R(fp),
                        (*_plan_size(fp), BASEPLATE_T), COL["base"], mass=L.PLATE * np.prod(_plan_size(fp)),
                        group="structure")
            bp.profile = "plate {:.0f}x{:.0f}x10".format(*(np.array(_plan_size(fp)) * 1e3))
            new.append(bp)
            z0 += BASEPLATE_T
        posts = []
        if k == "flat":
            top = t[2] - PLATE[1]
            if top - z0 > 0.03:
                for i in (-1, 1):
                    for j in (-1, 1):
                        c = t[:2] + np.array([i, j]) * (a - P45 / 2)
                        posts.append((c, top))
        elif k == "wall":
            zh = z[:2] / np.linalg.norm(z[:2])
            v = _lateral(z)[:2]
            top = t[2] + a
            for dd in (PLATE[1] + P45 / 2, PLATE[1] + DEPTH - P45 / 2):
                for u in (-1, 1):
                    posts.append((t[:2] - dd * zh + u * (a - P45 / 2) * v, top))
            # plate bolts to two horizontal rails between the front posts, top ring ties the tower
            f0, f1 = (t[:2] - (PLATE[1] + P45 / 2) * zh + u * (a - P45) * v for u in (-1, 1))
            for zz in (t[2] - a + P45 / 2, t[2] + a - P45 / 2):
                new.append(_bar(f"{nm} plate rail", (*f0, zz), (*f1, zz)))
            b0, b1 = (t[:2] - (PLATE[1] + DEPTH - P45 / 2) * zh + u * (a - P45) * v for u in (-1, 1))
            new.append(_bar(f"{nm} tie rail", (*b0, top - P45 / 2), (*b1, top - P45 / 2)))
            for u in (-1, 1):
                p0 = t[:2] - (PLATE[1] + P45) * zh + u * (a - P45 / 2) * v
                p1 = t[:2] - (PLATE[1] + DEPTH - P45) * zh + u * (a - P45 / 2) * v
                new.append(_bar(f"{nm} tie rail", (*p0, top - P45 / 2), (*p1, top - P45 / 2)))
        else:   # tilt: two machined cheek plates (trapezoids, top edge cut at the tilt) under the adapter plate
            up = np.array([0, 0, 1.0])
            uh = np.r_[z[:2] / np.linalg.norm(z[:2]), 0.0]
            sa, ca = np.linalg.norm(z[:2]), z[2]
            e1 = ca * uh - sa * up
            v = np.cross(z, e1)
            Rt = np.stack([e1, v, z], 1)
            plate.R = Rt
            C = t - z * PLATE[1]                                   # plate underside centre
            top_lo = C[2] - a * sa                                 # underside height at the low (front) edge
            for j in (-1, 1):
                off = j * (a - 0.008) * v
                hs = 2 * a * sa + 0.03
                ch = L.obox(f"{nm} cheek plate", C - z * hs / 2 + off, Rt, (PLATE[0], 0.010, hs), COL["plate"],
                            mass=L.PLATE * PLATE[0] * hs, group="structure")
                ch.profile = f"machined cheek plate 10 mm, {np.degrees(np.arccos(ca)):.0f} deg edge"
                new.append(ch)
                hu = top_lo - z0
                if hu > 0.005:
                    Ru = np.stack([uh, np.cross(up, uh), up], 1)
                    cu = np.r_[C[:2], z0 + hu / 2] + off
                    up_p = L.obox(f"{nm} cheek plate", cu, Ru, (2 * a * ca, 0.010, hu), COL["plate"],
                                  mass=L.PLATE * 2 * a * ca * hu, group="structure")
                    up_p.profile = None
                    new.append(up_p)
            if top_lo - z0 > P45 + 0.005:                          # tie rails between the cheeks
                for i in (-1, 1):
                    cc = C[:2] + i * (a * ca - P45 / 2) * uh[:2]
                    p0 = np.r_[cc - (a - 0.013) * v[:2], z0 + P45 / 2]
                    p1 = np.r_[cc + (a - 0.013) * v[:2], z0 + P45 / 2]
                    new.append(_bar(f"{nm} tie rail", p0, p1))
        for i, (c, top) in enumerate(posts):
            if top - z0 > 0.02:
                new.append(_bar(f"{nm} post {i}", (*c, z0), (*c, top)))
        # knee rails halfway up tall towers
        # below the adapter plate's lower rail for a vertical plate, else below the post tops
        knee_top = (t[2] - a) if k == "wall" else min(p[1] for p in posts) if posts else z0
        if len(posts) == 4 and knee_top - z0 > 0.20:
            zm = z0 + 0.5 * (knee_top - z0)
            order = [0, 1, 3, 2]
            for i in range(4):
                c0, c1 = posts[order[i]][0], posts[order[(i + 1) % 4]][0]
                dv = (c1 - c0) / np.linalg.norm(c1 - c0)
                new.append(_bar(f"{nm} knee rail", (*(c0 + dv * P45 / 2), zm), (*(c1 - dv * P45 / 2), zm)))
    others = [p for p in keep if p.group in ("cabinet", "power", "ballast")]
    for p in new:
        for o in others:
            if L.obb_overlap(p.obb(), o.obb(), tol=0.002):
                clash.append((p.name, o.name))
    d.parts = keep + new
    d.notes.append(f"T-slot mounts ({kind(pr['alpha'])})")
    return clash


def bom(d):
    """Cut list + hardware estimate for the T-slot mount structure."""
    cuts = Counter()
    plates = Counter()
    brackets = 0
    for p in d.parts:
        prof = getattr(p, "profile", None)
        if prof is None:
            continue
        if prof.startswith(("plate", "machined")):
            plates[prof] += 1
        else:
            cuts[(prof, int(round(2 * p.h[2] * 1000 / 5.0) * 5))] += 1
            brackets += 2
    kg = sum(p.mass for p in d.parts if p.name[1:].startswith(" adapter"))
    return dict(cuts=[dict(profile=k[0], length_mm=k[1], qty=v) for k, v in sorted(cuts.items())],
                plates=[dict(part=k, qty=v) for k, v in plates.items()],
                corner_brackets=brackets, total_length_m=sum(k[1] * v for k, v in cuts.items()) / 1000,
                mass_kg=kg)
