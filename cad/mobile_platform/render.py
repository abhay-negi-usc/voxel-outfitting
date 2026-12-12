"""Offscreen pyvista renders of platform layouts (concept-level envelopes, not vendor CAD)."""
from __future__ import annotations

import numpy as np
import pyvista as pv

from . import kin, layout as L

pv.OFF_SCREEN = True
PITCH = 0.30825          # Hex Box voxel lattice pitch (assets/Hex Box Cell.step)


def _obb_mesh(c, R, h):
    m = pv.Box(bounds=(-h[0], h[0], -h[1], h[1], -h[2], h[2]))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = c
    return m.transform(T, inplace=False)


def _cyl(p0, p1, r, res=40, cap=True):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L_ = float(np.linalg.norm(d))
    return pv.Cylinder(center=(p0 + p1) / 2, direction=d / L_, radius=r, height=L_, resolution=res,
                       capping=cap)


def part_meshes(design: L.Design):
    out = []
    for p in design.parts:
        if p.group == "hidden":
            continue
        if p.kind == "box":
            out.append((_obb_mesh(p.c, p.R, p.h), p.color, 1.0, True))
        else:
            out.append((_cyl(p.p0, p.p1, p.r), p.color, 1.0, False))
    # battery terminals, cabinet handles, E-stop mushroom for a bit of readability
    for p in design.parts:
        if p.name == "marine battery":
            top = p.c[2] + p.h[2]
            for dx, col in ((-0.11, "#c0392b"), (0.11, "#111111")):
                out.append((_cyl((p.c[0] + dx, p.c[1], top), (p.c[0] + dx, p.c[1], top + 0.025), 0.012),
                            col, 1.0, False))
    return out


def arm_meshes(R, t, q, with_gripper=True, jaw=0.04, payload=None):
    """Simplified iiwa 14 + 2F-85 + D415 at mount (R, t) in joint pose q (7,)."""
    q = np.asarray(q, float)
    if len(q) == 6:
        q = np.append(q, 0.0)
    k = kin.fk(q)
    W2 = lambda p: R @ p + t
    Wd = lambda d: R @ d
    z0 = R[:, 2]
    S, E, Wc, F, T = (W2(k[n]) for n in ("S", "E", "W", "F", "T"))
    ax = [Wd(a) for a in k["axes"]]
    a = ax[6]
    R7 = R @ k["R7"]
    white, grey, dark = L.C["arm"], L.C["joint"], "#55595e"
    out = []
    add = lambda m, c: out.append((m, c, 1.0, False))
    add(_cyl(t, t + 0.11 * z0, 0.105), grey)
    add(_cyl(t + 0.11 * z0, t + 0.30 * z0, 0.088), white)
    add(_cyl(S - 0.10 * ax[1], S + 0.10 * ax[1], 0.088), grey)          # A2 housing
    add(_cyl(S, S + 0.30 * (E - S), 0.08), white)
    add(_cyl(S + 0.30 * (E - S), E, 0.075), white)
    add(_cyl(E - 0.09 * ax[3], E + 0.09 * ax[3], 0.08), grey)           # A4 housing
    add(_cyl(E, E + 0.55 * (Wc - E), 0.072), white)
    add(_cyl(E + 0.55 * (Wc - E), Wc, 0.066), white)
    add(_cyl(Wc - 0.075 * ax[5], Wc + 0.075 * ax[5], 0.068), grey)      # A6 housing
    add(_cyl(Wc, F - 0.012 * a, 0.055), white)
    add(_cyl(F - 0.012 * a, F, 0.05), dark)                              # A7 flange ring
    if with_gripper:
        gx, gy = R7[:, 0], R7[:, 1]
        def gbox(cen, size, col):
            add(_obb_mesh(cen, np.stack([gx, gy, a], 1), np.asarray(size) / 2), col)
        add(_cyl(F, F + 0.012 * a, 0.0375), L.C["grip"])                 # coupling
        gbox(F + 0.012 * a + 0.032 * a, (0.090, 0.058, 0.064), L.C["grip"])
        for s in (-1, 1):
            base = F + 0.076 * a + s * (jaw / 2 + 0.012) * gx
            gbox(base + 0.02 * a + s * 0.008 * gx, (0.014, 0.024, 0.05), L.C["grip"])
            gbox(T + s * (jaw / 2 + 0.004) * gx, (0.008, 0.022, 0.038), "#111111")
        gbox(F - 0.01 * a + 0.075 * gy, (0.099, 0.023, 0.02), L.C["cam"])   # D415 on the wrist
    if payload is not None:
        out.extend(payload)
    return out


def lattice_meshes(x0, ny=4, nz=6, y0=None, color="#6f8fa3", r=0.006, depth=1):
    """Hex Box voxel lattice stand-in: the cube edges of an ny x nz x depth block whose front face
    is the plane x = x0 (the panel face)."""
    y0 = -ny * PITCH / 2 if y0 is None else y0
    xs = [x0 + i * PITCH for i in range(depth + 1)]
    ys = [y0 + j * PITCH for j in range(ny + 1)]
    zs = [k * PITCH for k in range(nz + 1)]
    segs = []
    for y in ys:
        for z in zs:
            segs.append(((xs[0], y, z), (xs[-1], y, z)))
    for x in xs:
        for z in zs:
            segs.append(((x, ys[0], z), (x, ys[-1], z)))
        for y in ys:
            segs.append(((x, y, zs[0]), (x, y, zs[-1])))
    out = []
    for p0, p1 in segs:
        out.append((_cyl(p0, p1, r, res=8), color, 1.0, False))
    return out


def panel_mesh(x_w, yc, zc, half=0.15):
    c = np.array([x_w - 0.004, yc, zc])
    m = _obb_mesh(c, np.eye(3), np.array([0.003, half - 0.004, half - 0.004]))
    out = [(m, "#b8c4cc", 1.0, True)]
    for s in (-1, 1):                       # grip tabs at the panel edges
        out.append((_obb_mesh(c + [-0.015, s * (half - 0.01), 0], np.eye(3), np.array([0.015, 0.006, 0.03])),
                    "#8e9aa3", 1.0, True))
    return out


def box_mesh(c, size=0.31):
    c = np.asarray(c, float)
    out = [(_obb_mesh(c, np.eye(3), np.full(3, size / 2)), "#d9b26f", 1.0, True)]
    for s in (-1, 1):
        out.append((_obb_mesh(c + [0, s * (size / 2 + 0.012), 0], np.eye(3), np.array([0.05, 0.012, 0.015])),
                    "#8e6c34", 1.0, True))
    return out


def floor_mesh(cx=0.3, cy=0.0, size=4.0):
    return [(pv.Plane(center=(cx, cy, -0.001), direction=(0, 0, 1), i_size=size, j_size=size), "#f6f7f8", 1.0, False)]


def render(meshes, out, view=(1.0, -1.25, 0.75), up=(0, 0, 1), focus=None, dist=None, zoom=1.0,
           size=(1600, 1100), parallel=False, labels=(), bounds=None, edge_angle=35.0, shadow_floor=True):
    p = pv.Plotter(off_screen=True, window_size=size, lighting="light_kit")
    p.set_background("white")
    allb = []
    for m, col, op, edges in meshes:
        p.add_mesh(m, color=col, opacity=op, smooth_shading=not edges, ambient=0.22, diffuse=0.85,
                   specular=0.18, specular_power=12)
        if m.n_points:
            allb.append(m.bounds)
        if edges:
            fe = m.extract_feature_edges(feature_angle=edge_angle, boundary_edges=True,
                                         non_manifold_edges=False, manifold_edges=False)
            if fe.n_points:
                p.add_mesh(fe, color="#1a1a1a", line_width=1.0, opacity=0.5)
    for pt, text in labels:
        p.add_point_labels([pt], [text], font_size=20, point_size=8, point_color="#c0392b",
                           text_color="#111111", shape_color="#ffffff", shape_opacity=0.85,
                           always_visible=True, margin=4)
    if bounds is None:
        b = np.array(allb)
        bounds = (b[:, 0].min(), b[:, 1].max(), b[:, 2].min(), b[:, 3].max(), b[:, 4].min(), b[:, 5].max())
    c = np.array(focus if focus is not None else
                 [(bounds[0] + bounds[1]) / 2, (bounds[2] + bounds[3]) / 2, (bounds[4] + bounds[5]) / 2])
    d = np.asarray(view, float)
    d /= np.linalg.norm(d)
    p.camera_position = [tuple(c + d * (dist or 8.0)), tuple(c), up]
    if parallel:
        p.enable_parallel_projection()
    p.reset_camera(bounds=bounds)
    p.camera.zoom(zoom)
    p.screenshot(out)
    p.close()
    return out
