"""Offscreen pyvista renderer for build123d shapes (CAD-style shading + feature edges)."""
from __future__ import annotations

import numpy as np
import pyvista as pv
from build123d import Box, Pos, Shape

pv.OFF_SCREEN = True
# id -> (shape, mesh). Holding the shape keeps it alive, so its id cannot be reused by a
# different object (an id-only cache returned stale meshes for new shapes).
_CACHE: dict[int, tuple[Shape, pv.PolyData]] = {}


def to_poly(shape: Shape, tol: float = 0.25, ang: float = 0.25) -> pv.PolyData | None:
    key = id(shape)
    hit = _CACHE.get(key)
    if hit is not None and hit[0] is shape:
        return hit[1]
    verts, tris = shape.tessellate(tol, ang)
    if not tris:
        return None
    V = np.array([[v.X, v.Y, v.Z] for v in verts], float)
    T = np.asarray(tris, dtype=np.int64)
    F = np.hstack([np.full((len(T), 1), 3), T]).ravel()
    poly = pv.PolyData(V, F)
    _CACHE[key] = (shape, poly)
    return poly


def cut(shape: Shape, keep_box: tuple) -> Shape | None:
    """Intersect a shape with an axis-aligned box ((cx,cy,cz),(sx,sy,sz)) for sections."""
    (cx, cy, cz), (sx, sy, sz) = keep_box
    try:
        r = shape & (Pos(cx, cy, cz) * Box(sx, sy, sz))
    except Exception:
        return None
    return r if r is not None and r.volume > 1e-6 else None


def render(items: list[tuple], out: str, view=(1.0, -1.3, 0.9), up=(0, 0, 1),
           bounds=None, zoom: float = 1.0, size=(1600, 1150), parallel: bool = False,
           edges: bool = True, labels: list[tuple] = (), title: str | None = None,
           edge_angle: float = 35.0) -> str:
    """items: (shape, colour[, opacity]). view: direction from focus toward the camera.
    labels: ((x,y,z), text)."""
    p = pv.Plotter(off_screen=True, window_size=size, lighting="light_kit")
    p.set_background("white")
    allb = []
    for it in items:
        shape, color = it[0], it[1]
        opacity = it[2] if len(it) > 2 else 1.0
        if shape is None:
            continue
        m = to_poly(shape)
        if m is None:
            continue
        allb.append(m.bounds)
        p.add_mesh(m, color=color, opacity=opacity, smooth_shading=False, ambient=0.22,
                   diffuse=0.85, specular=0.15)
        if edges:
            fe = m.extract_feature_edges(feature_angle=edge_angle, boundary_edges=True,
                                         non_manifold_edges=False, manifold_edges=False)
            if fe.n_points:
                p.add_mesh(fe, color="#1a1a1a", line_width=1.0, opacity=0.55 * opacity)
    for pt, text in labels:
        p.add_point_labels([pt], [text], font_size=22, point_size=10, point_color="#c0392b",
                           text_color="#111111", shape_color="#ffffff", shape_opacity=0.85,
                           always_visible=True, margin=4)
    if bounds is None and allb:
        b = np.array(allb)
        bounds = (b[:, 0].min(), b[:, 1].max(), b[:, 2].min(), b[:, 3].max(), b[:, 4].min(),
                  b[:, 5].max())
    cx, cy, cz = (bounds[0] + bounds[1]) / 2, (bounds[2] + bounds[3]) / 2, (bounds[4] + bounds[5]) / 2
    d = np.asarray(view, float)
    d /= np.linalg.norm(d)
    p.camera_position = [(cx + d[0] * 1000, cy + d[1] * 1000, cz + d[2] * 1000), (cx, cy, cz), up]
    if parallel:
        p.enable_parallel_projection()
    p.reset_camera(bounds=bounds)
    p.camera.zoom(zoom)
    if title:
        p.add_text(title, position="upper_left", font_size=13, color="#1b2631")
    p.enable_anti_aliasing("ssaa")
    p.screenshot(out)
    p.close()
    return out
