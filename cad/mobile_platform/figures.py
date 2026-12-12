"""Renders + maps for the platform layout options -> out/platform/img/ and out/platform/poses.json.

    ../.venv/bin/python -m mobile_platform.figures          # from cad/, after refine
"""
from __future__ import annotations

import json
import pickle

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

from . import evaluate as E, kin, layout as L, render as Rn  # noqa: E402
from .sweep import OUT  # noqa: E402

IMG = OUT / "img"
RAMP = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]
CMAP = LinearSegmentedColormap.from_list("blue", RAMP)
NONE = "#eef0f2"
INK, MUTE, RULE = "#121212", "#4b5560", "#d5dde2"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": RULE,
                     "axes.labelcolor": MUTE, "xtick.color": MUTE, "ytick.color": MUTE,
                     "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlecolor": INK})


def load():
    with open(OUT / "options.pkl", "rb") as f:
        F = pickle.load(f)
    designs = {k: L.make(r["family"], k, name=r["name"], **r["params"]) for k, r in F.items()}
    return F, designs


# ------------------------------------------------------------------ poses
def wall_pose(d, r, stow):
    m = r["maps_wall"]
    xw = m["x_pair"]
    pair = m["pair"]
    ys, zs = m["ys"], m["zs"]
    best = None
    for yc in (0.0, Rn.PITCH, -Rn.PITCH):
        for k in range(1, 6):
            zc = (k + 0.5) * Rn.PITCH
            iy, iz = np.abs(ys - yc).argmin(), np.abs(zs - zc).argmin()
            v = pair[iy, iz] - 0.05 * abs(yc) - 0.02 * abs(zc - 1.08)
            if pair[iy, iz] > 0 and (best is None or v > best[0]):
                best = (v, yc, zc)
    if best is None:
        iy, iz = np.unravel_index(np.argmax(pair), pair.shape)
        best = (pair[iy, iz], ys[iy], zs[iz])
    _, yc, zc = best
    return pair_pose(d, stow, np.array([[xw, yc + E.PANEL_HALF, zc]]), np.array([[xw, yc - E.PANEL_HALF, zc]]),
                     np.array([[1.0, 0, 0]]), np.array([[1.0, 0, 0]]), ("wall", np.array([xw])), "wall_pair") + (xw, yc, zc)


def box_pose(d, r, stow):
    m = r["maps_box"]
    v = m["v"].copy()
    X, Y, Z = np.meshgrid(m["xs"], m["ys"], m["zs"], indexing="ij")
    sc = np.where(v > 0, v - 0.15 * np.abs(Y) - 0.08 * np.abs(Z - 1.0), -1)
    i = np.unravel_index(np.argmax(sc), v.shape)
    c = np.array([X[i], Y[i], Z[i]])
    out = pair_pose(d, stow, (c + [0, E.BOX_GRIP, 0])[None], (c - [0, E.BOX_GRIP, 0])[None],
                    np.array([[0, -1.0, 0]]), np.array([[0, 1.0, 0]]), None, "box")
    return out + (c,)


def pair_pose(d, stow, PL, PR, AL, AR, env, task):
    rl = E.eval_arm(d, 0, PL, AL, env, task, stow[1]["mp"], n_psi=72)
    rr = E.eval_arm(d, 1, PR, AR, env, task, stow[0]["mp"], n_psi=72)
    v, ch = E.pair_ok(d, rl, np.array([0]), rr, np.array([0]), task, PL, PR, return_choice=True)
    if v[0] <= 0:      # fall back to each arm's own best
        ch = np.array([[rl["best"][0], rr["best"][0]]])
    qL = np.append(rl["q"][0, ch[0, 0]], 0.0)
    qR = np.append(rr["q"][0, ch[0, 1]], 0.0)
    return qL, qR, float(v[0])


def floor_pose(d, r, stow):
    m = r["maps_floor"]
    Xf, Yf = np.meshgrid(m["xs"], m["ys"], indexing="ij")
    sc = np.where(m["v"] > 0, m["v"] - 0.4 * np.abs(Yf - 0.3) - 0.1 * Xf, -9)
    i = np.unravel_index(np.argmax(sc), sc.shape)
    P = np.array([[Xf[i], Yf[i], 0.04]])
    res = E.eval_arm(d, 0, P, np.array([[0, 0, -1.0]]), None, "floor", stow[1]["mp"], n_psi=72)
    return np.append(res["q"][0, res["best"][0]], 0.0), float(res["v"][0]), P[0]


# ------------------------------------------------------------------ renders
def scene(d, qs, extra=(), floor=2.6, floor_c=(0.35, 0.0)):
    ms = Rn.part_meshes(d) + Rn.floor_mesh(cx=floor_c[0], cy=floor_c[1], size=floor)
    for (R, t), q in zip(d.mounts, qs):
        ms += Rn.arm_meshes(R, t, q)
    return ms + list(extra)


def ortho(ms, out, view, up, center, scale, size=(700, 640)):
    import pyvista as pv
    p = pv.Plotter(off_screen=True, window_size=size, lighting="light_kit")
    p.set_background("white")
    for m, col, op, edges in ms:
        p.add_mesh(m, color=col, opacity=op, smooth_shading=not edges, ambient=0.25, diffuse=0.85, specular=0.15)
        if edges:
            fe = m.extract_feature_edges(feature_angle=35, boundary_edges=True, non_manifold_edges=False,
                                         manifold_edges=False)
            if fe.n_points:
                p.add_mesh(fe, color="#1a1a1a", line_width=1.0, opacity=0.45)
    c = np.asarray(center, float)
    p.camera_position = [tuple(c + 10 * np.asarray(view, float)), tuple(c), up]
    p.enable_parallel_projection()
    p.camera.parallel_scale = scale
    p.screenshot(out)
    p.close()


def renders(F, designs):
    IMG.mkdir(parents=True, exist_ok=True)
    poses = {}
    for k, d in designs.items():
        r = F[k]
        stow = E.stow_both(d)
        qs_stow = [s["q"] for s in stow]
        qL, qR, vw, xw, yc, zc = wall_pose(d, r, stow)
        bL, bR, vb, c = box_pose(d, r, stow)
        fq, vf, fp = floor_pose(d, r, stow)
        poses[k] = dict(wall=dict(x=xw, y=yc, z=zc, v=vw), box=dict(c=c.tolist(), v=vb), floor=dict(p=fp.tolist(), v=vf))
        # hero: panel on a voxel lattice, both arms
        lat = Rn.lattice_meshes(xw, ny=5, nz=6) + Rn.panel_mesh(xw, yc, zc)
        Rn.render(scene(d, [qL, qR], lat, floor=3.2, floor_c=(0.5, 0)), str(IMG / f"{k}_hero.png"),
                  view=(-0.22, -1.0, 0.36), size=(1500, 1000), zoom=1.08,
                  bounds=(-0.55, xw + 0.35, -0.95, 0.95, 0.0, 1.9))
        # bimanual box + floor pick (right arm stowed when picking with the left)
        Rn.render(scene(d, [bL, bR], Rn.box_mesh(c), floor=2.6), str(IMG / f"{k}_box.png"),
                  view=(0.9, -1.0, 0.55), size=(1000, 850), zoom=1.15,
                  bounds=(-0.5, max(1.0, c[0] + 0.3), -0.8, 0.8, 0.0, 1.6))
        Rn.render(scene(d, [fq, qs_stow[1]], [(Rn._obb_mesh(fp + [0, 0, -0.005], np.eye(3), np.array([0.03, 0.03, 0.035])),
                                                 "#d9b26f", 1.0, True)], floor=2.6), str(IMG / f"{k}_floor.png"),
                  view=(0.6, -1.0, 0.5), size=(1000, 850), zoom=1.15, bounds=(-0.5, 1.4, -0.8, 0.8, 0.0, 1.5))
        # stowed: iso + common-scale orthographic side / front / top
        st = scene(d, qs_stow, floor=1.6, floor_c=(0, 0))
        Rn.render(st, str(IMG / f"{k}_stow.png"), view=(1.0, -1.15, 0.65), size=(900, 900), zoom=1.05,
                  bounds=(-0.6, 0.9, -0.7, 0.7, 0.0, 1.55))
        st_nf = scene(d, qs_stow, floor=0.001)
        ortho(st_nf, str(IMG / f"{k}_side.png"), (0, -1, 0), (0, 0, 1), (0.25, 0, 0.8), 0.9)
        ortho(st_nf, str(IMG / f"{k}_front.png"), (1, 0, 0), (0, 0, 1), (0, 0, 0.8), 0.9)
        ortho(st_nf, str(IMG / f"{k}_top.png"), (0, 0, 1), (1, 0, 0), (0.25, 0, 0.8), 0.9)
        print(k, "rendered", poses[k], flush=True)
    (OUT / "poses.json").write_text(json.dumps(poses, default=float))
    return poses


def lineup(F, designs, order):
    """All options side by side, stowed, one scene."""
    ms = []
    gap = 1.55
    for i, k in enumerate(order):
        d = designs[k]
        stow = E.stow_both(d)
        dy = (i - (len(order) - 1) / 2) * gap
        sh = lambda m: m.translate((0, dy, 0), inplace=False)
        for m, c, o, e in scene(d, [s["q"] for s in stow], floor=0.001):
            ms.append((sh(m), c, o, e))
    import pyvista as pv
    ms.append((pv.Plane(center=(0.2, 0, -0.001), direction=(0, 0, 1), i_size=1.25, j_size=gap * len(order) - 0.15),
               "#f6f7f8", 1.0, False))
    labels = [((0.1, (i - (len(order) - 1) / 2) * gap, 1.75), k) for i, k in enumerate(order)]
    Rn.render(ms, str(IMG / "lineup.png"), view=(1.0, -0.30, 0.30), size=(2400, 760), zoom=1.0, parallel=True,
              labels=labels, bounds=(-0.6, 0.9, -gap * len(order) / 2, gap * len(order) / 2, 0, 1.75))


# ------------------------------------------------------------------ maps
def maps(F, designs):
    IMG.mkdir(parents=True, exist_ok=True)
    for k, r in F.items():
        d = designs[k]
        fig, ax = plt.subplots(1, 4, figsize=(16, 4.6), gridspec_kw=dict(width_ratios=[1.0, 0.82, 0.82, 0.9]),
                               layout="constrained")
        kw = dict(cmap=CMAP, vmin=0, vmax=1, shading="nearest")

        def show(a, x, y, v):
            a.set_facecolor(NONE)
            vv = np.ma.masked_where(v <= 0, v)
            return a.pcolormesh(x, y, vv.T, **kw)

        m = r["maps_wall"]
        im = show(ax[0], m["ys"], m["zs"], m["single"])
        if (m["pair"] > 0).any():
            ax[0].contour(m["ys"], m["zs"], (m["pair"] > 0).T.astype(float), levels=[0.5], colors=INK, linewidths=1.4)
        for g in np.arange(-2.5, 2.6) * Rn.PITCH:
            ax[0].axvline(g, color="white", lw=0.6, alpha=0.8)
        for g in np.arange(0, 7) * Rn.PITCH:
            ax[0].axhline(g, color="white", lw=0.6, alpha=0.8)
        ax[0].set_title(f"Lattice face (grid = voxel faces)\nface {m['x_single']:.2f} m ahead; outline = two-arm panel",
                        loc="left")
        ax[0].set_xlabel("y (m), + left")
        ax[0].set_ylabel("height z (m)")
        ax[0].set_xlim(0.92, -0.92)
        ax[0].set_aspect("equal")

        t = r["maps_table"]
        show(ax[1], t["xs"], t["ys"], t["v"])
        ax[1].set_title(f"Table 0.75 m, top-down\nedge {r['table']['edge']:.2f} m ahead", loc="left")
        f = r["maps_floor"]
        show(ax[2], f["xs"], f["ys"], f["v"])
        ax[2].set_title("Floor, top-down\n(dashed = bumper)", loc="left")
        for a in ax[1:3]:
            a.set_xlabel("x (m), forward")
            a.set_ylabel("y (m)")
            a.set_ylim(-0.92, 0.92)
            a.set_aspect("equal")
            a.axvline(0.419, color=MUTE, lw=1, ls="--")
        ax[1].set_xlim(0.4, 1.9)
        ax[2].set_xlim(0.4, 1.5)

        b = r["maps_box"]
        vb = b["v"].max(1)
        show(ax[3], b["xs"], b["zs"], vb)
        ax[3].set_title("Two-arm box (0.31 m cube)\nside view, best over y", loc="left")
        ax[3].set_xlabel("box centre x (m)")
        ax[3].set_ylabel("box centre z (m)")
        ax[3].set_aspect("equal")
        ax[3].set_xlim(0.4, 1.5)
        ax[3].axvline(0.419, color=MUTE, lw=1, ls="--")
        cb = fig.colorbar(im, ax=ax, fraction=0.012, pad=0.005)
        cb.set_label("manipulability w / w_max (blank = not reachable)", color=MUTE)
        cb.outline.set_edgecolor(RULE)
        fig.savefig(IMG / f"{k}_maps.png", dpi=130, bbox_inches="tight", facecolor="white")
        plt.close(fig)


if __name__ == "__main__":
    F, designs = load()
    maps(F, designs)
    renders(F, designs)
    order = sorted(F, key=lambda k: -F[k]["score_balanced"])
    lineup(F, designs, sorted(F))
