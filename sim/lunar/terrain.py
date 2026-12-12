"""Procedural lunar terrain: cratered regolith heightfield, boulders, starfield and Earth textures.

The grid is non-uniform (x = a*u + b*u^3): ~0.12 m spacing around the work site, ~2 m at the 240 m
horizon. A flat work pad (radius PAD_R) holds the voxel structure and the robot's path. Everything
is deterministic (seeded) and cached in sim/assets/.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from scipy.ndimage import map_coordinates, zoom

from .paths import ASSETS

EXTENT = 120.0          # half size [m]
N = 640                 # grid points per side
A_LIN = 38.0            # centre spacing = A_LIN * du
PAD_C = (-0.6, 0.0)     # work pad centre (world x, y)
PAD_R = 6.5             # flat inside, blends out to PAD_R + 4 m
SEED = 7


def _axis():
    u = np.linspace(-1, 1, N)
    return A_LIN * u + (EXTENT - A_LIN) * u ** 3


def _noise(shape, cells, rng, order=3):
    g = rng.standard_normal((cells, cells))
    z = zoom(g, (shape[0] / cells, shape[1] / cells), order=order)
    return z[: shape[0], : shape[1]]


@lru_cache(maxsize=1)
def heightfield():
    """Returns (xs, ys, H) with H[i, j] = height at (xs[i], ys[j])."""
    path = ASSETS / "terrain_hf.npz"
    if path.exists():
        d = np.load(path)
        return d["xs"], d["ys"], d["H"]
    rng = np.random.default_rng(SEED)
    xs = ys = _axis()
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    # fBm on a uniform helper grid sampled at the (non-uniform) world positions
    M = 1024
    H = np.zeros_like(X)
    for cells, amp in ((6, 3.5), (14, 1.0), (40, 0.30), (110, 0.07), (300, 0.018), (700, 0.006)):
        g = _noise((M, M), cells, rng)
        ii = (X + EXTENT) / (2 * EXTENT) * (M - 1)
        jj = (Y + EXTENT) / (2 * EXTENT) * (M - 1)
        H += amp * map_coordinates(g, [ii, jj], order=1)
    # distant highlands: raise the horizon
    R = np.hypot(X, Y)
    H += 9.0 * np.clip((R - 45) / 70, 0, 1) ** 2 * (0.6 + 0.4 * np.sin(np.arctan2(Y, X) * 3 + 1.0))
    # craters (fresh: bowl + raised rim + ejecta skirt)
    for _ in range(60):
        r0 = float(np.exp(rng.uniform(np.log(0.5), np.log(9.0))))
        cx, cy = rng.uniform(-60, 60, 2)
        if np.hypot(cx - PAD_C[0], cy - PAD_C[1]) < PAD_R + r0 + 2:
            continue
        d = np.hypot(X - cx, Y - cy) / r0
        depth = 0.22 * r0
        bowl = np.where(d < 1, -depth * (1 - d ** 2), 0.0)
        rim = 0.07 * r0 * np.exp(-((d - 1.0) / 0.18) ** 2)
        skirt = np.where(d > 1, 0.035 * r0 * np.exp(-(d - 1) / 0.6), 0.0)
        H += bowl + rim + skirt
    # small fresh craters close in (visible in close shots)
    for _ in range(120):
        r0 = float(rng.uniform(0.15, 0.9))
        cx, cy = rng.uniform(-18, 18, 2)
        if np.hypot(cx - PAD_C[0], cy - PAD_C[1]) < PAD_R + 1:
            continue
        d = np.hypot(X - cx, Y - cy) / r0
        H += np.where(d < 1, -0.18 * r0 * (1 - d ** 2), 0.0) + 0.05 * r0 * np.exp(-((d - 1.0) / 0.25) ** 2)
    # flatten the work pad (keep ~1 cm micro-relief)
    dp = np.hypot(X - PAD_C[0], Y - PAD_C[1])
    w = np.clip((dp - PAD_R) / 4.0, 0, 1)
    w = w * w * (3 - 2 * w)
    H0 = H[np.unravel_index(np.argmin(dp), dp.shape)]
    micro = 0.006 * map_coordinates(_noise((M, M), 500, rng), [(X + EXTENT) / (2 * EXTENT) * (M - 1),
                                                               (Y + EXTENT) / (2 * EXTENT) * (M - 1)], order=1)
    H = (H - H0) * w + micro * (1 - w)
    np.savez_compressed(path, xs=xs, ys=ys, H=H.astype(np.float32))
    return xs, ys, H.astype(np.float32)


def height_at(x, y):
    xs, ys, H = heightfield()
    i = np.interp(x, xs, np.arange(len(xs)))
    j = np.interp(y, ys, np.arange(len(ys)))
    return map_coordinates(H, [np.atleast_1d(i), np.atleast_1d(j)], order=1)


def mesh():
    """Vertices, triangle indices, normals and UVs (texture repeats every 8 m)."""
    xs, ys, H = heightfield()
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    V = np.stack([X, Y, H], -1).reshape(-1, 3).astype(np.float32)
    gx = np.gradient(H, xs, axis=0)
    gy = np.gradient(H, ys, axis=1)
    Nn = np.stack([-gx, -gy, np.ones_like(H)], -1)
    Nn /= np.linalg.norm(Nn, axis=-1, keepdims=True)
    UV = (np.stack([X, Y], -1) / 8.0).reshape(-1, 2).astype(np.float32)
    i = np.arange(N - 1)
    a = (i[:, None] * N + i[None, :]).ravel()
    b, c, d = a + N, a + 1, a + N + 1
    F = np.stack([np.stack([a, b, d], 1), np.stack([a, d, c], 1)], 1).reshape(-1, 3).astype(np.int32)
    return V, F, Nn.reshape(-1, 3).astype(np.float32), UV


def regolith_texture(size=2048):
    path = ASSETS / "regolith.png"
    if path.exists():
        return str(path)
    rng = np.random.default_rng(SEED + 1)
    img = np.zeros((size, size))
    for cells, amp in ((8, 0.35), (32, 0.25), (128, 0.18), (512, 0.12), (2048, 0.10)):
        g = rng.standard_normal((cells, cells))
        z = zoom(g, size / cells, order=3, mode="grid-wrap")[:size, :size]
        img += amp * z
    img = (img - img.mean()) / img.std()
    # sparse bright/dark pebbles
    peb = np.zeros_like(img)
    k = rng.integers(0, size, (9000, 2))
    peb[k[:, 0], k[:, 1]] = rng.choice([-2.5, 2.0], 9000)
    from scipy.ndimage import gaussian_filter
    img += gaussian_filter(peb, 1.2) * 3
    v = np.clip(0.50 + 0.07 * img, 0.25, 0.8)
    rgb = np.stack([v * 1.00, v * 0.985, v * 0.96], -1)
    Image.fromarray((rgb * 255).astype(np.uint8)).save(path)
    return str(path)


def starfield_env(w=2048, h=1024):
    """Dark equirect map for metal reflections (stars + faint Earthshine band)."""
    path = ASSETS / "env_stars.png"
    if path.exists():
        return str(path)
    rng = np.random.default_rng(SEED + 2)
    img = np.zeros((h, w, 3), np.float32) + 0.006
    n = 2500
    ys, xs = rng.integers(0, h, n), rng.integers(0, w, n)
    img[ys, xs] = rng.uniform(0.3, 1.0, (n, 1))
    img[h // 2:, :] = 0.03            # lower hemisphere: dim grey regolith
    Image.fromarray((np.clip(img, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)).save(path)
    return str(path)


def earth_texture(w=1024, h=512):
    path = ASSETS / "earth.png"
    if path.exists():
        return str(path)
    rng = np.random.default_rng(SEED + 3)
    lat = np.linspace(np.pi / 2, -np.pi / 2, h)[:, None]
    lon = np.linspace(-np.pi, np.pi, w)[None, :]
    land = np.zeros((h, w))
    for cells, amp in ((5, 1.0), (12, 0.5), (40, 0.25)):
        g = rng.standard_normal((cells, cells * 2))
        land += amp * zoom(g, (h / cells, w / (2 * cells)), order=3)[:h, :w]
    land = land > 0.55
    clouds = np.zeros((h, w))
    for cells, amp in ((8, 1.0), (30, 0.5), (90, 0.3)):
        g = rng.standard_normal((cells, cells * 2))
        clouds += amp * zoom(g, (h / cells, w / (2 * cells)), order=3)[:h, :w]
    clouds = np.clip((clouds - 0.2) * 1.2, 0, 1) * (0.6 + 0.4 * np.cos(lat * 2) ** 2)
    ocean = np.array([0.05, 0.16, 0.42])
    ground = np.array([0.30, 0.36, 0.18])
    ice = np.abs(lat) > 1.25
    rgb = np.where(land[..., None], ground, ocean)
    rgb = np.where(ice[..., None] & np.ones((1, w, 1), bool), np.array([0.9, 0.92, 0.95]), rgb)
    rgb = rgb * (1 - clouds[..., None]) + clouds[..., None] * 0.95
    Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8)).save(path)
    return str(path)


def sphere(radius, n_lat=48, n_lon=96):
    lat = np.linspace(-np.pi / 2, np.pi / 2, n_lat + 1)
    lon = np.linspace(-np.pi, np.pi, n_lon + 1)
    LA, LO = np.meshgrid(lat, lon, indexing="ij")
    P = np.stack([np.cos(LA) * np.cos(LO), np.cos(LA) * np.sin(LO), np.sin(LA)], -1)
    V = (radius * P).reshape(-1, 3).astype(np.float32)
    Nn = P.reshape(-1, 3).astype(np.float32)
    UV = np.stack([(LO + np.pi) / (2 * np.pi), (LA + np.pi / 2) / np.pi], -1).reshape(-1, 2).astype(np.float32)
    W = n_lon + 1
    F = []
    for i in range(n_lat):
        for j in range(n_lon):
            a, b = i * W + j, (i + 1) * W + j
            F += [(a, a + 1, b + 1), (a, b + 1, b)]
    return V, np.array(F, np.int32), Nn, UV


def rocks(n=320):
    """One merged mesh of boulders (smooth low-frequency shapes, vertex normals) on the terrain."""
    rng = np.random.default_rng(SEED + 4)
    base_V, base_F, _, _ = sphere(1.0, 10, 18)
    Vs, Ns, Fs, off = [], [], [], 0
    k = 0
    while k < n:
        r = float(np.exp(rng.uniform(np.log(0.03), np.log(0.55))))
        ang = rng.uniform(0, 2 * np.pi)
        dist = rng.uniform(PAD_R + 0.5, 45.0) if rng.random() < 0.8 else rng.uniform(PAD_R - 3.0, PAD_R + 0.5)
        if dist < PAD_R:
            r = min(r, 0.12)
        x, y = PAD_C[0] + dist * np.cos(ang), PAD_C[1] + dist * np.sin(ang)
        if -2.6 < x < 1.2 and abs(y) < 2.6:
            continue
        # smooth lumpy shape: a few random low-order lobes
        P = base_V.astype(float)
        disp = np.ones(len(P))
        for _ in range(4):
            d = rng.standard_normal(3)
            d /= np.linalg.norm(d)
            disp += rng.uniform(0.08, 0.22) * np.clip(P @ d, 0, None) ** 2
        disp -= 0.25 * np.clip(-P[:, 2], 0, None) ** 3          # flatter underside
        sc = r * rng.uniform(0.75, 1.25, 3) * np.array([1, 1, rng.uniform(0.45, 0.8)])
        V = P * disp[:, None] * sc
        c, s_ = np.cos(rng.uniform(0, 6.3)), np.sin(rng.uniform(0, 6.3))
        Rm = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        V = V @ Rm.T
        V += [x, y, float(height_at(x, y)[0]) + 0.15 * sc[2]]
        Vs.append(V)
        Fs.append(base_F + off)
        off += len(V)
        k += 1
    V = np.concatenate(Vs)
    F = np.concatenate(Fs)
    Nn = np.zeros_like(V)
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    for i in range(3):
        np.add.at(Nn, F[:, i], fn)
    Nn /= np.linalg.norm(Nn, axis=1, keepdims=True) + 1e-12
    return V.astype(np.float32), F.astype(np.int32), Nn.astype(np.float32)


def stars(n=2500, radius=900.0):
    rng = np.random.default_rng(SEED + 5)
    v = rng.standard_normal((n, 3))
    v[:, 2] = np.abs(v[:, 2]) + 0.05
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    mag = rng.uniform(0.25, 1.0, n) ** 3
    return (v * radius).astype(np.float32), (0.45 + 1.6 * mag).astype(np.float32), mag


def preview(path):
    xs, ys, H = heightfield()
    h = (H - H.min()) / (H.max() - H.min())
    Image.fromarray((h * 255).astype(np.uint8)).save(path)
