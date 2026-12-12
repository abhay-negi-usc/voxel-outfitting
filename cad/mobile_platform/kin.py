"""KUKA LBR iiwa 14 R820 kinematics: FK, analytic SRS inverse kinematics, Jacobian, manipulability.

Units: metres, radians. Arm-local frame: origin at the mounting face centre, +Z along axis A1.
Chain (zero pose = straight 'candle' along +Z; A2/A4/A6 parallel):
    Rz(q1) . Tz(0.36) . Ry(q2) . Rz(q3) . Tz(0.42) . Ry(q4) . Rz(q5) . Tz(0.40) . Ry(q6) . Rz(q7)
    . Tz(0.126) [flange] . Tz(TOOL) [TCP between the 2F-85 pads]
Lengths and axis limits from the KUKA LBR iiwa data sheet (C=360, D=420, E=400 mm; A1/3/5 +-170,
A2/4/6 +-120, A7 +-175 deg). Joint sign conventions differ from KUKA's, which does not matter here
because every limit is symmetric.

IK: the elbow sits on a circle parametrised by the arm angle psi; for a given TCP position and
approach direction (tool Z; roll about it is left to A7) every psi gives one geometric arm pose
and up to 8 joint-space branches (sign of q2, q4, q6), which differ only in which joint limits
they hit. A target is reachable at psi if any branch respects the limits.
"""
from __future__ import annotations

import numpy as np

D_BS, D_SE, D_EW, D_WF = 0.36, 0.42, 0.40, 0.126
TOOL = 0.150                       # flange -> 2F-85 pad centre (coupling + gripper), approx.
D_WT = D_WF + TOOL                 # wrist centre -> TCP
LIM_ROLL = np.deg2rad(170.0)       # A1, A3, A5
LIM_PITCH = np.deg2rad(120.0)      # A2, A4, A6
MASS = 29.9                        # kg, data sheet

# Lumped masses (kg) for CG / stability. Base + A1 housing are fixed to the mount; the rest move.
M_FIXED = 10.4                     # base, A1 link, media flange share; at 0.18 m along A1
M_SHOULDER = 4.0                   # A2 housing, at S
M_UPPER = 7.5                      # A3 + A4 housings, at S + 0.7 (E - S)
M_FORE = 4.0                       # A5 link, at mid forearm
M_WRIST = 4.0                      # A6 + A7, at W + 0.05 a
M_TOOL = 1.1                       # 2F-85 + coupling + D415 + bracket, at flange + 0.07 a

# Collision spheres along the moving links: (segment, fraction, radius)
SPHERES = [("SE", 0.35, 0.075), ("SE", 0.65, 0.075), ("SE", 1.0, 0.08),
           ("EW", 0.3, 0.068), ("EW", 0.65, 0.068), ("EW", 1.0, 0.068),
           ("WF", 0.6, 0.06),
           ("FT", 0.25, 0.062), ("FT", 0.6, 0.055), ("FT", 0.85, 0.03)]
N_SPH = len(SPHERES)


def _unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def rz(t):
    c, s = np.cos(t), np.sin(t)
    o, z = np.ones_like(t), np.zeros_like(t)
    return np.stack([np.stack([c, -s, z], -1), np.stack([s, c, z], -1), np.stack([z, z, o], -1)], -2)


def ry(t):
    c, s = np.cos(t), np.sin(t)
    o, z = np.ones_like(t), np.zeros_like(t)
    return np.stack([np.stack([c, z, s], -1), np.stack([z, o, z], -1), np.stack([-s, z, c], -1)], -2)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def fk(q: np.ndarray) -> dict:
    """q (..., 7) -> frames/points in the arm-local frame. Returns dict with S, E, W, F, T (TCP),
    axes z1..z7 and the rotation R07."""
    q = np.asarray(q, float)
    R1 = rz(q[..., 0])
    R2 = R1 @ ry(q[..., 1])
    R3 = R2 @ rz(q[..., 2])
    R4 = R3 @ ry(q[..., 3])
    R5 = R4 @ rz(q[..., 4])
    R6 = R5 @ ry(q[..., 5])
    R7 = R6 @ rz(q[..., 6])
    sh = q.shape[:-1]
    S = np.broadcast_to(np.array([0, 0, D_BS]), sh + (3,))
    E = S + D_SE * R3[..., :, 2]
    W = E + D_EW * R5[..., :, 2]
    a = R7[..., :, 2]
    F = W + D_WF * a
    T = W + D_WT * a
    axes = [np.broadcast_to(np.array([0, 0, 1.0]), sh + (3,)), R1[..., :, 1], R3[..., :, 2],
            R3[..., :, 1], R5[..., :, 2], R5[..., :, 1], a]
    return dict(S=S, E=E, W=W, F=F, T=T, a=a, axes=axes, R7=R7)


def manipulability(S, E, W, T, z_axes) -> np.ndarray:
    """Yoshikawa w = sqrt(det(J J^T)) of the 6x7 geometric Jacobian at the TCP."""
    origins = [np.zeros_like(S), S, S, E, E, W, W]
    cols = []
    for z, o in zip(z_axes, origins):
        cols.append(np.concatenate([np.cross(z, T - o), z], -1))
    J = np.stack(cols, -1)                              # (..., 6, 7)
    JJt = J @ np.swapaxes(J, -1, -2)
    d = np.linalg.det(JJt)
    return np.sqrt(np.clip(d, 0, None))


def ik_family(P: np.ndarray, A: np.ndarray, n_psi: int = 24) -> dict:
    """Analytic IK over the self-motion circle.

    P (N,3) TCP targets and A (N,3) approach directions, both in the arm-local frame.
    Returns arrays of shape (N, n_psi[, ...]): ok (joint limits + reach), w (manipulability),
    points S, E, W, F, T (for collision / CG), and q (base branch, 6 joints; A7 free).
    """
    P = np.asarray(P, float)
    A = _unit(np.asarray(A, float))
    N = len(P)
    Wc = P - D_WT * A
    S = np.array([0, 0, D_BS])
    v = Wc - S
    L = np.linalg.norm(v, axis=-1)
    reach = (L < D_SE + D_EW - 1e-3) & (L > abs(D_SE - D_EW) + 0.05)
    Ls = np.clip(L, 0.06, D_SE + D_EW - 1e-3)
    vh = v / Ls[:, None]
    h = (D_SE**2 - D_EW**2 + Ls**2) / (2 * Ls)
    r = np.sqrt(np.clip(D_SE**2 - h**2, 0, None))
    ref = np.where(np.abs(vh[:, 2:3]) > 0.98, np.array([[1.0, 0, 0]]), np.array([[0, 0, 1.0]]))
    u1 = _unit(ref - (ref * vh).sum(-1, keepdims=True) * vh)
    u2 = np.cross(vh, u1)
    psi = np.linspace(-np.pi, np.pi, n_psi, endpoint=False)
    cp, sp = np.cos(psi)[None, :, None], np.sin(psi)[None, :, None]
    C = S + h[:, None] * vh                                             # (N,3)
    E = C[:, None, :] + r[:, None, None] * (cp * u1[:, None, :] + sp * u2[:, None, :])  # (N,K,3)
    Wk = np.broadcast_to(Wc[:, None, :], E.shape)
    Ak = np.broadcast_to(A[:, None, :], E.shape)
    Sk = np.broadcast_to(S, E.shape)
    e1 = (E - S) / D_SE
    f = (Wk - E) / D_EW
    # shoulder
    q2 = np.arccos(np.clip(e1[..., 2], -1, 1))
    q1 = np.arctan2(e1[..., 1], e1[..., 0])
    R12 = rz(q1) @ ry(q2)
    fl = np.einsum("...ji,...j->...i", R12, f)
    q4 = np.arccos(np.clip(fl[..., 2], -1, 1))
    q3 = np.arctan2(fl[..., 1], fl[..., 0])
    R04 = R12 @ rz(q3) @ ry(q4)
    al = np.einsum("...ji,...j->...i", R04, Ak)
    q6 = np.arccos(np.clip(al[..., 2], -1, 1))
    q5 = np.arctan2(al[..., 1], al[..., 0])
    pitch_ok = (q2 <= LIM_PITCH) & (q4 <= LIM_PITCH) & (q6 <= LIM_PITCH)
    # branches: b2 flips (q1+pi, q3+pi); b4 flips (q3+pi, q5+pi); b6 flips (q5+pi)
    roll_ok = np.zeros_like(pitch_ok)
    for b2 in (0, 1):
        o1 = np.abs(wrap(q1 + np.pi * b2)) <= LIM_ROLL
        for b4 in (0, 1):
            o3 = np.abs(wrap(q3 + np.pi * (b2 + b4))) <= LIM_ROLL
            for b6 in (0, 1):
                o5 = np.abs(wrap(q5 + np.pi * (b4 + b6))) <= LIM_ROLL
                roll_ok |= o1 & o3 & o5
    ok = reach[:, None] & pitch_ok & roll_ok
    # Jacobian axes for the base branch (geometry is branch-independent)
    R1 = rz(q1)
    R3 = R12 @ rz(q3)
    R5 = R04 @ rz(q5)
    z_axes = [np.broadcast_to(np.array([0, 0, 1.0]), E.shape), R1[..., :, 1], e1, R3[..., :, 1], f,
              R5[..., :, 1], Ak]
    T = np.broadcast_to(P[:, None, :], E.shape)
    w = manipulability(Sk, E, Wk, T, z_axes)
    F = Wk + D_WF * Ak
    q = np.stack([q1, q2, q3, q4, q5, q6], -1)
    return dict(ok=ok, w=w, S=Sk, E=E, W=Wk, F=F, T=T, A=Ak, q=q)


def sphere_points(S, E, W, F, T):
    """Collision sphere centres (..., N_SPH, 3) and radii (N_SPH,)."""
    seg = {"SE": (S, E), "EW": (E, W), "WF": (W, F), "FT": (F, T)}
    pts = [seg[s][0] + fr * (seg[s][1] - seg[s][0]) for s, fr, _ in SPHERES]
    return np.stack(pts, -2), np.array([r for *_, r in SPHERES])


def moving_moment(S, E, W, F, A, payload: float):
    """Sum of m * position (..., 3) and total moving mass for the lumped arm model + payload."""
    m_pos = (M_SHOULDER * S + M_UPPER * (S + 0.7 * (E - S)) + M_FORE * (E + 0.5 * (W - E))
             + M_WRIST * (W + 0.05 * A) + M_TOOL * (F + 0.07 * A)
             + payload * (F + (TOOL) * A))
    return m_pos, M_SHOULDER + M_UPPER + M_FORE + M_WRIST + M_TOOL + payload


def w_reference(n: int = 400_000, seed: int = 0) -> float:
    """Normalisation: high percentile of w over uniformly sampled joint space."""
    rng = np.random.default_rng(seed)
    lim = np.array([170, 120, 170, 120, 170, 120, 175]) * np.pi / 180
    q = rng.uniform(-lim, lim, (n, 7))
    k = fk(q)
    w = manipulability(k["S"], k["E"], k["W"], k["T"], k["axes"])
    return float(np.max(w))


if __name__ == "__main__":
    # self-test: IK -> FK round trip and w consistency
    rng = np.random.default_rng(1)
    lim = np.array([170, 120, 170, 120, 170, 120, 175]) * np.pi / 180
    q = rng.uniform(-lim, lim, (2000, 7))
    k = fk(q)
    sol = ik_family(k["T"], k["a"], n_psi=72)
    i = np.arange(len(q))
    # the true elbow is somewhere on the circle: nearest psi sample should be close
    d = np.linalg.norm(sol["E"] - k["E"][:, None, :], axis=-1).min(1)
    print("elbow on circle: median/95% dist", np.median(d), np.percentile(d, 95))
    # FK of IK joint solution reproduces TCP + approach
    qq = np.concatenate([sol["q"], np.zeros(sol["q"].shape[:-1] + (1,))], -1)
    k2 = fk(qq)
    errp = np.linalg.norm(k2["T"] - sol["T"], axis=-1)
    erra = np.linalg.norm(k2["a"] - sol["A"], axis=-1)
    print("FK(IK) pos err max", errp.max(), "approach err max", erra.max())
    w_fk = manipulability(k2["S"], k2["E"], k2["W"], k2["T"], k2["axes"])
    print("w from IK axes vs FK axes max diff", np.abs(w_fk - sol["w"]).max())
    print("reachable fraction", sol["ok"].any(1).mean())
    print("w_ref", w_reference())
