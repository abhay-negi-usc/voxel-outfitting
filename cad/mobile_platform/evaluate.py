"""Task-space manipulability evaluation of a platform Design.

For every task target (TCP position + required approach direction) and each arm, the analytic IK
sweeps the elbow self-motion circle; a pose counts only if it respects joint limits, is free of
collisions with the platform, the floor and the task's environment (wall / table), and keeps the
whole robot statically stable (CG + task-force shift inside the wheel support rectangle by a
margin), with the other arm stowed. The target's value is the best normalised Yoshikawa
manipulability v = w / w_ref over those poses (0 if none).

Tasks (world frame, base on the floor at the origin, +X forward):
  wall      vertical lattice face at standoff x_w, approach +X (into the face), panel 3 kg, 50 N
  wall_pair same face, panel held by both arms at +-0.15 m (one voxel pitch apart), 50 N total
  table     top-down picks on a 0.75 m table whose edge is at x_e, 2 kg, 20 N
  floor     top-down picks on the floor in front of the base, 2 kg, 20 N
  box       bimanual carry of a 0.31 m (one voxel) box by side handles, 8 kg
Standoffs (x_w, x_e) are free for a mobile base: each design is scored at its best one.
"""
from __future__ import annotations

import numpy as np

from . import kin, layout as L

G = 9.81
W_REF = 0.1593            # max w over 400k uniform joint samples (kin.w_reference())
MIN_MARGIN = 0.03         # m, static stability margin required for a pose to count
TASKS = {
    "wall": dict(payload=3.0, force=50.0),
    "wall_pair": dict(payload=1.5, force=50.0),
    "table": dict(payload=2.0, force=20.0),
    "floor": dict(payload=2.0, force=20.0),
    "box": dict(payload=4.0, force=20.0),
}
TABLE_Z = 0.75
BOX = 0.31
BOX_GRIP = 0.18           # handle TCP offset from the box centre along Y
PANEL_HALF = 0.15
PROFILES = {
    "balanced": dict(wall=0.2, wall_pair=0.2, box=0.2, table=0.2, floor=0.2),     # optimisation objective
    "outfitting": dict(wall=0.25, wall_pair=0.30, box=0.25, table=0.10, floor=0.10),
    "general": dict(wall=0.10, wall_pair=0.05, box=0.25, table=0.35, floor=0.25),
}


# ------------------------------------------------------------------ geometry helpers
def _arm_obstacles(design: L.Design, arm: int):
    lab = "LR"[arm]
    obs = []
    for p in design.parts:
        if not p.collide:
            continue
        own = p.name.startswith(lab + " ") and ("iiwa base" in p.name or "adapter" in p.name)
        c, R, h = p.obb()
        obs.append((c, R, h, own))
    return obs


def _hit_obbs(X, r, obs, n_skip=3):
    """X (..., NS, 3) sphere centres, r (NS,). Returns bool (...) any sphere inside any OBB."""
    hit = np.zeros(X.shape[:-2], bool)
    for c, R, h, own in obs:
        Xs = X[..., n_skip:, :] if own else X
        rs = r[n_skip:] if own else r
        Q = np.abs((Xs - c) @ R)
        inside = np.all(Q <= h + rs[:, None], axis=-1)
        hit |= inside.any(-1)
    return hit


def _hit_env(X, r, env):
    """Floor always; plus wall (x_w per target) or table (x_e per target)."""
    hit = (X[..., 2] - r < -0.005).any(-1)
    if env is None:
        return hit
    kind, val = env
    shape = (-1,) + (1,) * (X.ndim - 2)
    v = val.reshape(shape)
    if kind == "wall":
        hit |= (X[..., :-1, 0] + r[:-1] > v + 0.005).any(-1)        # fingertip sphere may touch
    elif kind == "table":
        hit |= ((X[..., 0] + r > v) & (X[..., 2] - r < TABLE_Z - 0.005)).any(-1)
    return hit


def _to_world(R, t, X):
    return X @ R.T + t


# ------------------------------------------------------------------ stow pose
def stow_pose(design: L.Design, arm: int, avoid=None):
    """Compact collision-free folded pose: minimises height, width and overhang past the deck.
    `avoid` = (X, r) spheres of the other arm's stow pose."""
    R, t = design.mounts[arm]
    q1 = np.deg2rad(np.arange(-165, 166, 15))
    q2 = np.deg2rad(np.arange(-105, 106, 15))
    q4 = np.deg2rad([-120, -105, 105, 120])
    q6 = np.deg2rad(np.arange(-120, 121, 30))
    g = np.stack(np.meshgrid(q1, q2, [0.0], q4, [0.0], q6, [0.0], indexing="ij"), -1).reshape(-1, 7)
    k = kin.fk(g)
    X, r = kin.sphere_points(k["S"], k["E"], k["W"], k["F"], k["T"])
    Xw = _to_world(R, t, X)
    bad = _hit_obbs(Xw, r, _arm_obstacles(design, arm)) | _hit_env(Xw, r, None)
    if avoid is not None:
        Xo, ro = avoid
        d = np.linalg.norm(Xw[:, :, None, :] - Xo[None, None], axis=-1)
        bad |= (d < r[None, :, None] + ro[None, None, :] + 0.02).any((1, 2))
    top = (Xw[..., 2] + r).max(-1)
    over_y = np.maximum(np.abs(Xw[..., 1]) + r - 0.419, 0)
    over_x = np.maximum(np.abs(Xw[..., 0]) + r - 0.419, 0)
    side = np.sign(t[1]) if abs(t[1]) > 1e-3 else 1.0
    cross = np.maximum(-side * Xw[..., 1] + r - 0.05, 0)
    cost = (2.0 * np.maximum(top - 1.3, 0) + 0.5 * top + 3.0 * over_y.max(-1) + 3.0 * over_x.max(-1)
            + 1.0 * (over_y + over_x).mean(-1) + 1.5 * cross.max(-1) + 1000 * bad)
    i = int(np.argmin(cost))
    pts = dict(S=k["S"][i], E=k["E"][i], W=k["W"][i], F=k["F"][i], T=k["T"][i], a=k["a"][i])
    mp, _ = kin.moving_moment(pts["S"], pts["E"], pts["W"], pts["F"], pts["a"], 0.0)
    return dict(q=g[i], X=Xw[i], r=r, mp=mp @ R.T + t * _moving_mass(0.0),
                ok=not bad[i], world={k_: _to_world(R, t, v[None])[0] for k_, v in pts.items() if k_ != "a"})


def stow_both(design):
    s0 = stow_pose(design, 0)
    s1 = stow_pose(design, 1, avoid=(s0["X"], s0["r"]))
    return [s0, s1]


def _moving_mass(payload):
    return kin.M_SHOULDER + kin.M_UPPER + kin.M_FORE + kin.M_WRIST + kin.M_TOOL + payload


# ------------------------------------------------------------------ per-arm evaluation
NSEC = 4                  # elbow sectors kept per target (best pose in each quarter of the psi circle)


def eval_arm(design, arm, P, A, env, task, other_mp, n_psi=24, chunk=3000):
    """P, A (N,3) world targets/approaches. Keeps the best valid pose in each of NSEC elbow sectors
    so bimanual checks can pick a non-colliding pair. Returns v (N,) = best over sectors, and per
    sector: vs (N,NSEC), X sphere centres (N,NSEC,NS,3), mp moving moment without payload
    (N,NSEC,3), q (N,NSEC,6)."""
    assert n_psi % NSEC == 0
    R, t = design.mounts[arm]
    obs = _arm_obstacles(design, arm)
    m_f, mp_f = design.fixed_mass()
    m_mov = _moving_mass(0.0)
    pay, force = TASKS[task]["payload"], TASKS[task]["force"]
    M_tot = m_f + 2 * m_mov + pay
    N = len(P)
    out_vs = np.zeros((N, NSEC))
    out_X = np.zeros((N, NSEC, kin.N_SPH, 3))
    out_mp = np.zeros((N, NSEC, 3))
    out_q = np.zeros((N, NSEC, 6))
    reach = np.zeros(N, bool)
    free = np.zeros(N, bool)
    per = n_psi // NSEC
    for s in range(0, N, chunk):
        sl = slice(s, min(N, s + chunk))
        n = sl.stop - sl.start
        Pl = (P[sl] - t) @ R
        Al = A[sl] @ R
        sol = kin.ik_family(Pl, Al, n_psi)
        X, r = kin.sphere_points(sol["S"], sol["E"], sol["W"], sol["F"], sol["T"])
        Xw = _to_world(R, t, X)
        envs = None if env is None else (env[0], env[1][sl])
        col = _hit_obbs(Xw, r, obs) | _hit_env(Xw, r, envs)
        mp, _ = kin.moving_moment(sol["S"], sol["E"], sol["W"], sol["F"], sol["A"], 0.0)
        mpw = mp @ R.T + t * m_mov
        Tw = P[sl][:, None, :]
        cg = (mp_f + other_mp + mpw + pay * Tw) / M_tot
        shift = force * Tw[..., 2] / (M_tot * G)
        margin = np.minimum(L.SUPPORT_X - (np.abs(cg[..., 0]) + shift), L.SUPPORT_Y - np.abs(cg[..., 1]))
        valid = sol["ok"] & ~col & (margin >= MIN_MARGIN)
        v = np.where(valid, sol["w"] / W_REF, -1.0)
        j = np.argmax(v.reshape(n, NSEC, per), 2) + np.arange(NSEC) * per     # (n, NSEC)
        ii = np.arange(n)[:, None]
        out_vs[sl] = np.maximum(v[ii, j], 0)
        out_X[sl] = Xw[ii, j]
        out_mp[sl] = mpw[ii, j]
        out_q[sl] = sol["q"][ii, j]
        reach[sl] = sol["ok"].any(1)
        free[sl] = (sol["ok"] & ~col).any(1)
    best = np.argmax(out_vs, 1)
    rr = kin.sphere_points(np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3))[1]
    return dict(v=out_vs.max(1), vs=out_vs, best=best, X=out_X, mp=out_mp, q=out_q, reach=reach,
                free=free, r=rr)


def pair_ok(design, resL, iL, resR, iR, task, TL, TR, return_choice=False, chunk=4000):
    """Bimanual value min(vL, vR) over the NSEC x NSEC elbow-sector combinations that are both
    valid, free of arm-arm contact and statically stable together (0 if none)."""
    m_f, mp_f = design.fixed_mass()
    pay, force = TASKS[task]["payload"], TASKS[task]["force"]
    M_tot = m_f + 2 * _moving_mass(0.0) + 2 * pay
    r = resL["r"]
    rr = r[:, None] + r[None, :]
    n = len(iL)
    best_v = np.zeros(n)
    choice = np.zeros((n, 2), int)
    for s in range(0, n, chunk):
        sl = slice(s, min(n, s + chunk))
        a, b = iL[sl], iR[sl]
        vL, vR = resL["vs"][a], resR["vs"][b]                       # (m,NSEC)
        XL, XR = resL["X"][a], resR["X"][b]                         # (m,NSEC,NS,3)
        val = np.minimum(vL[:, :, None], vR[:, None, :])             # (m,NSEC,NSEC)
        ok = val > 0
        d = np.linalg.norm(XL[:, :, None, :, None, :] - XR[:, None, :, None, :, :], axis=-1)
        ok &= ~(d < rr).any((-1, -2))
        tl, tr = TL[sl], TR[sl]
        cg = (mp_f + resL["mp"][a][:, :, None, :] + resR["mp"][b][:, None, :, :]
              + pay * (tl + tr)[:, None, None, :]) / M_tot
        shift = (force * 0.5 * (tl[:, 2] + tr[:, 2]) / (M_tot * G))[:, None, None]
        margin = np.minimum(L.SUPPORT_X - (np.abs(cg[..., 0]) + shift), L.SUPPORT_Y - np.abs(cg[..., 1]))
        ok &= margin >= MIN_MARGIN
        val = np.where(ok, val, 0.0).reshape(len(a), -1)
        k = np.argmax(val, 1)
        best_v[sl] = val[np.arange(len(a)), k]
        choice[sl] = np.stack([k // NSEC, k % NSEC], 1)
    return (best_v, choice) if return_choice else best_v


# ------------------------------------------------------------------ robot envelope vs environment
def robot_front(design, below=None):
    xs = []
    for p in design.parts:
        if p.group in ("detail",):
            continue
        cs = p.corners()
        if below is not None:
            if cs[:, 2].min() >= below:
                continue
        xs.append(cs[:, 0].max())
    return max(xs)


def _box_hits_robot(design, Cn):
    """Box (cube BOX) at centres Cn (N,3) vs platform OBBs and floor (5x5x5 point lattice)."""
    u = np.linspace(-BOX / 2, BOX / 2, 5)
    lat = np.stack(np.meshgrid(u, u, u, indexing="ij"), -1).reshape(-1, 3)
    X = Cn[:, None, :] + lat[None]
    r = np.full(len(lat), 0.04)
    obs = [(c, R, h, False) for (c, R, h) in design.obstacles()]
    return _hit_obbs(X[:, None], r, obs)[:, 0] | (Cn[:, 2] - BOX / 2 < 0)


# ------------------------------------------------------------------ main
def evaluate(design: L.Design, g=0.05, n_psi=24, stand_step=0.05, keep_maps=True):
    stow = stow_both(design)
    res = dict(key=design.key, name=design.name, family=design.family, params=design.params)
    eps = 1e-9

    # ---- wall
    ys = np.round(np.arange(-0.9, 0.9 + eps, g), 4)
    zs = np.round(np.arange(0.10, 2.0 + eps, g), 4)
    x_min = max(0.44, robot_front(design) + 0.02)
    xws = np.round(np.arange(np.ceil(x_min / stand_step) * stand_step, 1.50 + eps, stand_step), 4)
    Yg, Zg = np.meshgrid(ys, zs, indexing="ij")
    nY, nZ = Yg.shape
    P = np.concatenate([np.stack([np.full(Yg.size, xw), Yg.ravel(), Zg.ravel()], 1) for xw in xws])
    A = np.tile([1.0, 0, 0], (len(P), 1))
    env = ("wall", P[:, 0].copy())
    wl = [eval_arm(design, a, P, A, env, "wall", stow[1 - a]["mp"], n_psi) for a in (0, 1)]
    vL = wl[0]["v"].reshape(len(xws), nY, nZ)
    vR = wl[1]["v"].reshape(len(xws), nY, nZ)
    single = np.maximum(vL, vR)
    s_wall = single.mean((1, 2))
    k = int(np.argmax(s_wall))
    res["wall"] = dict(score=float(s_wall[k]), standoff=float(xws[k]), by_standoff=s_wall.tolist(),
                       standoffs=xws.tolist(), coverage=float((single[k] > 0).mean()),
                       area=float((single[k] > 0).sum() * g * g),
                       lost_to_stability=float(((wl[0]["free"] | wl[1]["free"]).reshape(single.shape)[k]
                                                & (single[k] == 0)).mean()))
    # ---- wall pair (panel centre c, grasps at c +- PANEL_HALF along Y)
    sh = int(round(PANEL_HALF / g))
    pair = np.zeros((len(xws), nY, nZ))
    idx = np.arange(len(P)).reshape(len(xws), nY, nZ)
    iL = idx[:, 2 * sh:, :].ravel()            # left grasp at y + h  -> centre index j - sh
    iR = idx[:, :nY - 2 * sh, :].ravel()
    pv = pair_ok(design, wl[0], iL, wl[1], iR, "wall_pair", P[iL], P[iR])
    pair[:, sh:nY - sh, :] = pv.reshape(len(xws), nY - 2 * sh, nZ)
    inner = pair[:, sh:nY - sh, :]
    s_pair = inner.mean((1, 2))
    kp = int(np.argmax(s_pair))
    res["wall_pair"] = dict(score=float(s_pair[kp]), standoff=float(xws[kp]), by_standoff=s_pair.tolist(),
                            coverage=float((inner[kp] > 0).mean()),
                            area=float((inner[kp] > 0).sum() * g * g))
    if keep_maps:
        res["maps_wall"] = dict(ys=ys, zs=zs, vL=vL[k], vR=vR[k], single=single[k], pair=pair[kp],
                                x_single=float(xws[k]), x_pair=float(xws[kp]))

    # ---- table
    zt = TABLE_Z + 0.03
    xe_min = max(0.44, robot_front(design, below=TABLE_Z) + 0.02)
    xes = np.round(np.arange(np.ceil(xe_min / stand_step) * stand_step, 1.20 + eps, stand_step), 4)
    dx = np.round(np.arange(0.05, 0.65 + eps, g), 4)
    DX, Yt = np.meshgrid(dx, ys, indexing="ij")
    P = np.concatenate([np.stack([xe + DX.ravel(), Yt.ravel(), np.full(DX.size, zt)], 1) for xe in xes])
    A = np.tile([0, 0, -1.0], (len(P), 1))
    env = ("table", np.repeat(xes, DX.size))
    tb = [eval_arm(design, a, P, A, env, "table", stow[1 - a]["mp"], n_psi) for a in (0, 1)]
    st = np.maximum(tb[0]["v"], tb[1]["v"]).reshape(len(xes), *DX.shape)
    s_tab = st.mean((1, 2))
    kt = int(np.argmax(s_tab))
    res["table"] = dict(score=float(s_tab[kt]), edge=float(xes[kt]), coverage=float((st[kt] > 0).mean()),
                        area=float((st[kt] > 0).sum() * g * g), by_edge=s_tab.tolist(), edges=xes.tolist())
    if keep_maps:
        res["maps_table"] = dict(xs=xes[kt] + dx, ys=ys, v=st[kt])

    # ---- floor
    xf = np.round(np.arange(0.45, 1.45 + eps, g), 4)
    Xf, Yf = np.meshgrid(xf, ys, indexing="ij")
    P = np.stack([Xf.ravel(), Yf.ravel(), np.full(Xf.size, 0.04)], 1)
    A = np.tile([0, 0, -1.0], (len(P), 1))
    fl = [eval_arm(design, a, P, A, None, "floor", stow[1 - a]["mp"], n_psi) for a in (0, 1)]
    sf = np.maximum(fl[0]["v"], fl[1]["v"]).reshape(Xf.shape)
    res["floor"] = dict(score=float(sf.mean()), coverage=float((sf > 0).mean()), area=float((sf > 0).sum() * g * g),
                        x_reach=float(xf[(sf > 0).any(1)].max()) if (sf > 0).any() else 0.0)
    if keep_maps:
        res["maps_floor"] = dict(xs=xf, ys=ys, v=sf)

    # ---- bimanual box
    gb = max(g, 0.1) if g > 0.05 else 0.1
    bx = np.round(np.arange(0.45, 1.45 + eps, gb), 4)
    by = np.round(np.arange(-0.5, 0.5 + eps, gb), 4)
    bz = np.round(np.arange(0.25, 1.85 + eps, gb), 4)
    Bx, By, Bz = np.meshgrid(bx, by, bz, indexing="ij")
    Cn = np.stack([Bx.ravel(), By.ravel(), Bz.ravel()], 1)
    PL = Cn + [0, BOX_GRIP, 0]
    PR = Cn - [0, BOX_GRIP, 0]
    bl = eval_arm(design, 0, PL, np.tile([0, -1.0, 0], (len(Cn), 1)), None, "box", stow[1]["mp"], n_psi)
    br = eval_arm(design, 1, PR, np.tile([0, 1.0, 0], (len(Cn), 1)), None, "box", stow[0]["mp"], n_psi)
    ii = np.arange(len(Cn))
    pb = pair_ok(design, bl, ii, br, ii, "box", PL, PR)
    pb = np.where(_box_hits_robot(design, Cn), 0.0, pb).reshape(Bx.shape)
    res["box"] = dict(score=float(pb.mean()), coverage=float((pb > 0).mean()),
                      volume=float((pb > 0).sum() * gb ** 3))
    if keep_maps:
        res["maps_box"] = dict(xs=bx, ys=by, zs=bz, v=pb)

    # ---- aggregate scores
    for prof, wts in PROFILES.items():
        res[f"score_{prof}"] = float(sum(wts[z] * res[z]["score"] for z in wts))

    # ---- mass, envelope, stability
    m_f, mp_f = design.fixed_mass()
    mp_st = stow[0]["mp"] + stow[1]["mp"]
    M = m_f + 2 * _moving_mass(0.0)
    cg = (mp_f + mp_st) / M
    pts = [p.corners() for p in design.parts if p.group not in ("hidden", "detail")]
    for s in stow:
        pts.append(s["X"] + s["r"][:, None])
        pts.append(s["X"] - s["r"][:, None])
    allp = np.concatenate(pts)
    res["mass"] = dict(total=float(M), payload=float(design.payload_mass()), rating=L.PAYLOAD_RATING,
                       structure=float(design.structure_mass()))
    res["stow"] = dict(cg=cg.tolist(), margin=float(min(L.SUPPORT_X - abs(cg[0]), L.SUPPORT_Y - abs(cg[1]))),
                       height=float(allp[:, 2].max()),
                       width=float(allp[:, 1].max() - allp[:, 1].min()),
                       length=float(allp[:, 0].max() - allp[:, 0].min()),
                       front=float(allp[:, 0].max()), q=[s["q"].tolist() for s in stow],
                       ok=[bool(s["ok"]) for s in stow])
    res["mount"] = [dict(t=t.tolist(), axis=R[:, 2].tolist()) for R, t in design.mounts]
    res["worst_reach"] = worst_reach(design, stow)
    res["camera"] = camera_occlusion(design, stow)
    res["_stow"] = stow
    return res


def worst_reach(design, stow, payload=10.0):
    """Static margin with both arms stretched horizontally forward at shoulder height holding
    `payload` each (an abuse case the controller must prevent or the base must survive)."""
    m_f, mp_f = design.fixed_mass()
    M = m_f + 2 * (_moving_mass(0.0) + payload)
    mp = mp_f.copy()
    for R, t in design.mounts:
        S = t + kin.D_BS * R[:, 2]
        d = np.array([1.0, 0, 0])
        E, W = S + kin.D_SE * d, S + (kin.D_SE + kin.D_EW) * d
        F, T = W + kin.D_WF * d, W + kin.D_WT * d
        mp = mp + (kin.M_SHOULDER * S + kin.M_UPPER * (S + 0.7 * (E - S)) + kin.M_FORE * (E + 0.5 * (W - E))
                   + kin.M_WRIST * (W + 0.05 * d) + kin.M_TOOL * (F + 0.07 * d) + payload * T)
    cg = mp / M
    return float(L.SUPPORT_X - abs(cg[0]))


OAK_HFOV, OAK_VFOV = 80.0, 55.0    # OAK-D (Pro) stereo pair, approx.


def camera_occlusion(design, stow, rng=3.0, step=0.02):
    """Fraction of each OAK-D's frustum rays (level, 80 x 55 deg) blocked by the robot itself
    within `rng` metres, with the arms stowed."""
    obs = [p.obb() for p in design.parts if p.group not in ("hidden", "detail", "sensor") and p.name not in ("tyre", "rim")]
    out = {}
    for name, x0, fwd in (("front", 0.45, 1.0), ("rear", -0.45, -1.0)):
        cam = np.array([x0, 0.0, 0.33])
        h = np.deg2rad(np.linspace(-OAK_HFOV / 2, OAK_HFOV / 2, 33))
        v = np.deg2rad(np.linspace(-OAK_VFOV / 2, OAK_VFOV / 2, 21))
        H, V = np.meshgrid(h, v, indexing="ij")
        d = np.stack([fwd * np.cos(V) * np.cos(H), np.cos(V) * np.sin(H), np.sin(V)], -1).reshape(-1, 3)
        t = np.arange(0.02, rng, step)
        X = cam + d[:, None, :] * t[None, :, None]                      # (rays, steps, 3)
        blocked = np.zeros(X.shape[:2], bool)
        for c, R, hh in obs:
            Q = np.abs((X - c) @ R)
            blocked |= np.all(Q <= hh, -1)
        for s_ in stow:
            for xc, rr in zip(s_["X"], s_["r"]):
                blocked |= np.linalg.norm(X - xc, axis=-1) <= rr
        floor = X[..., 2] <= 0
        first_floor = np.where(floor.any(1), floor.argmax(1), X.shape[1])
        first_block = np.where(blocked.any(1), blocked.argmax(1), X.shape[1])
        out[name] = float((first_block < first_floor).mean())
    return out
