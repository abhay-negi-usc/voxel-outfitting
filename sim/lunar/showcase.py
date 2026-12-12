"""Top-4 showcase: one lunar video for the Round 2 leaders. The rover carries a lidded panel container on each side
of the deck. All four designs share the transport phase (drive to a staging pose in front of the wall); from the
moment an arm reaches into a container the video splits into a 2x2 grid, one design per quadrant, each with its
own grasp: open the lid, pick the top panel, lift it out, swing it to the carry pose, close the lid, drive up to the
wall and install it (the rest is lunar.rdemo's install plan, time-shifted).

    .venv/bin/python -m lunar.run showcase:R2-RD --clean             # full run (the shared part comes from this one)
    .venv/bin/python -m lunar.run showcase:R3-RD --clean --from 12.5  # quadrant runs: frames from the split only
    cd ../cad && ../.venv/bin/python lunar_showcase.py                 # -> out/lunar_showcase/
"""
from __future__ import annotations

import numpy as np

from . import plan as PL
from . import robot as RB

RB.CONTAINERS, RB.STATIC_LIDS = True, False
PL.use_design()                         # the planner's platform obstacles now include the two containers
from . import rdemo as RD               # noqa: E402
from .paths import kin                  # noqa: E402

TOP4 = RD.TOP5[:4]
T_DRIVE, T_SPLIT = 12.0, 12.5           # shared transport ends / the arm starts for the pick
STAGE_X = -2.35                         # staging: base this far in front of the wall face
OLD_T = 11.0                            # rdemo's plan: base arrives at its install pose (t_drive1)
LIFT = 0.30                             # pick: lift the panel straight up out of the container [m]
OPEN_DEG = 118.0                        # lid opening angle


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def Rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def staging():
    ys = PL.payload_center_y(TOP4[0], *RD.SITE)
    return STAGE_X, ys


def shared_base():
    xs, ys = staging()
    start = (xs - 4.6, ys - 3.0, np.deg2rad(28.0))
    drive, total = PL.base_path(start, (xs, ys, 0.0), 0.0, T_DRIVE)
    return drive, total


def lid_boxes(s):
    """Lid of the container on side s, in its hinge frame (hinge along X on the outer top edge, base axes when shut):
    a shallow cover (top plate + skirts) that clears the keys of the top panel."""
    c = RB.CONT
    h, w = c["inner"] / 2, c["wall"]
    H = 0.055 + c["rim_drop"]                                  # skirt height above the rim
    yc = -s * (h + w)
    col, top = (0.37, 0.44, 0.51), (0.47, 0.54, 0.61)
    return [((0.0, yc, H + 0.005), (h + w, h + w, 0.005), top),
            ((0.0, -s * w / 2, H / 2), (h + w, w / 2, H / 2), col),
            ((0.0, -s * (2 * h + 1.5 * w), H / 2), (h + w, w / 2, H / 2), col),
            ((h + w / 2, yc, H / 2), (w / 2, h + w, H / 2), col),
            ((-h - w / 2, yc, H / 2), (w / 2, h + w, H / 2), col)]


def hinge(s):
    c = RB.CONT
    return np.array([c["cx"], s * (c["cy"] + c["inner"] / 2 + c["wall"]), c["z_top"] - c["rim_drop"]])


def lid_fn(s, t_open=None, t_close=None):
    def ang(t):
        a = 0.0
        if t_open is not None:
            a = PL.smooth((t - t_open[0]) / (t_open[1] - t_open[0]))
            if t_close is not None and t > t_close[0]:
                a = 1 - PL.smooth((t - t_close[0]) / (t_close[1] - t_close[0]))
        return np.deg2rad(OPEN_DEG) * a
    return lambda t: PL.T(Rx(-s * ang(t)), hinge(s))


# ------------------------------------------------------------------ pick planning
def tool_frame(arm, q):
    R_m, t_m = PL.MOUNTS[arm]
    k = kin.fk(np.atleast_2d(q))
    return k, R_m, t_m


def payload_points(M):
    g = np.linspace(-0.15, 0.15, 5)
    P = np.array([[x, y, z, 1.0] for x in g for y in g for z in (-0.05, 0.02)])
    return (P @ M.T)[:, :3]


def pose_of_tool(arm, q):
    """4x4 (base frame) of the pad-centre tool frame: z = approach, x = closing axis."""
    k, R_m, t_m = tool_frame(arm, q)
    p = k["T"][0] @ R_m.T + t_m
    a = R_m @ k["a"][0]
    c = R_m @ (k["R7"][0] @ (RB.R_OFF @ np.array([1.0, 0, 0])))
    c = c - (c @ a) * a
    c /= np.linalg.norm(c)
    return PL.T(np.stack([c, np.cross(a, c), a], 1), p)


def payload_free(arm, Q, rel, other_q, r=0.02):
    """The carried panel (point grid) stays clear of the platform/containers/floor and of the other arm."""
    obs = [(c, R, h, False) for c, R, h, _ in PL.OBS[arm]]
    Xo, ro = PL.spheres_AA(1 - arm, np.atleast_2d(other_q))
    for q in Q:
        X = payload_points(pose_of_tool(arm, q) @ rel)
        if PL.EV._hit_obbs(X[None], np.full(len(X), r), obs, n_skip=0).any():
            return False
        if (X[:, 2] < 0.08).any():
            return False
        if (np.linalg.norm(X[:, None] - Xo[0][None], axis=-1) < ro[None] + r).any():
            return False
    return True


def plan_pick(key, old):
    """Store pose + joint paths for the carrier: stow -> above the key -> grasp -> lift -> carry."""
    it = RD.item(key)
    hold = it["grasps"][0]
    c = next(a for te, kd, _, a in old.events if kd == "attach" and te == 0.0)
    w = 1 - c
    s = 1.0 if c == 0 else -1.0
    stow = PL.stow_pose()
    q_carry = old.arms[c].segs[0].qa
    R_carry = old.site["carry_B"][:3, :3]
    C = RB.CONT
    tries = []
    for k90 in range(4):
        R = PL.Rz(k90 * np.pi / 2) @ Ry(np.pi / 2) @ R_carry
        M = PL.T(R, (C["cx"], s * C["cy"], C["z_top"]))
        grasp, pre = RD.tool(M, hold), RD.tool(M, hold, 0.11)
        Q, wq, _ = PL.ik(c, *grasp)
        if not len(Q):
            continue
        order = np.argsort(np.abs(PL.wrap(Q - q_carry)).sum(1) - 0.3 * wq)
        for i in order[:10]:
            down = RD.line(c, grasp, pre, Q[i], None, 9)
            lift = PL.cartesian(c, PL.interp_tool(grasp, RD.tool(M, hold, LIFT), 13), Q[i])
            if down is None or lift is None or not RD.clear_of(c, np.vstack([down, lift]), stow[w], 0.03):
                continue
            appr, ok1 = PL.stow_path(c, stow[c], down[-1], stow[w])
            if not ok1:
                continue
            rel = np.linalg.inv(pose_of_tool(c, Q[i])) @ M
            tr, ok2 = PL.stow_path(c, lift[-1], q_carry, stow[w])
            if not ok2 or not payload_free(c, tr, rel, stow[w]):
                continue
            cost = np.abs(np.diff(np.vstack([appr, down[::-1], lift, tr]), axis=0)).max(1).sum()
            tries.append((cost, dict(M=M, k90=k90, approach=appr, down=down[::-1], lift=lift, transfer=tr,
                                     carrier=c, side=s)))
            break
    if not tries:
        raise RuntimeError(f"{key}: no feasible pick from the container")
    tries.sort(key=lambda x: x[0])
    return tries[0][1]


# ------------------------------------------------------------------ plan
def dur(P, lo, hi, k=1.1):
    return float(np.clip(1.0 + k * np.abs(np.diff(P, axis=0)).max(1).sum(), lo, hi))


def build_plan(key):
    old = RD.build_plan(key)
    pk = plan_pick(key, old)
    c, s = pk["carrier"], pk["side"]
    JH, JO = PL.JAW_HOLD, PL.JAW_OPEN
    stow = PL.stow_pose()
    # ---- pick timeline
    t_l0, t_l1 = T_SPLIT + 0.2, T_SPLIT + 1.7
    t_a0 = T_SPLIT + 0.6
    t_a1 = t_a0 + dur(pk["approach"], 2.6, 4.5)
    t_g = t_a1 + 1.3
    t_att = t_g + 0.55
    t_u0 = t_g + 0.8
    t_u1 = t_u0 + 1.8
    t_c = t_u1 + dur(pk["transfer"], 2.8, 5.5)
    t_lc = (t_u1 + 0.6, t_u1 + 2.1)
    t_b0 = max(t_c + 0.2, t_lc[1])
    xs, ys = staging()
    xb, yb = old.site["base"]
    t_arrive = t_b0 + 4.5
    OFF = t_arrive - OLD_T
    # ---- arms
    arms = [PL.ArmPlan(), PL.ArmPlan()]
    ap = arms[c]
    t = ap.add(PL.Segment(0, t_a0, "hold", qa=stow[c]))
    t = ap.add(PL.Segment(t, t_a1, "samples", samples=pk["approach"]))
    t = ap.add(PL.Segment(t, t_g, "samples", samples=pk["down"]))
    t = ap.add(PL.Segment(t, t_u0, "hold", qa=pk["down"][-1]))
    t = ap.add(PL.Segment(t, t_u1, "samples", samples=pk["lift"]))
    t = ap.add(PL.Segment(t, t_c, "samples", samples=pk["transfer"]))
    ap.add(PL.Segment(t, t_arrive, "hold", qa=pk["transfer"][-1]))
    ap.grip = [(0, JO), (t_g, JO), (t_g + 0.6, JH)]
    arms[1 - c].add(PL.Segment(0, t_arrive, "hold", qa=stow[1 - c]))
    arms[1 - c].grip = [(0, JO)]
    for a in (0, 1):
        for sg in old.arms[a].segs:
            if sg.t1 <= OLD_T:
                continue
            arms[a].add(PL.Segment(max(sg.t0, OLD_T) + OFF, sg.t1 + OFF, sg.kind, qa=sg.qa, qb=sg.qb,
                                   samples=sg.samples))
        arms[a].grip += [(tg + OFF, j) for tg, j in old.arms[a].grip if tg > OLD_T]
    # ---- events: the item's bodies ride the base until the grasp closes
    bodies = [f"{key}:{b}" for b in old.notes["bodies"]]
    events = [(t_att, "attach", bk, c) for bk in bodies]
    events += [(te + OFF, kd, bk, a) for te, kd, bk, a in old.events if te > 0.0]
    M = pk["M"]
    base_scripted = {bk: (lambda t, M=M: M) for bk in bodies}
    lids = {}
    for side, nm in ((1.0, "lidL"), (-1.0, "lidR")):
        mine = side == s
        base_scripted[nm] = lid_fn(side, (t_l0, t_l1) if mine else None, t_lc if mine else None)
        lids[nm] = lid_boxes(side)
    stack = [(key, PL.T(M[:3, :3], M[:3, 3] - (0, 0, k * RB.CONT["pitch"]))) for k in range(1, RB.CONT["n"])]
    scripted = {bk: (lambda tq, poses, f=f: f(tq - OFF, poses)) for bk, f in old.notes.get("scripted", {}).items()}
    # ---- base: shared drive -> staging -> (pick) -> install pose -> rdemo's tail
    drive, s_drive = shared_base()
    appr, s_appr = PL.base_path((xs, ys, 0.0), (xb, yb, 0.0), t_b0, t_arrive)
    s_old0 = old.base(OLD_T)[3]

    def base(tq):
        if tq <= T_DRIVE:
            return drive(tq)
        if tq <= t_b0:
            return xs, ys, 0.0, s_drive
        if tq <= t_arrive:
            x, y, yaw, sa = appr(tq)
            return x, y, yaw, s_drive + sa
        x, y, yaw, so = old.base(tq - OFF)
        return x, y, yaw, s_drive + s_appr + (so - s_old0)
    # ---- camera
    cam_shared = shared_camera(drive)
    side_pos = np.array([xs - 0.95, ys + s * 1.95, 1.80])
    side_tgt = np.array([xs + 0.02, ys + s * 0.55, 0.70])
    mid_pos = np.array([xs - 1.75, ys + s * 1.35, 1.65])
    mid_tgt = np.array([xs + 0.35, ys, 0.85])

    def camera(tq):
        if tq <= T_SPLIT:
            return cam_shared(tq)
        p0, g0, f0 = cam_shared(T_SPLIT)
        keys = [(T_SPLIT, p0, g0, f0), (T_SPLIT + 2.6, side_pos, side_tgt, 44.0), (t_u1, side_pos, side_tgt, 44.0),
                (t_c, mid_pos, mid_tgt, 46.0)]
        o_t = t_arrive + 1.2
        po, go, fo = old.camera(o_t - OFF)
        keys.append((o_t, np.asarray(po), np.asarray(go), float(fo)))
        if tq >= o_t:
            return old.camera(tq - OFF)
        for (ta, pa, ga, fa), (tb, pb, gb, fb) in zip(keys, keys[1:]):
            if tq <= tb:
                u = PL.smooth((tq - ta) / max(tb - ta, 1e-9))
                return pa + (pb - pa) * u, ga + (gb - ga) * u, fa + (fb - fa) * u
        return keys[-1][1], keys[-1][2], keys[-1][3]
    site = dict(old.site)
    site["t"] = {k: v + OFF for k, v in old.site["t"].items()}
    site["t"].update(split=T_SPLIT, grasp=t_g, lift=t_u1, carry=t_c, arrive=t_arrive)
    notes = dict(old.notes, base_scripted=base_scripted, extra_bodies=lids, stack=stack, scripted=scripted,
                 name=f"showcase_{key}", pick=dict(side=s, carrier=c, k90=pk["k90"]))
    print(f"[showcase {key}] carrier arm {c} ({'left' if s > 0 else 'right'} container), stored at {pk['k90'] * 90}°, "
          f"grasp {t_g:.1f}s, carry {t_c:.1f}s, at the wall {t_arrive:.1f}s, offset {OFF:.1f}s, "
          f"{old.duration + OFF:.1f}s total", flush=True)
    return PL.Plan(key, old.title, old.duration + OFF, base, arms, sorted(events, key=lambda e: e[0]), [], camera,
                   site, {}, old.installed, notes=notes)


def shared_camera(drive):
    xs, ys = staging()
    end_pos, end_tgt = np.array([xs - 2.05, ys - 0.35, 1.85]), np.array([xs + 0.05, ys, 0.60])

    def at(t):
        x, y, yaw, _ = drive(min(t, T_DRIVE))
        rob = np.array([x, y, 0.65])
        shots = [(0.0, rob + [-2.6, -3.9, 2.1], rob + [0.5, 0.4, 0.0], 50.0),
                 (5.5, rob + [-0.6, -3.3, 1.5], rob + [0.2, 0.2, 0.0], 46.0),
                 (9.0, rob + [-2.0, -1.6, 1.7], rob + [0.2, 0.0, -0.05], 48.0),
                 (T_DRIVE, end_pos, end_tgt, 50.0), (T_SPLIT + 1.0, end_pos, end_tgt, 50.0)]
        for (ta, pa, ga, fa), (tb, pb, gb, fb) in zip(shots, shots[1:]):
            if t <= tb:
                u = PL.smooth((t - ta) / max(tb - ta, 1e-9))
                return pa + (pb - pa) * u, ga + (gb - ga) * u, fa + (fb - fa) * u
        return shots[-1][1], shots[-1][2], shots[-1][3]
    return at
