"""CONOPS evaluation of a platform layout on the wall-assembly tasks, and a layout search.

For every task (C24 panel on each seam row, B3 box on each row, M1 2x3 box at each height) the planner
picks the base placement and plans carry -> pre-insert -> seat -> action -> retract. Along the planned joint
samples we measure:
  c_aa  arm-to-arm clearance (two-arm tasks: both arms; one-arm tasks: working arm vs the stowed arm)
  c_ap  arm-to-platform clearance (sphere model vs platform OBBs, floor)
  c_pl  payload clearance (payload box vs platform and vs the arms' links, grippers excluded)
  w     manipulability (min along insert + action), jm joint-limit margin (deg)
  stab  static tip margin with the payload + push reaction, standoff d
    ../.venv/bin/python -m lunar.conops eval            # current layout (assets/platform.json or F)
    ../.venv/bin/python -m lunar.conops search          # parallel layout search -> out/sim/conops_search.json
"""
from __future__ import annotations

import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from . import plan as PL
from . import robot as RB
from .paths import OUT, kin
from mobile_platform import evaluate as EV, layout as L

TASKS = ([("panel", (i, 0)) for i in (0, 1, 2, 3)] + [("box1", (i, 1)) for i in (0, 1, 2, 3, 4)]
         + [("box2", (i, -1)) for i in (0, 1, 2, 3)])
PUSH_N = {"panel": 10.0, "box1": 40.0, "box2": 220.0}
G = 1.62


def obb_dist(X, obb):
    c, R, h = obb
    q = np.abs((X - c) @ R) - h
    return np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(-1), 0)


def clear_platform(arm, Q):
    X, r = PL.spheres_AA(arm, np.atleast_2d(Q))
    best = (X[..., 2] - r).min()
    for c, R, h, own in PL.OBS[arm]:
        Xs, rs = (X[:, 3:-1], r[3:-1]) if own else (X, r)
        best = min(best, float((obb_dist(Xs, (c, R, h)) - rs).min()))
    return best


def clear_arms(QL, QR):
    XL, r = PL.spheres_AA(0, np.atleast_2d(QL))
    XR, _ = PL.spheres_AA(1, np.atleast_2d(QR))
    d = np.linalg.norm(XL[:, :, None, :] - XR[:, None, :, :], axis=-1) - (r[:, None] + r[None, :])
    return float(d.min())


def manip(Q):
    k = kin.fk(np.atleast_2d(Q))
    return kin.manipulability(k["S"], k["E"], k["W"], k["T"], k["axes"]) / EV.W_REF


def tcp_frame(arm, q):
    """Tool frame (base frame) of arm at q: closing axis x, approach z."""
    R_m, t_m = PL.MOUNTS[arm]
    k = kin.fk(np.atleast_2d(q))
    R = R_m @ k["R7"][0] @ RB.R_OFF
    return PL.T(R, k["T"][0] @ R_m.T + t_m)


def payload_obb(key, M):
    lo, hi = (np.array(v) for v in PL.META["items"][key]["bbox"])
    c = M[:3, :3] @ ((lo + hi) / 2) + M[:3, 3]
    return c, M[:3, :3], (hi - lo) / 2


def payload_clear(key, M, arms_q, grasping):
    """Payload box at pose M (base frame) vs platform OBBs and arm spheres (grippers of grasping arms skipped)."""
    c, R, h = payload_obb(key, M)
    u = np.linspace(-1, 1, 5)
    lat = np.stack(np.meshgrid(u, u, u, indexing="ij"), -1).reshape(-1, 3)
    lat = lat[(np.abs(lat) == 1).any(1)] * h
    P = c + lat @ R.T
    best = np.inf
    for oc, oR, oh, _ in PL.OBS[0]:
        best = min(best, float(obb_dist(P, (oc, oR, oh)).min()))
    for arm, q in arms_q.items():
        X, r = PL.spheres_B(arm, np.atleast_2d(q))
        n = 7 if arm in grasping else kin.N_SPH          # FT spheres (gripper) excluded for the holding arms
        best = min(best, float((obb_dist(X[0, :n], (c, R, h)) - r[:n]).min()))
    return best


def mass_state(arms_q, key, M_payload, push, h_push):
    """(first moment [kg m], mass [kg], push [N], push height [m]) of robot (no ballast) + arms + payload."""
    m_f, mp_f = PL.D.fixed_mass()
    mp, m = mp_f.copy(), m_f
    for arm, q in arms_q.items():
        R_m, t_m = PL.MOUNTS[arm]
        k = kin.fk(np.atleast_2d(q))
        mpl, mm = kin.moving_moment(k["S"], k["E"], k["W"], k["F"], k["a"], 0.0)
        mp = mp + (mpl[0] @ R_m.T + t_m * mm)
        m += mm
    mass = PL.META["items"][key]["mass_kg"]
    c, _, _ = payload_obb(key, M_payload)
    return (mp + mass * c).tolist(), float(m + mass), float(push), float(h_push)


BIN_P = {"front": np.array([np.mean(RB.BIN_X), 0.0, np.mean(RB.BIN_Z)]),
         "rear": np.array([-np.mean(RB.BIN_X), 0.0, np.mean(RB.BIN_Z)])}
MARGIN, MU_MAX = 0.05, 0.40


def margins(states, mf, mr):
    out, mu = [], 0.0
    for mp, m, F, h in states:
        mp = np.array(mp) + mf * BIN_P["front"] + mr * BIN_P["rear"]
        M = m + mf + mr
        cg = mp / M
        shift = F * h / (M * G)
        out.append(min(L.SUPPORT_X - cg[0], L.SUPPORT_X + cg[0] - shift, L.SUPPORT_Y - abs(cg[1])))
        mu = max(mu, F / (M * G))
    return min(out), mu


def size_ballast(states, step=10.0, top=800.0):
    """Smallest front + rear ballast [kg] keeping every state's tip margin >= MARGIN and traction mu <= MU_MAX."""
    best = None
    g = np.arange(0.0, top + 1e-6, step)
    for tot in g:
        for mf in g[g <= tot]:
            mr = tot - mf
            mg, mu = margins(states, mf, mr)
            if mg >= MARGIN and mu <= MU_MAX and (best is None or mg > best[2]):
                best = (float(mf), float(mr), float(mg), float(mu))
        if best is not None:
            return best
    return None


def eval_task(name, site):
    sc = PL.SCEN[name]
    sc["site"] = site
    key = sc["key"]
    t0 = time.time()
    found = PL.choose_base(name, PL.payload_center_y(key, *site))
    if found is None:
        return dict(task=f"{name}@{site}", ok=False)
    _, d, dy, cdx, (score, res, opt) = found
    arms = sorted(res)
    stow = PL.stow_pose()
    Bf = PL.base_T(-d, PL.payload_center_y(key, *site) + dy, 0.0)
    Mi_B = np.linalg.inv(Bf) @ PL.payload_frame(key, *site)
    seq = {a: [] for a in (0, 1)}                    # aligned samples: transfer, insert, action
    for a in (0, 1):
        if a in res:
            r = res[a]
            tr = r["transfer"] if r.get("transfer") is not None else np.stack([r["carry"], r["pre"]])
            seq[a] = [("transfer", tr), ("insert", r["insert"]), ("act", r["act"])]
        else:
            seq[a] = None
    c_aa, c_ap, w_min, jm, c_pl = np.inf, np.inf, np.inf, np.inf, np.inf
    for a in arms:
        for ph, Q in seq[a]:
            c_ap = min(c_ap, clear_platform(a, Q))
            jm = min(jm, float(np.degrees((PL.JLIM - np.abs(PL.wrap(Q))).min())))
            if ph != "transfer":
                w_min = min(w_min, float(manip(Q).min()))
    if len(arms) == 2:
        for (ph, QL), (_, QR) in zip(seq[0], seq[1]):
            n = min(len(QL), len(QR))
            idx = np.linspace(0, len(QL) - 1, n).astype(int), np.linspace(0, len(QR) - 1, n).astype(int)
            c_aa = min(c_aa, clear_arms(QL[idx[0]], QR[idx[1]]))
    else:
        a = arms[0]
        other = 1 - a
        for ph, Q in seq[a]:
            QL, QR = (Q, stow[other][None]) if a == 0 else (stow[other][None], Q)
            c_aa = min(c_aa, clear_arms(QL, QR))
        c_ap = min(c_ap, clear_platform(other, stow[other]))
    # retract + parking (collision-free path search in the planner; checked here for every task)
    ret_end, park_ok = {}, True
    for a in arms:
        R = PL.retract(a, res[a]["act"][-1], d)
        ret_end[a] = R[-1]
        c_ap = min(c_ap, clear_platform(a, R))
    parked = PL.park(set(arms), ret_end)
    c_park = np.inf
    for k_, a in enumerate(sorted(arms)):
        P, ok = parked[a]
        park_ok &= bool(ok)
        other = 1 - a
        oq = ret_end[other] if (other in arms and k_ == 0) else stow[other]
        cp = clear_platform(a, P)
        ca = clear_arms(P, oq[None]) if a == 0 else clear_arms(oq[None], P)
        c_park = min(c_park, cp, ca)
        c_ap, c_aa = min(c_ap, cp), min(c_aa, ca)
        jm = min(jm, float(np.degrees((PL.JLIM - np.abs(P)).min())))
    # payload clearance along the transfer (payload rides on the holding arm's tool frame)
    holder = arms[0] if len(arms) == 1 else 1
    Q_h = seq[holder][0][1]
    X0 = tcp_frame(holder, seq[holder][1][1][0])          # tool frame at pre-insert
    M_pre = Mi_B @ PL.T(np.eye(3), (sc.get("hang", 0.0) if sc["action"] == "hang" else 0.0, 0, 0.12))
    off = np.linalg.inv(X0) @ M_pre
    for k in range(len(Q_h)):
        M = tcp_frame(holder, Q_h[k]) @ off
        qs = {a: seq[a][0][1][min(k, len(seq[a][0][1]) - 1)] for a in arms}
        if len(arms) == 1:
            qs[1 - arms[0]] = stow[1 - arms[0]]
        c_pl = min(c_pl, payload_clear(key, M, qs, set(arms)))
    # mass states for ballast sizing: seated with the push reaction, pre-insert, carry
    states = []
    qs = {a: res[a]["seat"] for a in arms}
    if len(arms) == 1:
        qs[1 - arms[0]] = stow[1 - arms[0]]
    h_push = float(np.mean([tcp_frame(a, res[a]["seat"])[2, 3] for a in arms]))
    states.append(mass_state(qs, key, Mi_B, PUSH_N[name], h_push))
    for kk in (0, len(Q_h) - 1):
        qs = {a: seq[a][0][1][min(kk, len(seq[a][0][1]) - 1)] for a in arms}
        if len(arms) == 1:
            qs[1 - arms[0]] = stow[1 - arms[0]]
        states.append(mass_state(qs, key, tcp_frame(holder, Q_h[kk]) @ off, 0.0, 0.0))
    return dict(task=f"{name}@{site}", ok=park_ok, park_ok=park_ok, c_park=float(c_park), d=float(d), dy=float(dy), arms=arms, c_aa=c_aa, c_ap=c_ap, c_pl=c_pl,
                w=w_min, jm=jm, states=states, t=time.time() - t0)


def task_score(r):
    if not r["ok"]:
        return 0.0
    cl = lambda v, s: float(np.clip(v / s, 0, 1))
    return (0.33 * cl(r["w"], 0.55) + 0.27 * cl(r["c_aa"], 0.12) + 0.17 * cl(r["c_ap"], 0.08)
            + 0.13 * cl(r["c_pl"], 0.08) + 0.10 * cl(r["jm"], 25.0))


def eval_design(spec):
    PL.use_design(spec)
    d = PL.D
    if d.interferences() or getattr(d, "frame_clash", []):
        return dict(spec=spec, ok=False, why="interference")
    rows = [eval_task(n, s) for n, s in TASKS]
    sc = [task_score(r) for r in rows]
    ok = [r for r in rows if r["ok"]]
    states = [st for r in ok for st in r["states"]]
    bal = size_ballast(states) if states else None
    pen = 0.04 * ((bal[0] + bal[1]) / 100.0) if bal else 0.5
    agg = dict(feasible=len(ok) / len(rows), score=float(np.mean(sc)) - pen, kin_score=float(np.mean(sc)),
               ballast_front=bal[0] if bal else None, ballast_rear=bal[1] if bal else None,
               stab=bal[2] if bal else None, mu=bal[3] if bal else None)
    for k in ("c_aa", "c_ap", "c_pl", "w", "jm", "d"):
        vals = [r[k] for r in ok]
        agg[k + "_min"] = float(min(vals)) if vals else None
        agg[k + "_med"] = float(np.median(vals)) if vals else None
    agg["payload_kg"] = float(d.payload_mass())
    pts = np.concatenate([p.corners() for p in d.parts if p.group not in ("hidden", "detail")])
    agg["width"] = float(pts[:, 1].max() - pts[:, 1].min())
    agg["height"] = float(pts[:, 2].max())
    return dict(spec=spec, ok=True, agg=agg, tasks=rows)


def _worker(spec):
    PL.FAST = True
    try:
        return eval_design(spec)
    except Exception as ex:  # noqa: BLE001
        return dict(spec=spec, ok=False, why=repr(ex)[:300])


def candidates():
    out = [RB.DEFAULT_SPEC]
    for x in (0.05, 0.22, 0.32):
        for y in (0.24, 0.32, 0.40):
            for h in (0.10, 0.30, 0.50):
                for a in (0, 30, 60, 90):
                    for b in ((0,) if a == 0 else (-10, 0, 20, 40)):
                        out.append(dict(family="deck", key="X", name="deck", params=dict(x_m=x, y_m=y, h_p=h, alpha=a,
                                                                                         beta=b)))
    for H in (0.95, 1.10, 1.25, 1.40):
        for e in (-30, 0, 30, 60):
            for yaw in (0, 30, 60):
                for xc in (0.03, 0.169):
                    for ws in (0.11, 0.18):
                        out.append(dict(family="torso", key="X", name="torso",
                                        params=dict(H=H, elev=e, yaw=yaw, x_c=xc, w_s=ws)))
    return out


def refine_specs():
    out = []
    for x in (0.27, 0.32, 0.37):
        for y in (0.36, 0.40, 0.44):
            for h in (0.05, 0.10, 0.20):
                for a in (20, 30, 40):
                    for b in (30, 40, 50):
                        out.append(dict(family="deck", key="X", name="deck",
                                        params=dict(x_m=x, y_m=y, h_p=h, alpha=a, beta=b)))
    return out


def tslot_specs():
    """Mount orientations buildable from T-slot + flat plates (see lunar.tslot): flat-top towers, vertical-plate
    towers at any heading, and single tilts on machined cheek plates around layout G."""
    out = []
    mk = lambda **p: dict(family="deck", key="X", name="deck", frame="tslot", params=p)
    for x in (0.22, 0.30, 0.38):
        for y in (0.24, 0.32, 0.40, 0.48):
            for h in (0.06, 0.20, 0.35, 0.50):
                out.append(mk(x_m=x, y_m=y, h_p=h, alpha=0.0, beta=0.0))
    for b in (0, 30, 45, 60, 90):
        for x in (0.22, 0.30, 0.38):
            for y in (0.28, 0.36, 0.44, 0.52):
                for h in (0.15, 0.30, 0.45, 0.60):
                    out.append(mk(x_m=x, y_m=y, h_p=h, alpha=90.0, beta=float(b)))
    for a in (15, 20, 30, 40):
        for b in (20, 30, 45):
            for x in (0.22, 0.27, 0.32):
                for y in (0.40, 0.44, 0.48):
                    for h in (0.0, 0.25):
                        out.append(mk(x_m=x, y_m=y, h_p=h, alpha=float(a), beta=float(b)))
    return out


def tslot_refine_specs():
    out = []
    mk = lambda **p: dict(family="deck", key="X", name="deck", frame="tslot", params=p)
    for b in (45, 60, 75):
        for x in (0.34, 0.38, 0.42):
            for y in (0.28, 0.32, 0.36, 0.40):
                for h in (0.38, 0.45, 0.52):
                    out.append(mk(x_m=x, y_m=y, h_p=h, alpha=90.0, beta=float(b)))
    for a in (35, 40, 45, 50):
        for b in (10, 20, 30):
            for x in (0.27, 0.32):
                for y in (0.36, 0.40, 0.44):
                    out.append(mk(x_m=x, y_m=y, h_p=0.0, alpha=float(a), beta=float(b)))
    return out


AXES = {"fwd": (90.0, 0.0), "diag": (90.0, 45.0), "d60": (90.0, 60.0), "side": (90.0, 90.0), "up": (0.0, 0.0)}


def axis_specs():
    """Same fine grid for each arm-axis direction (forward, diagonal, sideways, upward), T-slot builds."""
    out = []
    for k, (a, b) in AXES.items():
        hs = (0.06, 0.13, 0.20, 0.30) if a == 0 else (0.30, 0.38, 0.45, 0.52)
        for x in (0.30, 0.34, 0.38, 0.42):
            for y in (0.24, 0.28, 0.32, 0.36, 0.40, 0.44, 0.48, 0.52):
                for h in hs:
                    out.append(dict(family="deck", key=k, name=k, frame="tslot",
                                    params=dict(x_m=x, y_m=y, h_p=h, alpha=a, beta=b)))
    return out


def search(specs=None, tag="conops_search"):
    specs = specs or candidates()
    OUT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    res = []
    nw = int(os.environ.get("LUNAR_WORKERS", 0)) or max(1, (os.cpu_count() or 4) - 2)
    with Pool(nw) as pool:
        for i, r in enumerate(pool.imap_unordered(_worker, specs)):
            res.append(r)
            if i % 20 == 0:
                print(f"{i}/{len(specs)} {time.time() - t0:.0f}s", flush=True)
                (OUT / f"{tag}.partial.json").write_text(json.dumps(res, default=float))
    (OUT / f"{tag}.json").write_text(json.dumps(res, default=float))
    ok = sorted([r for r in res if r["ok"]], key=lambda r: (-r["agg"]["feasible"], -r["agg"]["score"]))
    for r in ok[:12]:
        a = r["agg"]
        print(f"{a['feasible']:.2f} {a['score']:.3f} {r['spec']['family']} {r['spec']['params']} c_aa {a['c_aa_min']:.3f}"
              f" c_ap {a['c_ap_min']:.3f} c_pl {a['c_pl_min']:.3f} w {a['w_min']:.2f} jm {a['jm_min']:.0f} ballast "
              f"{a['ballast_front']}/{a['ballast_rear']} d {a['d_med']:.2f} W {a['width']:.2f}")
    return res


def show(r):
    a = r["agg"]
    print(r["spec"]["family"], r["spec"]["params"], {k: (round(v, 3) if isinstance(v, float) else v) for k, v in a.items()})
    for t in r["tasks"]:
        if t["ok"]:
            print(f"  {t['task']:14s} d {t['d']:.2f} dy {t['dy']:+.2f} arms {t['arms']} c_aa {t['c_aa']:.3f} c_ap "
                  f"{t['c_ap']:.3f} c_pl {t['c_pl']:.3f} w {t['w']:.2f} jm {t['jm']:.0f} score {task_score(t):.2f}")
        else:
            print(f"  {t['task']:14s} INFEASIBLE")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "eval"
    if cmd == "eval":
        show(eval_design(RB.load_spec()))
    elif cmd == "search":
        search()
    elif cmd == "refine":
        search(refine_specs(), tag="conops_refine")
    elif cmd == "tslot":
        search(tslot_specs(), tag="conops_tslot")
    elif cmd == "file":           # python -m lunar.conops file <specs.json> <tag>  (offloaded chunks)
        search(json.loads(open(sys.argv[2]).read()), tag=sys.argv[3])
    elif cmd == "axes":
        search(axis_specs(), tag="conops_axes")
    elif cmd == "tslot_refine":
        search(tslot_refine_specs(), tag="conops_tslot_refine")
