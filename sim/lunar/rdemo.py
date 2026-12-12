"""Lunar mobile-manipulator demos for the Round 2 top-5 panels (R-series, cad/voxel_panels/r2).

Same robot, wall and physics as the other lunar videos (plan.py / run.py); this module plans the R-panel
install sequences, which plan.py's generic scenarios do not cover:
  * one arm, twist at the centre key (R1)            * one arm, squeeze-carry then open (R3, R3-RD)
  * two arms: arm 1 holds a corner key while arm 2 visits one or two corner drive keys and turns each 90°
    (R1-RD, R2-RD), then both release.
The panel goes on wall site SITE with the same design (locked) already installed on all eight neighbouring
sites, so the corner pockets the flat-face (RD) variants need are really there. A square panel can be
installed at 0/90/180/270°: the planner picks the rotation, base placement and arm roles together.
Collision checks: platform, floor, wall + installed hardware (arm envelope; the fingertips go into the
pockets by design and are checked in the CAD), arm-to-arm envelope, joint limits.
"""
from __future__ import annotations

import numpy as np

from . import plan as PL
from . import robot as RB
from .paths import kin

META = PL.META
SITE = (2, 0)
NEIGH = [(1, -1), (1, 0), (1, 1), (2, -1), (2, 1), (3, -1), (3, 0), (3, 1)]
FAR = [(0, -2), (0, 0), (0, 2), (4, -2), (4, 2)]         # a few more installed further out
PRE = 0.10                     # pre-grasp / post-release standoff along the face normal [m]
CARRY = (-0.16, -0.10)         # carry pose: panel shifted toward the robot and down [m]
TIP_CLEAR = 0.012              # transit: tool tip sphere stays this far proud of the hardware envelope
WORK_MARGIN = -0.045           # worker vs carrier, planner envelope: its link spheres are padded ~60 mm (AA_PAD), so
                               # two wrists 255 mm apart (adjacent corner keys) "touch"; every plan is then checked
                               # with the iiwa's real collision spheres in Newton (lunar.validate) for >= 10 mm
TOP5 = META.get("r2_top5", [])


def item(key):
    return META["items"][key]


def hw_depth(key):
    """Hardware envelope off the face [m] (the highest feature of the installed panels + 2 mm)."""
    return float(item(key)["bbox"][1][2]) + 0.002


def Rz(a):
    return PL.Rz(a)


def tool(M, g, dz=0.0, dyaw=0.0):
    """Tool pose (p, approach, closing) in world for grasp feature g on a panel at face frame M."""
    Mp = M @ PL.T(np.eye(3), (0.0, 0.0, dz))
    return PL.tool_world(Mp, g["p"], np.deg2rad(g["yaw"]) + dyaw)


# ------------------------------------------------------------------ collision helpers (wall-aware RRT)
_WALL = {"x": None, "tip": None}
_orig_free = PL._free


def _free_wall(arm, Q, other_q, margin=PL.PARK_ARM_MARGIN):
    ok = _orig_free(arm, Q, other_q, margin)
    if _WALL["x"] is not None:
        Q = np.atleast_2d(Q)
        ok &= ~PL.collides(arm, Q, _WALL["x"])
        Xb, rb = PL.spheres_B(arm, Q)
        ok &= ~(Xb[..., -1, 0] + rb[-1] > _WALL["tip"])
    return ok


def with_wall(wall_x, tip_x):
    _WALL["x"], _WALL["tip"] = wall_x, tip_x
    PL._free = _free_wall


def no_wall():
    _WALL["x"] = _WALL["tip"] = None
    PL._free = _orig_free


def seed(arm, pose, wall_x, other_q=None, prefer=None, margin=WORK_MARGIN):
    """IK solution for pose (base frame) clear of the other arm (if given): manipulability, elbow out/up."""
    Q, w, _ = PL.ik(arm, *pose, None, wall_x)
    if len(Q) == 0:
        return None, 0.0
    if other_q is not None:
        QL, QR = (Q, np.repeat(other_q[None], len(Q), 0)) if arm == 0 else (np.repeat(other_q[None], len(Q), 0), Q)
        keep = ~PL.arms_clash(QL, QR, margin=margin)
        Q, w = Q[keep], w[keep]
        if len(Q) == 0:
            return None, 0.0
    k = kin.fk(Q)
    R_m, t_m = PL.MOUNTS[arm]
    E = k["E"] @ R_m.T + t_m
    side = 1.0 if arm == 0 else -1.0
    score = w + 0.6 * np.clip(side * E[:, 1], -0.3, 0.6) + 0.4 * np.clip(E[:, 2] - 0.8, -0.3, 0.4)
    if prefer is not None:
        score -= 0.08 * np.abs(PL.wrap(Q - prefer)).sum(1)
    i = int(np.argmax(score))
    return Q[i], float(w[i])


def clear_of(arm, P, other_q, margin=WORK_MARGIN):
    P = np.atleast_2d(P)
    O = np.repeat(np.atleast_2d(other_q), len(P), 0)
    QL, QR = (P, O) if arm == 0 else (O, P)
    return not PL.arms_clash(QL, QR, margin=margin).any()


def transit(arm, qa, qb, other_q, n=25):
    """Collision-free joint path qa -> qb (platform, floor, wall + hardware, joint limits, the static other arm):
    straight if free, else RRT-Connect + shortcutting. The arm-arm margin is relaxed (not below WORK_MARGIN) to
    the gap the arm already has at either end."""
    m = float(np.clip(min(PL._arm_gap(arm, qa, other_q), PL._arm_gap(arm, qb, other_q)) - 0.005, WORK_MARGIN,
                      PL.PARK_ARM_MARGIN))
    if PL._seg_free(arm, qa, qb, other_q, margin=m):
        return qa + (qb - qa) * np.linspace(0, 1, n)[:, None], True
    if not (PL._free(arm, qa, other_q, m).all() and PL._free(arm, qb, other_q, m).all()):
        return None, False
    for sd in range(4):
        P = PL._rrt_connect(arm, qa, qb, other_q, seed=sd, margin=m)
        if P is not None:
            return PL._resample(P, max(n, 40)), True
    return None, False


def line(arm, a, b, q0, wall_x, n=11, twist=False):
    out = PL.cartesian(arm, PL.interp_tool(a, b, n, twist=twist or None), q0, wall_x)
    return out


# ------------------------------------------------------------------ solving one candidate
def solve(key, Bw, d, rot, carrier, full=True):
    """Joint paths for one (base, install rotation, carrier arm). None if infeasible."""
    it = item(key)
    gs = it["grasps"]
    hold, drives = gs[0], [g for g in gs[1:] if g["role"] == "drive"]
    M = PL.payload_frame(key, *SITE) @ PL.T(Rz(np.deg2rad(rot)))
    wall_x = d - hw_depth(key)
    tb = lambda pose: PL.to_base(Bw, *pose)
    c = carrier
    res = dict(rot=rot, carrier=c, M=M)
    # ---- carrier: carry -> pre -> seat (-> twist)
    seat, pre = tb(tool(M, hold)), tb(tool(M, hold, PRE + 0.02))
    q_seat, w_seat = seed(c, seat, wall_x, prefer=None)
    if q_seat is None:
        return None
    ins = line(c, seat, pre, q_seat, wall_x, 13)
    if ins is None:
        return None
    Mc = PL.T(np.eye(3), (CARRY[0], 0, 0)) @ M
    Mc[2, 3] += CARRY[1]
    carry = tb(tool(Mc, hold))
    tr = PL.cartesian(c, PL.interp_tool(pre, carry, 15), ins[-1], wall_x)
    if tr is None:
        return None
    res.update(seat=q_seat, insert=ins[::-1], transfer=tr[::-1], carry=tr[-1], w=w_seat, Mc=Mc)
    q_hold = q_seat
    if it["action"] == "twist":
        act = line(c, seat, tb(tool(M, hold, 0.0, np.deg2rad(hold["turn"]))), q_seat, wall_x, 13, twist=True)
        if act is None:
            return None
        res["act"] = act
        q_hold = act[-1]
    stow = PL.stow_pose()
    w = 1 - c
    if not drives:                       # one-arm job: stay clear of the parked arm all the way
        path = np.vstack([res["transfer"], res["insert"]] + ([res["act"]] if "act" in res else []))
        if not clear_of(c, path, stow[w], margin=0.03):
            return None
        res["score"] = w_seat
        return res
    # ---- worker: visit each drive key with the carrier static at its seat pose
    visits, prev, score = [], stow[w], w_seat
    for g in drives:
        grasp, gpre = tb(tool(M, g)), tb(tool(M, g, PRE))
        turn = tb(tool(M, g, 0.0, np.deg2rad(g["turn"])))
        post = tb(tool(M, g, PRE, np.deg2rad(g["turn"])))
        q_g, w_g = seed(w, grasp, wall_x, other_q=q_seat, prefer=prev)
        if q_g is None:
            return None
        down = line(w, grasp, gpre, q_g, wall_x, 9)
        tw = line(w, grasp, turn, q_g, wall_x, 13, twist=True)
        if down is None or tw is None:
            return None
        up = line(w, turn, post, tw[-1], wall_x, 9)
        if up is None:
            return None
        if not clear_of(w, np.vstack([down, tw, up]), q_seat):
            return None
        visits.append(dict(down=down[::-1], turn=tw, up=up, g=g))
        prev = up[-1]
        score = min(score, w_g)
    res.update(worker=w, visits=visits, score=score)
    if not full:
        return res
    # transits (RRT, wall-aware): stow -> first key, key -> key, last key -> stow
    tip_x = d - hw_depth(key) - TIP_CLEAR
    with_wall(wall_x, tip_x)
    try:
        trans, a = [], stow[w]
        for v in visits:
            P, ok = transit(w, a, v["down"][0], q_seat)
            if not ok:
                return None
            trans.append(P)
            a = v["up"][-1]
        P, ok = transit(w, a, stow[w], q_seat)
        if not ok:
            return None
        trans.append(P)
    finally:
        no_wall()
    res["transits"] = trans
    return res


def choose(key, debug=False):
    """Screen (d, dy, rot, carrier) by seated manipulability, then solve fully; best feasible wins."""
    it = item(key)
    y_site = PL.payload_center_y(key, *SITE)
    PL.NPSI = 24
    cands = []
    for rot in (0, 90, 180, 270):
        for d in np.arange(0.9, 1.81, 0.1):
            for dy in np.arange(-0.5, 0.51, 0.1):
                Bw = PL.base_T(-d, y_site + dy, 0.0)
                for c in (0, 1):
                    r = solve(key, Bw, d, rot, c, full=False)
                    if r is not None:
                        cands.append((r["score"] - 0.25 * abs(dy) - 0.15 * max(d - 1.3, 0), d, dy, rot, c))
    cands.sort(reverse=True)
    if debug:
        print(key, "screened", len(cands), cands[:5], flush=True)
    PL.NPSI = 48
    for sc, d, dy, rot, c in cands[:12]:
        Bw = PL.base_T(-d, y_site + dy, 0.0)
        r = solve(key, Bw, d, rot, c, full=True)
        if r is not None:
            PL.NPSI = 72
            return dict(d=d, dy=dy, rot=rot, carrier=c, res=r, y_site=y_site, score=sc)
    PL.NPSI = 72
    raise RuntimeError(f"{key}: no feasible base placement ({len(cands)} screened)")


# ------------------------------------------------------------------ camera
def make_camera(site, base, duration, side, high):
    """Like plan.make_camera, but the close shots look from the side away from the arm doing the work (and from
    higher up for the two-arm jobs), so the gripper on the panel is not hidden behind its own arm."""
    S = site["M"][:3, 3]
    xb, yb = site["base"]
    tt = site["t"]

    def at(t):
        x, y, yaw, _ = base(t)
        rob = np.array([x, y, 0.75])
        shots = [
            (0.0, np.array([x - 3.6, y - 4.6, 2.3]), rob + [0.6, 0.4, 0.0], 50.0),
            (tt["drive"] - 1.5, np.array([xb - 2.6, yb + side * 3.2, 2.0]), np.array([xb + 0.6, yb, 0.85]), 42.0),
            (tt["move"] + 1.0, S + [-1.30, side * 1.60, 0.70], S + [-0.40, 0.0, -0.08], 42.0),
            (tt["insert"] + 0.4, S + [-0.50, side * 1.20, 0.55 + high], S + [-0.06, 0.0, -0.04], 40.0),
            (tt["retract"], S + [-0.52, side * 1.22, 0.55 + high], S + [-0.06, 0.0, -0.04], 40.0),
            (tt["stow"], S + [-1.10, side * 1.45, 0.60], S + [-0.25, 0.0, -0.05], 42.0),
            (tt["back"], np.array([xb - 2.7, yb + side * 3.0, 1.9]), np.array([-0.4, 0.0, 0.85]), 45.0),
            (duration, np.array([xb - 4.2, yb + side * 3.7, 2.4]), np.array([-0.3, 0.0, 0.8]), 48.0),
        ]
        for (ta, pa, ga, fa), (tb, pb, gb, fb) in zip(shots, shots[1:]):
            if t <= tb:
                u = PL.smooth((t - ta) / max(tb - ta, 1e-9))
                return pa + (pb - pa) * u, ga + (gb - ga) * u, fa + (fb - fa) * u
        return shots[-1][1], shots[-1][2], shots[-1][3]
    return at


# ------------------------------------------------------------------ plan
CAPS = {
    "R1": ["Carrying an R1 panel by its centre twist key (cams open)",
           "1 · Line up with the open voxel face (wrist D415)",
           "2 · Seat: the petals steer it in, four bore pins locate (~0 N)",
           "3 · Twist A7 +90°: the hidden linkage turns all four bore cams",
           "4 · Release and retract",
           "Installed. Removal: grasp, twist back, lift off"],
    "R1-RD": ["Arm 1 carries an R1-RD flat-face panel by a corner key",
              "1 · Line up with the open voxel face (wrist D415)",
              "2 · Seat: the petals steer it in, four bore pins locate (~0 N)",
              "3 · Arm 2 turns the opposite corner key 90°: the linkage locks all four cams",
              "4 · Both arms release and retract",
              "Installed flush. Removal: turn the key back, lift off"],
    "R2-RD": ["Arm 1 carries an R2-RD flat-face panel by a fixed corner key",
              "1 · Line up with the open voxel face (wrist D415)",
              "2 · Seat: the petals steer it in, four bore pins locate (~0 N)",
              "3 · Arm 2 turns corner key A 90°: two bore cams lock",
              "4 · Arm 2 turns corner key B 90°: the other two cams lock",
              "5 · Both arms release and retract",
              "Installed flush. Removal: turn both keys back, lift off"],
    "R3": ["Carrying an R3 panel: the grasp squeezes the tabs, all eight dogs pulled in",
           "1 · Line up with the open voxel face (wrist D415)",
           "2 · Seat: the petals steer it in, four bore pins locate (~0 N)",
           "3 · Open the gripper: springs push the dogs out behind the boss ends",
           "4 · Retract",
           "Installed. Removal: squeeze the tabs again, lift off"],
    "R3-RD": ["Carrying an R3-RD flat-face panel: the grasp squeezes the corner tabs (dogs in)",
              "1 · Line up with the open voxel face (wrist D415)",
              "2 · Seat: the petals steer it in, four bore pins locate (~0 N)",
              "3 · Open the gripper: springs push the dogs out behind the boss ends",
              "4 · Retract",
              "Installed flush. Removal: squeeze the corner tabs, lift off"],
}


def short_title(key):
    t = item(key)["title"]
    rest = t.split("·", 1)[-1].strip() if "·" in t else t
    return f"Panel · {key} {rest[:1].lower() + rest[1:]}"


def build_plan(key):
    import time
    t0_ = time.time()
    ch = choose(key)
    r, d, dy = ch["res"], ch["d"], ch["dy"]
    xb, yb = -d, ch["y_site"] + dy
    c = r["carrier"]
    it = item(key)
    stow = PL.stow_pose()
    JH, JO = PL.JAW_HOLD, PL.JAW_OPEN
    # ---- timing
    t_drive1, t_mv0 = 11.0, 12.0
    t_mv1 = t_mv0 + 3.2
    t_in1 = t_mv1 + 3.0
    arms = [PL.ArmPlan(), PL.ArmPlan()]
    events = [(0.0, "attach", f"{key}:{b}", c) for b in it["bodies"]]
    events.append((t_in1, "fix", f"{key}:panel", c))
    caps = CAPS[key]
    cap_t = [0.0, t_mv0, t_mv1]
    ap = arms[c]
    t = ap.add(PL.Segment(0, t_mv0, "hold", qa=r["carry"]))
    t = ap.add(PL.Segment(t, t_mv1, "samples", samples=r["transfer"]))
    t = ap.add(PL.Segment(t, t_in1, "samples", samples=r["insert"]))
    scripted = {}
    if it["action"] == "twist":
        rotor = [b for b in it["bodies"] if b != "panel"]
        t_act1 = t_in1 + 2.6
        t = ap.add(PL.Segment(t, t_act1, "samples", samples=r["act"]))
        t_rel = t_act1 + 0.9
        t = ap.add(PL.Segment(t, t_rel, "hold", qa=r["act"][-1]))
        events += [(t_rel - 0.1, "fix", f"{key}:{b}", c) for b in rotor]
        q_end = r["act"][-1]
        cap_t += [t_in1, t_act1]
        ap.grip = [(0, JH), (t_act1 + 0.05, JH), (t_rel - 0.1, JO)]
        t_act = t_in1
    elif it["action"] == "squeeze":
        t_act = t_in1 + 0.3
        t_rel = t_act + 1.2
        t = ap.add(PL.Segment(t, t_rel, "hold", qa=r["insert"][-1]))
        q_end = r["insert"][-1]
        ap.grip = [(0, JH), (t_act, JH), (t_rel - 0.1, JO)]
        for b in ("tabR", "tabL"):
            events.append((t_in1, "fix", f"{key}:{b}", c))
        cap_t += [t_act, t_rel]
        tab = it["tab"]
        ax = np.array([np.cos(np.deg2rad(tab["axis_yaw"])), np.sin(np.deg2rad(tab["axis_yaw"])), 0.0])
        armc = arms[c]

        def tab_pose(bk, sgn):
            """Tabs follow the opening fingers outward (springs), up to their travel, from the seated pose."""
            def f(tq, poses):
                if tq < t_in1 or bk not in poses:
                    return None
                off = float(np.clip((armc.jaw(tq) - tab["jaw0"]) / 2, 0.0, tab["travel"]))
                return poses[bk] @ PL.T(np.eye(3), sgn * off * ax)
            return f
        scripted = {f"{key}:tabR": tab_pose(f"{key}:tabR", 1.0), f"{key}:tabL": tab_pose(f"{key}:tabL", -1.0)}
    else:                                            # two-arm: the worker visits the drive keys
        w = r["worker"]
        bp = arms[w]
        bp.add(PL.Segment(0, t_in1, "hold", qa=stow[w]))
        grip = [(0, JO)]
        tt = t_in1
        for k, v in enumerate(r["visits"]):
            Pm = r["transits"][k]
            dur = float(np.clip(1.2 + 1.1 * np.abs(np.diff(Pm, axis=0)).max(1).sum(), 2.6, 5.5))
            tt = bp.add(PL.Segment(tt, tt + dur, "samples", samples=Pm))
            tt = bp.add(PL.Segment(tt, tt + 1.4, "samples", samples=v["down"]))
            t_close = tt
            tt = bp.add(PL.Segment(tt, tt + 0.6, "hold", qa=v["down"][-1]))
            t_turn0 = tt
            tt = bp.add(PL.Segment(tt, tt + 2.0, "samples", samples=v["turn"]))
            t_open = tt
            tt = bp.add(PL.Segment(tt, tt + 0.7, "hold", qa=v["turn"][-1]))
            tt = bp.add(PL.Segment(tt, tt + 1.2, "samples", samples=v["up"]))
            grip += [(t_close, JO), (t_close + 0.5, JH), (t_open, JH), (t_open + 0.6, JO)]
            body = f"{key}:{v['g']['body']}"
            events += [(t_in1, "fix", body, c), (t_close + 0.55, "attach", body, w), (t_open + 0.05, "fix", body, w)]
            cap_t.append(t_turn0 - 0.6)
        Pm = r["transits"][-1]
        dur = float(np.clip(1.2 + 1.1 * np.abs(np.diff(Pm, axis=0)).max(1).sum(), 2.6, 5.5))
        t_w_done = bp.add(PL.Segment(tt, tt + dur, "samples", samples=Pm))
        t_act = t_in1
        t_rel = t_w_done + 0.8                                 # arm 1 lets go once arm 2 is parked
        t = ap.add(PL.Segment(t, t_rel, "hold", qa=r["insert"][-1]))
        q_end = r["insert"][-1]
        ap.grip = [(0, JH), (t_rel - 0.8, JH), (t_rel - 0.1, JO)]
        bp.grip = grip
        cap_t.append(t_rel - 0.8)
    # ---- carrier: retract and park (the worker, if any, parks first)
    ret = PL.retract(c, q_end, d)
    t_ret1 = ap.add(PL.Segment(t, t + 2.0, "samples", samples=ret))
    other = stow[1 - c]
    path, ok = PL.stow_path(c, ret[-1], stow[c], other)
    if not ok:
        print(f"warning: {key}: no collision-free parking path for arm {c}", flush=True)
    t_stow1 = t_ret1 + 4.0
    ap.add(PL.Segment(t_ret1, t_stow1, "samples", samples=path))
    t_back0, t_back1 = t_stow1 + 0.3, t_stow1 + 4.3
    duration = t_back1 + 1.7
    ap.add(PL.Segment(t_stow1, duration, "hold", qa=stow[c]))
    for a in (0, 1):
        if not arms[a].segs:
            arms[a].add(PL.Segment(0, duration, "hold", qa=stow[a]))
            arms[a].grip = [(0, JO)]
        elif arms[a].segs[-1].t1 < duration:
            arms[a].add(PL.Segment(arms[a].segs[-1].t1, duration, "hold", qa=arms[a].segs[-1].at(arms[a].segs[-1].t1)))
        arms[a].grip.append((duration, JO))
    cap_t += [t_stow1]
    captions = list(zip(cap_t, caps[:len(cap_t)]))
    # ---- base path
    start = (xb - 5.2, yb - 3.2, np.deg2rad(28.0))
    drive, _ = PL.base_path(start, (xb, yb, 0.0), 0.0, t_drive1)
    back, _ = PL.base_path((xb, yb, 0.0), (xb - 1.1, yb - 0.25, np.deg2rad(8.0)), t_back0, t_back1, reverse=True)

    def base(tq):
        if tq <= t_drive1:
            return drive(tq)
        if tq < t_back0:
            return xb, yb, 0.0, drive(t_drive1)[3]
        x, y, yaw, s = back(tq)
        return x, y, yaw, drive(t_drive1)[3] - s

    Bf = PL.base_T(xb, yb, 0.0)
    site = dict(i=SITE[0], j=SITE[1], M=r["M"], base=(xb, yb), standoff=d, y_offset=dy, carry_dx=CARRY[0],
                score=r["score"], carry_B=np.linalg.inv(Bf) @ r["Mc"], arms=sorted({c} | ({r["worker"]} if "worker" in r else set())),
                rot=r["rot"], t=dict(drive=t_drive1, move=t_mv0, insert=t_mv1, act=t_act, release=t_rel,
                                     retract=t_rel + 0.6, stow=t_ret1, back=t_back0))
    inst = [(key + "@L", i, j) for i, j in NEIGH + FAR]
    busy = r.get("worker", c)                      # the arm doing the visible work: arm 0 sits on +y
    cam = make_camera(site, base, duration, side=-1.0 if busy == 0 else 1.0, high=0.35 if "worker" in r else 0.15)
    print(f"[{key}] rot {r['rot']}°, carrier arm {c}" + (f", worker arm {r['worker']}" if "worker" in r else "")
          + f", base ({xb:.2f}, {yb:.2f}), standoff {d:.2f} m, {duration:.1f} s, planned in {time.time() - t0_:.0f}s",
          flush=True)
    return PL.Plan(key, short_title(key), duration, base, arms, sorted(events, key=lambda e: e[0]), captions, cam,
                   site, {}, inst, notes=dict(steps=it["install"], tagline=it["tagline"], arms_text=it["arms"],
                                               bodies=it["bodies"], scripted=scripted, name=f"top5_{key}"))
