"""Task planning for the three install videos: analytic 7-DoF IK with gripper orientation, collision
checks against the platform (cad/mobile_platform sphere model), base placement search, and the
time-parametrised plan (base path, arm joint targets, gripper, payload attach/fix events, captions).

World: +Z up, the voxel wall's front face is the plane x = 0 with outward normal -X; the robot works
from x < 0. Face frame (hardware study): X up, Y = world +Y, Z = world -X (out of the wall).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np

from . import robot as RB
from .paths import ASSETS, kin
from mobile_platform import evaluate as EV

META = json.loads((ASSETS / "meta.json").read_text())
P = META["pitch"]                                   # 0.30825 m
ZC0 = P / 2 + 0.03                                  # bottom-row face-centre height (sits on a 30 mm footing)
R_FW = np.array([[0, 0, -1.0], [0, 1.0, 0], [1.0, 0, 0]])   # columns: face X, Y, Z in world
ROWS, COLS, LAYERS = 5, range(-2, 3), 2
PL_ROWS = ROWS
JAW_HOLD = 0.024                                    # study's grasp key: 24 mm between the grip faces
JAW_OPEN = 0.080
kin.D_WT = 0.081 + RB.tcp_offset(JAW_HOLD) + RB.FT_GRIP_SHIFT   # wrist centre -> custom-fingertip grip point
JLIM = np.deg2rad([170, 120, 170, 120, 170, 120, 175])   # iiwa 14 axis limits
J_MARGIN = np.deg2rad(8.0)                               # planned motions keep this far from every limit
PLAT_MARGIN = 0.02                                       # ... and this far [m] from the platform (arm envelope)
LIM = JLIM - J_MARGIN
NPSI = 72


# ------------------------------------------------------------------ small SE(3) helpers
def T(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def site_frame(i, j, k=0):
    """Face frame (4x4, world) of lattice site row i (up), column j (+Y), layer k (into the wall)."""
    return T(R_FW, (k * P, j * P, ZC0 + i * P))


def smooth(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * u * (10 - 15 * u + 6 * u * u)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------------ robot model for planning
D = MOUNTS = OBS = None


def use_design(spec=None):
    """Plan for a platform layout (default: sim/assets/platform.json, else layout F)."""
    global D, MOUNTS, OBS
    D = RB.design(spec)
    D.mounts = RB.mount_frames(D)
    MOUNTS = D.mounts
    OBS = [EV._arm_obstacles(D, a) for a in (0, 1)]
    return D


use_design()
PHI0 = np.arctan2(RB.R_OFF[1, 0], RB.R_OFF[0, 0])   # link7 closing axis angle in the kin R7 frame


def base_T(x, y, yaw, z=0.0):
    return T(Rz(yaw), (x, y, z))


def ik(arm, p_B, a_B, c_B, n_psi=None, wall_x=None):
    """All valid joint solutions (kin convention, 7 joints) for TCP p, approach a, closing axis c
    (base frame). Returns (Q (M,7), w (M,), psi index (M,))."""
    R_m, t_m = MOUNTS[arm]
    pL, aL, cL = R_m.T @ (p_B - t_m), R_m.T @ a_B, R_m.T @ c_B
    sol = kin.ik_family(pL[None], aL[None], n_psi or NPSI)
    q6 = sol["q"][0]
    reach = sol["ok"][0] | True
    k = kin.fk(np.concatenate([q6, np.zeros((len(q6), 1))], 1))
    R6 = k["R7"]
    c6 = np.einsum("kji,j->ki", R6, cL)
    q7 = np.arctan2(c6[:, 1], c6[:, 0]) - PHI0
    out, ws, ps = [], [], []
    w = sol["w"][0] / EV.W_REF
    L = np.linalg.norm(pL - aL * kin.D_WT - np.array([0, 0, kin.D_BS]))
    if L > kin.D_SE + kin.D_EW - 1e-3:
        return np.zeros((0, 7)), np.zeros(0), np.zeros(0, int)
    for ip in range(len(q6)):
        q1, q2, q3, q4, q5, q6_ = q6[ip]
        for b2 in (0, 1):
            for b4 in (0, 1):
                for b6 in (0, 1):
                    for fl in (0, 1):
                        q = np.array([q1 + np.pi * b2, -q2 if b2 else q2, q3 + np.pi * (b2 + b4), -q4 if b4 else q4,
                                      q5 + np.pi * (b4 + b6), -q6_ if b6 else q6_, q7[ip] + np.pi * (b6 + fl)])
                        q = wrap(q)
                        if np.all(np.abs(q) <= LIM):
                            out.append(q)
                            ws.append(w[ip])
                            ps.append(ip)
    if not out:
        return np.zeros((0, 7)), np.zeros(0), np.zeros(0, int)
    Q = np.array(out)
    ok = ~collides(arm, Q, wall_x)
    return Q[ok], np.array(ws)[ok], np.array(ps)[ok]


def spheres_B(arm, Q):
    R_m, t_m = MOUNTS[arm]
    k = kin.fk(Q)
    X, r = kin.sphere_points(k["S"], k["E"], k["W"], k["F"], k["T"])
    return X @ R_m.T + t_m, r


def collides(arm, Q, wall_x=None):
    """Arm envelope (spheres_AA) vs platform OBBs (+PLAT_MARGIN), floor and optional wall. The arm's own base
    column/mount parts are checked against the envelope minus the shoulder and the first link spheres."""
    X, r = spheres_AA(arm, np.atleast_2d(Q))
    own = [o for o in OBS[arm] if o[3]]
    other = [o for o in OBS[arm] if not o[3]]
    hit = EV._hit_obbs(X, r + PLAT_MARGIN, other, n_skip=0)
    if own:
        hit |= EV._hit_obbs(X[..., :-1, :], r[:-1] + PLAT_MARGIN, own, n_skip=3)
    Xb, rb = spheres_B(arm, np.atleast_2d(Q))
    hit |= (X[..., 2] - r < 0.02).any(-1)
    if wall_x is not None:          # wall: thin model, fingertips excluded (they touch the hardware on purpose)
        hit |= (Xb[..., :-1, 0] + rb[:-1] > wall_x + 0.004).any(-1)
    return hit


# Arm-to-arm checks use a conservative envelope of the Menagerie iiwa collision geometry: the planner's link
# spheres padded (links 3-6 reach up to ~70 mm past them) plus a shoulder (link 2) sphere about A2.
# Checked against the Newton model over random poses by lunar.validate.envelope_check.
AA_PAD = np.array([0.06, 0.06, 0.065, 0.076, 0.054, 0.06, 0.011, 0.005, 0.005, 0.005])
SHOULDER_R, SHOULDER_UP = 0.14, 0.0


def spheres_AA(arm, Q):
    """Sphere centres/radii for arm-to-arm checks: padded link spheres + the shoulder housing."""
    R_m, t_m = MOUNTS[arm]
    k = kin.fk(np.atleast_2d(Q))
    X, r = kin.sphere_points(k["S"], k["E"], k["W"], k["F"], k["T"])
    X = np.concatenate([X, k["S"][..., None, :]], -2)
    r = np.r_[r + AA_PAD, SHOULDER_R]
    return X @ R_m.T + t_m, r


def arms_clash(QL, QR, margin=0.02):
    XL, r = spheres_AA(0, np.atleast_2d(QL))
    XR, _ = spheres_AA(1, np.atleast_2d(QR))
    d = np.linalg.norm(XL[:, :, None, :] - XR[:, None, :, :], axis=-1)
    return (d < r[:, None] + r[None, :] + margin).any((1, 2))


def tool_world(Mpay, grasp, yaw=0.0):
    """Pad-centre pose for a handle at `grasp` (face/payload frame), closing along local X rotated by yaw
    about the payload's outward Z: returns p, approach a (= -Z), closing c (world)."""
    R = Mpay[:3, :3]
    p = Mpay[:3, :3] @ np.asarray(grasp) + Mpay[:3, 3]
    a = -R[:, 2]
    c = R @ np.array([np.cos(yaw), np.sin(yaw), 0.0])
    return p, a, c


def to_base(Bw, p, a, c):
    Ri, ti = Bw[:3, :3].T, -Bw[:3, :3].T @ Bw[:3, 3]
    return Ri @ p + ti, Ri @ a, Ri @ c


def pick_closest(Q, q_prev, w=None):
    d = np.abs(Q - q_prev) * np.array([1.4, 1.4, 1.0, 1.2, 0.8, 0.8, 0.5])
    score = d.sum(1) - (0.15 * w if w is not None else 0)
    return int(np.argmin(score))


def cartesian(arm, poses, q0, wall_x=None):
    """IK along a list of (p, a, c) base-frame poses keeping continuity from q0. Returns (K,7) or None."""
    out, q = [], q0
    for p, a, c in poses:
        Q, w, _ = ik(arm, p, a, c, None, wall_x)
        if len(Q) == 0:
            return None
        i = pick_closest(Q, q, w)
        if np.max(np.abs(Q[i] - q)) > 0.35:
            return None
        q = Q[i]
        out.append(q)
    return np.array(out)


def best_seed(arm, p, a, c, wall_x, prefer=None):
    """Seated-pose solution: high manipulability, elbow away from the robot's centre line and up."""
    Q, w, _ = ik(arm, p, a, c, None, wall_x)
    if len(Q) == 0:
        return None, 0.0
    k = kin.fk(Q)
    R_m, t_m = MOUNTS[arm]
    E = k["E"] @ R_m.T + t_m
    side = 1.0 if arm == 0 else -1.0
    score = w + 0.6 * np.clip(side * E[:, 1], -0.3, 0.6) + 0.4 * np.clip(E[:, 2] - 0.8, -0.3, 0.4)
    if prefer is not None:
        score -= 0.05 * np.abs(wrap(Q - prefer)).sum(1)
    i = int(np.argmax(score))
    return Q[i], float(w[i])


# ------------------------------------------------------------------ plan containers
@dataclass
class Segment:
    t0: float
    t1: float
    kind: str                       # 'hold' | 'joint' | 'samples'
    qa: np.ndarray = None
    qb: np.ndarray = None
    samples: np.ndarray = None

    def at(self, t):
        u = (t - self.t0) / max(self.t1 - self.t0, 1e-9)
        if self.kind == "hold":
            return self.qa
        s = smooth(u)
        if self.kind == "joint":
            return self.qa + (self.qb - self.qa) * s
        k = s * (len(self.samples) - 1)
        i = min(int(k), len(self.samples) - 2)
        f = k - i
        return self.samples[i] + (self.samples[i + 1] - self.samples[i]) * f


@dataclass
class ArmPlan:
    segs: list = field(default_factory=list)
    grip: list = field(default_factory=list)          # (t, jaw) keyframes

    def q(self, t):
        for s in self.segs:
            if t <= s.t1:
                return s.at(max(t, s.t0))
        return self.segs[-1].at(self.segs[-1].t1)

    def jaw(self, t):
        ks = self.grip
        if t <= ks[0][0]:
            return ks[0][1]
        for (ta, ja), (tb, jb) in zip(ks, ks[1:]):
            if t <= tb:
                return ja + (jb - ja) * smooth((t - ta) / max(tb - ta, 1e-9))
        return ks[-1][1]

    def add(self, seg):
        self.segs.append(seg)
        return seg.t1


@dataclass
class Plan:
    key: str
    title: str
    duration: float
    base: object                                     # t -> (x, y, yaw, v, omega)
    arms: list                                       # [ArmPlan, ArmPlan]
    events: list                                     # (t, 'attach'|'fix', body_key, arm)
    captions: list                                   # (t, text)
    camera: object                                   # t -> (pos, target, fov)
    site: dict
    payload_rest: dict                               # body_key -> 4x4 world pose before attach (unused: held from t=0)
    installed: list                                  # (item key, group, 4x4 world pose) already on the wall
    notes: dict = field(default_factory=dict)


# ------------------------------------------------------------------ base path
def base_path(start, end, t0, t1, reverse=False):
    """Cubic Bezier from start (x, y, yaw) to end, heading-continuous, smooth speed profile. With reverse the
    base drives backwards (its yaw is the travel direction + pi)."""
    p0, p3 = np.array(start[:2]), np.array(end[:2])
    L_ = np.linalg.norm(p3 - p0)
    flip = np.pi if reverse else 0.0
    h0 = np.array([np.cos(start[2] + flip), np.sin(start[2] + flip)])
    h3 = np.array([np.cos(end[2] + flip), np.sin(end[2] + flip)])
    p1, p2 = p0 + h0 * L_ * 0.4, p3 - h3 * L_ * 0.4
    us = np.linspace(0, 1, 2001)
    B = ((1 - us) ** 3)[:, None] * p0 + (3 * (1 - us) ** 2 * us)[:, None] * p1 + (3 * (1 - us) * us ** 2)[:, None] * p2 \
        + (us ** 3)[:, None] * p3
    seg = np.linalg.norm(np.diff(B, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    total = s[-1]

    def at(t):
        if t <= t0:
            return start[0], start[1], start[2], 0.0
        if t >= t1:
            return end[0], end[1], end[2], 0.0
        u = (t - t0) / (t1 - t0)
        ss = smooth(u) * total
        k = np.searchsorted(s, ss)
        k = min(max(k, 1), len(B) - 1)
        d = B[k] - B[k - 1]
        x, y = np.interp(ss, s, B[:, 0]), np.interp(ss, s, B[:, 1])
        return float(x), float(y), float(wrap(np.arctan2(d[1], d[0]) + flip)), float(ss)
    return at, total


# ------------------------------------------------------------------ scenarios
SCEN = {
    "panel": dict(key=META.get("panel_key", "C19"), site=(2, 0), arms=1, carry=(-0.16, -0.12), action="twist",
                  twist=np.deg2rad(90.0),
                  title="Panel · " + (lambda t: t.split("·")[0].strip() + " " + (lambda u: u[:1].lower() + u[1:])(
                      t.split("·", 1)[-1].strip()))(META["items"][META.get("panel_key", "C19")]["title"])),
    "box1": dict(key=META.get("box1_key", "B5"), site=(2, 1), arms=1, carry=(-0.14, 0.06), action="push", push=0.004,
                 title="Single-voxel box · " + (lambda t: t.split("·")[0].strip() + " " + (lambda u: u[:1].lower() + u[1:])(
                     t.split("·", 1)[-1].strip()))(META["items"][META.get("box1_key", "B5")]["title"])),
    "box2": None,                                   # filled from META["large_key"] below
}
DECOR = [("C19", 0, -2), ("C19", 0, 0), ("C19", 0, 1), ("C19", 0, 2), ("C19", 1, 2), ("C19", 2, -2),
         ("C19", 4, -2), ("C19", 4, 2), ("C19", 1, 1)]          # C19 panels already on the wall (decoration)


LK = META.get("large_key", "M2")
LI = META["items"][LK]
L_ROWS = sorted({i for i, _ in LI["sites"]})
L_COLS = sorted({j for _, j in LI["sites"]})
L_LABEL = f"{len(L_ROWS)}×{len(L_COLS)}"          # user's convention: "2x3" = 2 voxels high x 3 wide
SCEN["box2"] = dict(key=LK, site=None, arms=2, carry=(-0.14, 0.08), action=LI["action"],
                    hang=LI.get("hang_mm", 0.0) / 1000, twist=np.deg2rad(LI.get("twist_deg", 90.0)), push=0.004,
                    title=(lambda t: f"{L_LABEL} box · {LK} {t[:1].lower() + t[1:]}")(LI["title"].split("·", 1)[-1].strip()))


def cover(key, site):
    return {(site[0] + i, site[1] + j) for i, j in META["items"][key].get("sites", [(0, 0)])}


EARLIER = cover(SCEN["panel"]["key"], SCEN["panel"]["site"]) | cover(SCEN["box1"]["key"], SCEN["box1"]["site"])


def large_origins():
    """Wall sites (i0, j0) for the large box's bottom-left cell: fits the 5 x 5 wall, leaves the earlier
    videos' hardware in place if possible, lowest rows first, then nearest the centre."""
    out = []
    for i0 in range(PL_ROWS):
        for j0 in COLS:
            cells = [(i0 + i, j0 + j) for i, j in LI["sites"]]
            if all(0 <= a < PL_ROWS and b in COLS for a, b in cells):
                cy = j0 + 0.5 * (max(j for _, j in LI["sites"]))
                out.append((bool(EARLIER & set(cells)), i0, abs(cy), (i0, j0)))
    return [o[-1] for o in sorted(out)]


def payload_center_y(key, i, j):
    it = META["items"][key]
    if "bbox" in it:
        c = 0.5 * (np.array(it["bbox"][0]) + np.array(it["bbox"][1]))
        return float((payload_frame(key, i, j) @ np.array([c[0], c[1], 0.0, 1.0]))[1])
    return float(site_frame(i, j)[1, 3])


def payload_frame(key, i, j):
    """World pose of the payload's face frame when installed with its datum cell on wall site (i, j)."""
    M = site_frame(i, j)
    c0 = META["items"][key].get("cell0")
    if c0 is not None:
        M = M @ T(np.eye(3), (-c0[0], -c0[1], 0.0))
    return M


def installed_for(name, site):
    """Hardware already on the wall: decoration panels plus the earlier videos' installs (panel -> box1 ->
    box2), minus anything that overlaps the current target."""
    prior = {"panel": [], "box1": [(SCEN["panel"]["key"], *SCEN["panel"]["site"])],
             "box2": [(SCEN["panel"]["key"], *SCEN["panel"]["site"]), (SCEN["box1"]["key"], *SCEN["box1"]["site"])]}
    busy = cover(SCEN[name]["key"], site)
    out = []
    for it, i, j in prior[name] + DECOR:
        c = cover(it, (i, j))
        if not (c & busy):
            out.append((it, i, j))
            busy |= c
    return out


def shorten(text, n=92):
    t = text.strip().rstrip(".")
    if len(t) <= n:
        return t
    for sep in (": ", "; ", " (", ", "):
        k = t.find(sep, 25)
        if 0 < k <= n:
            return t[:k]
    return t[: n - 1].rsplit(" ", 1)[0] + "…"


def generic_captions(steps, times, label, sc):
    """Install steps from the hardware study, aligned from the end: release -> action -> seat."""
    st = [shorten(x) for x in steps]
    body = st[1:] if len(st) > 1 else st
    t0, t_mv0, t_mv1, t_in1, t_act1, t_stow = times
    line_up = (f"Line up {sc['hang'] * 1000:.1f} mm above the final position" if sc["action"] == "hang"
               else "Line up with the open voxel faces")
    phases = [t_mv1, t_in1, t_act1][-len(body):] if len(body) <= 3 else [t_mv1, t_in1, t_act1]
    tail = body[-len(phases):]
    caps = [(0.0, f"Both arms carry the {label} box by its handles"), (t_mv0, f"1 · {line_up}")]
    for k, (tp, txt) in enumerate(zip(phases, tail)):
        caps.append((tp, f"{k + 2} · {txt}"))
    caps.append((t_stow, f"Installed across {label} voxels"))
    return caps


def keyposes(sc, Mi, Bw, carry_dx, carry_dz):
    """Tool poses (base frame) for each grasp at: carry, pre-insert, seated, action-end."""
    item = META["items"][sc["key"]]
    out = []
    for g in item["grasp"]:
        def pose(dz_face=0.0, dx_face=0.0, yaw=0.0, M=Mi):
            Mp = M @ T(np.eye(3), (dx_face, 0, dz_face))
            return to_base(Bw, *tool_world(Mp, g, yaw))
        Mc = T(np.eye(3), (carry_dx, 0, 0)) @ Mi          # world shift (x toward robot, z)
        Mc[2, 3] += carry_dz
        hang = sc.get("hang", 0.0)
        kp = dict(carry=to_base(Bw, *tool_world(Mc @ T(np.eye(3), (hang, 0, 0)), g)),
                  pre=pose(0.12, hang), seat=pose(0.0, hang))
        if sc["action"] == "twist":
            kp["act"] = pose(0.0, 0.0, sc["twist"])
        elif sc["action"] == "push":
            kp["act"] = pose(-sc["push"], 0.0)
        else:
            kp["act"] = pose(0.0, 0.0)
        out.append(kp)
    return out


def interp_tool(pa, pb, n, twist=None):
    (p0, a0, c0), (p1, a1, c1) = pa, pb
    out = []
    for u in np.linspace(0, 1, n):
        p = p0 + (p1 - p0) * u
        if twist is None:
            c = c0 + (c1 - c0) * u
        else:
            ang = np.arctan2(np.dot(np.cross(c0, c1), a0), np.dot(c0, c1)) * u
            K = np.array([[0, -a0[2], a0[1]], [a0[2], 0, -a0[0]], [-a0[1], a0[0], 0]])
            c = (np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K) @ c0
        c = c - np.dot(c, a0) * a0
        out.append((p, a0, c / np.linalg.norm(c)))
    return out


def arm_assign(sc, Mi, Bw):
    """Which arm takes which grasp (single-arm: the better one; M2: top handle -> left arm)."""
    n = len(META["items"][sc["key"]]["grasp"])
    if n == 2:
        return [0, 1] if True else [1, 0]
    return None


def solve_scenario(name, Bw, wall_x, carry_dx, carry_dz, arms_try=(0, 1)):
    """Return dict with per-arm joint keyframes + Cartesian sample paths, or None if infeasible."""
    sc = SCEN[name]
    i, j = sc["site"]
    Mi = payload_frame(sc["key"], i, j)
    kps = keyposes(sc, Mi, Bw, carry_dx, carry_dz)
    if len(kps) == 2:
        options = [((1, kps[0]), (0, kps[1])), ((0, kps[0]), (1, kps[1]))]   # (arm, grasp keyposes)
    else:
        options = [((a, kps[0]),) for a in arms_try]
    best = None
    for opt in options:
        res, score = {}, 0.0
        for arm, kp in opt:
            q_seat, w = best_seed(arm, *kp["seat"], wall_x)
            if q_seat is None:
                break
            ins = cartesian(arm, interp_tool(kp["seat"], kp["pre"], 13), q_seat, wall_x)
            act = cartesian(arm, interp_tool(kp["seat"], kp["act"], 13, twist=sc["action"] == "twist"), q_seat,
                            wall_x)
            if ins is None or act is None:
                break
            q_pre = ins[-1]
            # carry -> pre-insert as a straight payload translation (both grippers stay on their handles)
            tr = cartesian(arm, interp_tool(kp["pre"], kp["carry"], 15), q_pre, wall_x - 0.15)
            if tr is not None:
                tr = tr[::-1]
                q_carry = tr[0]
            else:
                Qc, wc, _ = ik(arm, *kp["carry"], None, wall_x - 0.15)
                if len(Qc) == 0:
                    break
                q_carry = Qc[pick_closest(Qc, q_pre, wc)]
            res[arm] = dict(seat=q_seat, insert=ins[::-1], act=act, pre=q_pre, carry=q_carry, transfer=tr, w=w)
            score += w
        else:
            if len(opt) == 2:
                if any(arms_clash(res[0][k], res[1][k]).any() for k in ("seat", "pre", "carry")):
                    continue
            else:                   # one-arm task: keep 30 mm from the parked arm along the whole motion
                a = opt[0][0]
                idle = stow_pose()[1 - a][None]
                path = [res[a]["carry"], res[a]["pre"], res[a]["seat"]] + list(res[a]["insert"]) + list(res[a]["act"])
                if res[a].get("transfer") is not None:
                    path += list(res[a]["transfer"])
                P_ = np.array(path)
                QL, QR = (P_, np.repeat(idle, len(P_), 0)) if a == 0 else (np.repeat(idle, len(P_), 0), P_)
                if arms_clash(QL, QR, margin=0.03).any():
                    continue
            if best is None or score > best[0]:
                best = (score, res, opt)
    return best


FAST = False          # layout search: fewer candidates, no full-resolution re-solve


def choose_base(name, y_site, debug=False):
    """Two-stage search: screen (d, dy) by seated-pose manipulability, then solve full paths."""
    global NPSI
    sc = SCEN[name]
    i, j = sc["site"]
    Mi = payload_frame(sc["key"], i, j)
    NPSI = 24
    cands = []
    for d in np.arange(0.9, 2.01, 0.1):
        for dy in np.arange(-0.6, 0.61, 0.1):
            Bw = base_T(-d, y_site + dy, 0.0)
            kps = keyposes(sc, Mi, Bw, sc["carry"][0], sc["carry"][1])
            W = np.zeros((len(kps), 2))
            for g, kp in enumerate(kps):
                for arm in (0, 1):
                    Q, w, _ = ik(arm, *kp["seat"], None, d)
                    Qp, wp_, _ = ik(arm, *kp["pre"], None, d)
                    if len(Q) and len(Qp):
                        W[g, arm] = min(w.max(), wp_.max())
            score = W[0].max() if len(kps) == 1 else max(min(W[0, 1], W[1, 0]), min(W[0, 0], W[1, 1]))
            if score > 0:
                cands.append((score - 0.25 * abs(dy) - 0.15 * max(d - 1.3, 0), d, dy))
    cands.sort(reverse=True)
    if debug:
        print("screened", len(cands), cands[:6])
    best = None
    NPSI = 36
    n_ok = 0
    for _, d, dy in cands[:14]:
        Bw = base_T(-d, y_site + dy, 0.0)
        for cdx in (sc["carry"][0], sc["carry"][0] + 0.06):
            r = solve_scenario(name, Bw, d, cdx, sc["carry"][1])
            if r is not None:
                sc_ = r[0] / len(r[2]) - 0.25 * abs(dy) - 0.15 * max(d - 1.3, 0)
                if best is None or sc_ > best[0]:
                    best = (sc_, d, dy, cdx, r)
                n_ok += 1
                break
        if FAST and n_ok >= 3:
            break
    NPSI = 72
    if best is not None and not FAST:            # re-solve the winner at full resolution
        _, d, dy, cdx, _ = best
        r = solve_scenario(name, base_T(-d, y_site + dy, 0.0), d, cdx, sc["carry"][1])
        if r is not None:
            best = (best[0], d, dy, cdx, r)
    return best


def _platform_clear(arm, X, r):
    best = (X[..., 2] - r).min(-1)
    for c, R, h, own in OBS[arm]:
        Xs, rs = (X[..., 3:, :], r[3:]) if own else (X, r)
        q = np.abs((Xs - c) @ R) - h
        dist = np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(-1), 0) - rs
        best = np.minimum(best, dist.min(-1))
    return best


_STOW = {}


PARK_ARM_MARGIN = 0.05      # parking motions: arm-to-arm clearance [m] (planner spheres; Newton's are ~1-2 cm fatter)
PARK_PAIR_MARGIN = 0.10     # the two parked poses keep at least this far apart


def stow_pose():
    """Idle (parking) poses for both arms, chosen as a pair: each folded on its own side and back over the deck,
    clear of the platform by PLAT_MARGIN and of the other parked arm by PARK_PAIR_MARGIN; also the driving pose."""
    key = id(D)
    if key in _STOW:
        return _STOW[key]
    g1 = np.deg2rad(np.arange(-165, 166, 15))
    g2 = np.deg2rad(np.arange(-105, 106, 15))
    g4 = np.deg2rad([-120, -105, -90, 90, 105, 120])
    g6 = np.deg2rad(np.arange(-105, 106, 15))
    G = np.stack(np.meshgrid(g1, g2, [0.0], g4, [0.0], g6, [0.0], indexing="ij"), -1).reshape(-1, 7)
    top = []
    for arm in (0, 1):
        X, r = spheres_B(arm, G)
        bad = collides(arm, G) | (X[..., 2] - r < 0.30).any(-1)
        side = 1.0 if arm == 0 else -1.0
        hi = (X[..., 2] + r).max(-1)
        over_y = np.maximum(np.abs(X[..., 1]) + r - 0.50, 0).max(-1)
        front = np.maximum(X[..., 0] + r - 0.75, 0).max(-1)
        cross = np.maximum(-side * X[..., 1] + r - 0.10, 0).max(-1)
        clear = np.clip(_platform_clear(arm, X, r), 0, 0.08)
        cost = (0.6 * hi + 3 * over_y + 3 * front + 3 * cross + 0.5 * X[..., 0].mean(-1)
                - 0.5 * (side * X[..., 1]).mean(-1) - 3.0 * clear + 1000 * bad)
        idx = np.argsort(cost)[:60]
        top.append((G[idx], cost[idx]))
    (QL, cL), (QR, cR) = top
    best, pair = np.inf, (QL[0], QR[0])
    for a in range(len(QL)):                 # cheapest pair that also clears the other parked arm
        ok = ~arms_clash(np.repeat(QL[a][None], len(QR), 0), QR, margin=PARK_PAIR_MARGIN)
        if ok.any():
            b = int(np.argmin(np.where(ok, cR, np.inf)))
            if cL[a] + cR[b] < best:
                best, pair = cL[a] + cR[b], (QL[a], QR[b])
    _STOW[key] = list(pair)
    return _STOW[key]


def _free(arm, Q, other_q, margin=PARK_ARM_MARGIN):
    """Per-row: inside the planning joint limits, clear of the platform/floor and of the (static) other arm."""
    Q = np.atleast_2d(Q)
    ok = ~collides(arm, Q) & (np.abs(Q) <= JLIM - np.deg2rad(2.0)).all(1)
    O = np.repeat(np.atleast_2d(other_q), len(Q), 0)
    QL, QR = (Q, O) if arm == 0 else (O, Q)
    return ok & ~arms_clash(QL, QR, margin=margin)


def _seg_free(arm, a, b, other_q, step=0.04, margin=PARK_ARM_MARGIN):
    n = int(np.ceil(np.abs(b - a).max() / step)) + 1
    return _free(arm, a + (b - a) * np.linspace(0, 1, n)[:, None], other_q, margin).all()


def _arm_gap(arm, q, other_q):
    XA, r = spheres_AA(arm, np.atleast_2d(q))
    XO, _ = spheres_AA(1 - arm, np.atleast_2d(other_q))
    return float((np.linalg.norm(XA[0][:, None] - XO[0][None], axis=-1) - (r[:, None] + r[None])).min())


def _path_ok(arm, P, other_q):
    return bool(_free(arm, P, other_q).all())


def _rrt_connect(arm, qa, qb, other_q, iters=4000, step=0.3, seed=0, margin=PARK_ARM_MARGIN):
    """Bidirectional RRT in joint space (planning limits), then shortcut smoothing. None if not found."""
    rng = np.random.default_rng(seed + 17 * arm)
    lo, hi = -(JLIM - J_MARGIN), JLIM - J_MARGIN
    Ta, Tb = ([qa], [-1]), ([qb], [-1])

    def nearest(Tr, q):
        V = np.array(Tr[0])
        return int(np.argmin(np.abs(V - q).max(1)))

    def extend(Tr, q):
        i = nearest(Tr, q)
        v = Tr[0][i]
        d = q - v
        m = np.abs(d).max()
        new = q if m <= step else v + d * (step / m)
        if _seg_free(arm, v, new, other_q, margin=margin):
            Tr[0].append(new)
            Tr[1].append(i)
            return new, m <= step
        return None, False

    def trace(Tr, i):
        out = []
        while i != -1:
            out.append(Tr[0][i])
            i = Tr[1][i]
        return out

    for it in range(iters):
        qr = rng.uniform(lo, hi) if rng.random() > 0.1 else Tb[0][0]
        new, _ = extend(Ta, qr)
        if new is not None:
            while True:                                   # greedy connect from the other tree
                nb, reached = extend(Tb, new)
                if nb is None:
                    break
                if reached:
                    pa, pb = trace(Ta, len(Ta[0]) - 1)[::-1], trace(Tb, len(Tb[0]) - 1)
                    path = pa + pb[1:]
                    if not np.allclose(path[0], qa):
                        path = path[::-1]
                    return _shortcut(arm, np.array(path), other_q, rng, margin=margin)
        Ta, Tb = Tb, Ta
    return None


def _shortcut(arm, P, other_q, rng, tries=150, margin=PARK_ARM_MARGIN):
    P = list(P)
    for _ in range(tries):
        if len(P) < 3:
            break
        i, j = sorted(rng.choice(len(P), 2, replace=False))
        if j - i < 2:
            continue
        if _seg_free(arm, P[i], P[j], other_q, margin=margin):
            P = P[:i + 1] + P[j:]
    return np.array(P)


def _resample(P, n=40):
    """Densify a waypoint path to n samples evenly spaced in max-joint distance (even speed along the path)."""
    d = np.r_[0, np.cumsum(np.abs(np.diff(P, axis=0)).max(1))]
    if d[-1] < 1e-9:
        return np.repeat(P[:1], n, 0)
    u = np.linspace(0, d[-1], n)
    return np.stack([np.interp(u, d, P[:, k]) for k in range(P.shape[1])], 1)


def stow_path(arm, qa, qb, other_q, n=25):
    """Collision-free joint path qa -> qb (platform, floor, joint limits, the static other arm): straight if
    free, else RRT-Connect + shortcutting. Returns (path, ok)."""
    lin = lambda a, b, m=n: a + (b - a) * np.linspace(0, 1, m)[:, None]
    # arm-to-arm margin: PARK_ARM_MARGIN, relaxed (not below 20 mm) to the gap the arm already has where it
    # starts or ends, so the path is never closer to the other arm than the accepted task pose itself
    m = float(np.clip(min(_arm_gap(arm, qa, other_q), _arm_gap(arm, qb, other_q)) - 0.005, 0.02, PARK_ARM_MARGIN))
    if _seg_free(arm, qa, qb, other_q, margin=m):
        return lin(qa, qb), True
    if not (_free(arm, qa, other_q, m).all() and _free(arm, qb, other_q, m).all()):
        return lin(qa, qb), False      # an end itself is blocked (reported by the CONOPS check / validation)
    for seed in range(3):
        P = _rrt_connect(arm, qa, qb, other_q, seed=seed, margin=m)
        if P is not None:
            return _resample(P, max(n, 40)), True
    return lin(qa, qb), False


def park(used, ret_end):
    """Parking after the job: arms in `used` go from their retract end to the stow pose, one after the other
    (the lower-index arm first while the other still sits at its retract end). Returns {arm: (path, ok)}."""
    stow = stow_pose()
    order = sorted(used)
    out = {}
    for k_, arm in enumerate(order):
        other = 1 - arm
        other_q = ret_end[other] if (other in used and k_ == 0) else stow[other]
        out[arm] = stow_path(arm, ret_end[arm], stow[arm], other_q)
    return out


def retract(arm, kp_end, d):
    """Straight pull-back along the approach axis after release (16 cm)."""
    k = kin.fk(kp_end)
    R_m, t_m = MOUNTS[arm]
    p = k["T"] @ R_m.T + t_m
    a = R_m @ k["a"]
    c_ = R_m @ (k["R7"] @ (RB.R_OFF @ np.array([1.0, 0, 0])))
    ret = cartesian(arm, [(p - a * s, a, c_) for s in np.linspace(0, 0.16, 9)], kp_end, d)
    return np.array([kp_end, kp_end]) if ret is None else ret


def build_plan(name):
    sc = SCEN[name]
    found = None
    for site in ([sc["site"]] if sc["site"] is not None else large_origins()):
        sc["site"] = site
        found = choose_base(name, payload_center_y(sc["key"], *site))
        if found is not None:
            break
        sc["site"] = None if name == "box2" else site
    if found is None:
        raise RuntimeError(f"no feasible base placement for {name}")
    i, j = sc["site"]
    y_site = payload_center_y(sc["key"], i, j)
    _, d, dy, cdx, (score, res, opt) = found
    xb, yb = -d, y_site + dy
    stow = stow_pose()
    # timing
    t_drive0, t_drive1 = 0.0, 11.0
    t_mv0 = 12.0
    t_mv1 = t_mv0 + 3.2
    t_in1 = t_mv1 + 3.0
    t_act1 = t_in1 + (2.6 if sc["action"] == "twist" else 1.8)
    t_rel1 = t_act1 + 0.9
    t_ret1 = t_rel1 + 2.0
    t_stow1 = t_ret1 + (7.0 if len(opt) == 2 else 4.0)
    t_back0, t_back1 = t_stow1 + 0.3, t_stow1 + 4.3
    duration = t_back1 + 1.7
    start = (xb - 5.2, yb - 3.2, np.deg2rad(28.0))
    drive, _ = base_path(start, (xb, yb, 0.0), t_drive0, t_drive1)
    back, _ = base_path((xb, yb, 0.0), (xb - 1.1, yb - 0.25, np.deg2rad(8.0)), t_back0, t_back1, reverse=True)

    def base(t):
        if t <= t_drive1:
            x, y, yaw, s = drive(t)
            return x, y, yaw, s
        if t < t_back0:
            return xb, yb, 0.0, drive(t_drive1)[3]
        x, y, yaw, s = back(t)
        return x, y, yaw, drive(t_drive1)[3] - s

    arms = [ArmPlan(), ArmPlan()]
    events = []
    used = {arm for arm, _ in opt}
    Mi = payload_frame(key0 := sc["key"], i, j)
    ret_end = {}
    for arm in (0, 1):
        ap = arms[arm]
        if arm not in used:
            ap.add(Segment(0, duration, "hold", qa=stow[arm]))
            ap.grip = [(0, JAW_OPEN)]
            continue
        r = res[arm]
        t = ap.add(Segment(0, t_mv0, "hold", qa=r["carry"]))
        if r.get("transfer") is not None:
            t = ap.add(Segment(t, t_mv1, "samples", samples=r["transfer"]))
        else:
            t = ap.add(Segment(t, t_mv1, "joint", qa=r["carry"], qb=r["pre"]))
        t = ap.add(Segment(t, t_in1, "samples", samples=r["insert"]))
        t = ap.add(Segment(t, t_act1, "samples", samples=r["act"]))
        t = ap.add(Segment(t, t_rel1, "hold", qa=r["act"][-1]))
        # retract straight out along the approach axis, then go to the stow pose
        ret = retract(arm, r["act"][-1], d)
        t = ap.add(Segment(t, t_ret1, "samples", samples=ret))
        ret_end[arm] = ret[-1]
        ap.grip = [(0, JAW_HOLD), (t_act1 + 0.05, JAW_HOLD), (t_rel1 - 0.1, JAW_OPEN), (duration, JAW_OPEN)]
    # stow: collision-checked against the platform and the other arm; two arms go one after the other
    order = sorted(used)
    slots = ([(t_ret1, t_stow1)] if len(order) == 1 else
             [(t_ret1, t_ret1 + 3.5), (t_ret1 + 3.5, t_stow1)])
    parked = park(used, ret_end)
    for k_, arm in enumerate(order):
        ta, tb = slots[k_]
        path, ok = parked[arm]
        if not ok:
            print(f"warning: no collision-free parking path for arm {arm}", flush=True)
        ap = arms[arm]
        if ta > ap.segs[-1].t1:
            ap.add(Segment(ap.segs[-1].t1, ta, "hold", qa=ret_end[arm]))
        ap.add(Segment(ta, tb, "samples", samples=path))
        ap.add(Segment(tb, duration, "hold", qa=stow[arm]))
    key = sc["key"]
    holder = min(used) if len(used) == 1 else 1        # M2: the right arm holds the bottom (fixed) handle
    groups = {m["group"] for m in META["items"][key]["meshes"]}
    if "rotor" in groups:       # quarter-turn panel: panel fixed when seated, the handle turns with A7
        events += [(0.0, "attach", f"{key}:panel", holder), (0.0, "attach", f"{key}:rotor", holder),
                   (t_in1, "fix", f"{key}:panel", holder), (t_rel1 - 0.1, "fix", f"{key}:rotor", holder)]
    else:                       # boxes: docked when seated (push), or after lowering onto the hook (hang)
        t_fix = t_act1 if sc["action"] == "hang" else t_in1
        events += [(0.0, "attach", f"{key}:box", holder), (t_fix, "fix", f"{key}:box", holder)]
    info = META["items"][key]
    steps = info["install"]
    caps = {
        "C19": [(0.0, "Carrying a C19 panel by its rotating handle (cams open)"),
                (t_mv0, "1 · Align with the open voxel face"),
                (t_mv1, "2 · Seat: the four cam pins self-locate in the boss bores (~0 N)"),
                (t_in1, "3 · Twist A7 +90°: the linkage throws the steel dogs behind the bosses"),
                (t_act1, "4 · Release and retract: crank angles show the D415 it is locked"),
                (t_stow1, "Installed. Removal is the same moves reversed")],
        "C24": [(0.0, "Carrying a C24 panel by its rotating handle (cams open)"),
                (t_mv0, "1 · Approach the seam between two voxels"),
                (t_mv1, "2 · Seat: the two pins self-locate in the seam bosses (~0 N)"),
                (t_in1, "3 · Twist A7 +90°: the gears turn both cams; dogs lock behind both bosses"),
                (t_act1, "4 · Release and retract: the panel now also clamps the seam"),
                (t_stow1, "Installed on the seam. Removal: twist back, lift off")],
        "B3": [(0.0, "Carrying a B3 box by its front grasp key"),
               (t_mv0, "1 · Approach the wall along the face normal"),
               (t_mv1, "2 · The four pins self-locate in the boss bores (±3 mm capture)"),
               (t_in1, "3 · Push ~40 N while holding the box's weight: eight dogs click"),
               (t_act1, "4 · Release and retract"),
               (t_stow1, "Installed. Removal: grasp, 1 s pulse through the key, pull off")],
        "B5": [(0.0, "Carrying a B5 box. Its adapter plate is already on this site"),
               (t_mv0, "1 · Approach along the face normal"),
               (t_mv1, "2 · Dowels and spigot engage on the adapter (±0.1 mm)"),
               (t_in1, "3 · Push ~15 N: spigot dogs click behind the coupling ring"),
               (t_act1, "4 · Release and retract"),
               (t_stow1, "Installed. Swap: grasp, 1 s pulse to release, pull off")],
    }.get(key) or generic_captions(steps, [0.0, t_mv0, t_mv1, t_in1, t_act1, t_stow1], L_LABEL, sc)
    Bf = base_T(xb, yb, 0.0)
    Mc = T(np.eye(3), (cdx, 0, 0)) @ Mi
    Mc[2, 3] += sc["carry"][1]
    if sc["action"] == "hang":
        Mc = Mc @ T(np.eye(3), (sc["hang"], 0, 0))
    carry_B = np.linalg.inv(Bf) @ Mc
    site = dict(i=i, j=j, M=Mi, base=(xb, yb), standoff=d, y_offset=dy, carry_dx=cdx, score=score, carry_B=carry_B,
                arms=sorted(used), t=dict(drive=t_drive1, move=t_mv0, insert=t_mv1, act=t_in1, release=t_act1,
                                          retract=t_rel1, stow=t_ret1, back=t_back0))
    inst = []
    for it, ii, jj in installed_for(name, (i, j)):  # noqa: B007
        inst.append((it, ii, jj))
    cam = make_camera(name, site, base, duration)
    return Plan(key, sc["title"], duration, base, arms, events, caps, cam, site, {}, inst,
                notes=dict(steps=steps, tagline=info["tagline"], arms_text=info["arms"]))


# ------------------------------------------------------------------ camera
def make_camera(name, site, base, duration):
    Mi = site["M"]
    S = Mi[:3, 3]
    xb, yb = site["base"]
    tt = site["t"]
    side = -1.0 if yb > S[1] + 1e-6 else 1.0          # look from the side away from the robot's centre
    k, kz = 1.0, 1.0
    if name == "box2":                                 # large box: frame its centre, from further and higher up
        lo, hi = np.array(LI["bbox"][0]), np.array(LI["bbox"][1])
        S = (Mi @ np.append(0.5 * (lo + hi) * np.array([1, 1, 0]), 1.0))[:3]
        size = max(hi[0] - lo[0], hi[1] - lo[1])
        r = max(1.0, size / 0.61)
        k, kz = 1.45 * r ** 0.6, 2.2 * r ** 0.5

    def at(t):
        x, y, yaw, _ = base(t)
        rob = np.array([x, y, 0.75])
        shots = [
            (0.0, np.array([x - 3.6, y - 4.6, 2.3]), rob + [0.6, 0.4, 0.0], 50.0),
            (tt["drive"] - 1.5, np.array([xb - 2.6, yb + side * 3.2, 2.0]), np.array([xb + 0.6, yb, 0.85]), 42.0),
            (tt["move"] + 1.0, S + [-1.05 * k, side * 1.65 * k, 0.55 * kz], S + [-0.30, -side * 0.05, -0.08], 42.0),
            (tt["insert"] + 0.4, S + [-0.80 * k, side * 1.10 * k, 0.32 * kz], S + [-0.12, 0.0, -0.03], 38.0),
            (tt["retract"], S + [-0.95 * k, side * 1.30 * k, 0.40 * kz], S + [-0.12, 0.0, -0.05], 38.0),
            (tt["back"], np.array([xb - 2.7, yb + side * 3.0, 1.9]), np.array([-0.4, 0.0, 0.85]), 45.0),
            (duration, np.array([xb - 4.2, yb + side * 3.7, 2.4]), np.array([-0.3, 0.0, 0.8]), 48.0),
        ]
        for (ta, pa, ga, fa), (tb, pb, gb, fb) in zip(shots, shots[1:]):
            if t <= tb:
                u = smooth((t - ta) / max(tb - ta, 1e-9))
                return pa + (pb - pa) * u, ga + (gb - ga) * u, fa + (fb - fa) * u
        return shots[-1][1], shots[-1][2], shots[-1][3]
    return at
