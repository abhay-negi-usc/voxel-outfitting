"""Mobile manipulator in Newton (layout from assets/platform.json, default F): Super Mega Bot base (kinematic root), deck, 2 Sunrise
cabinets, marine battery, inverter, compute, 2 OAK-D, 2 x KUKA LBR iiwa 14 (MuJoCo Menagerie model)
with Robotiq 2F-85 (Menagerie) and wrist D415, front-facing mounts (A1 horizontal, toe-in 10 deg).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np
import warp as wp

import newton

from .paths import ASSETS, MEN, layout as L

F_PARAMS = dict(x_m=0.35, y_m=0.30, h_p=0.30, alpha=90.0, beta=-10.0)    # option F (out/platform/options.pkl)
CALIB = json.loads((ASSETS / "calib.json").read_text())
SIGNS = np.array(CALIB["signs"])
R_OFF = np.array(CALIB["R_off"])
GRIP_JOINTS = ("driver", "spring_link", "follower")
# Custom peg-lock fingertips from the hardware study (22 wide x 20 long x 8 thick, two Ø4 pegs; the pegs are
# below video resolution and are not modelled here) replace the standard pads:
# tip end aligned with the pad tip (pad frame z = 37.5 mm), grip point 6 mm above the tip end.
FT_SIZE = (0.022, 0.008, 0.020)
FT_CENTRE = (0.0, -0.0026, 0.0375 - 0.010)
FT_GRIP_SHIFT = (0.0375 - 0.006) - 0.0185           # grip point vs the standard pad centre, along the tool axis
WHEELS = [(sx, sy) for sx in (1, -1) for sy in (1, -1)]
NO_COLLIDE = None


def rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255 for i in (0, 2, 4))


def quat_from_R(R):
    """3x3 rotation -> warp quaternion (x, y, z, w)."""
    m = np.asarray(R, float)
    t = np.trace(m)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return wp.quat(*(q / np.linalg.norm(q)))


def z_to(axis):
    """Rotation taking +Z onto `axis` (for cylinders)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    x = np.cross(a, [0, 0, 1.0]) if abs(a[2]) < 0.95 else np.cross(a, [1.0, 0, 0])
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(a, x), a], 1)


SPEC_FILE = ASSETS / "platform.json"          # the chosen platform layout (written by lunar.conops)
DEFAULT_SPEC = dict(family="deck", key="F", name="Front-facing deck pair (layout F)", params=F_PARAMS)


def load_spec():
    """platform.json, or the file named by $LUNAR_SPEC (comparison runs)."""
    import os
    f = os.environ.get("LUNAR_SPEC")
    if f:
        return json.loads(open(f).read())
    return json.loads(SPEC_FILE.read_text()) if SPEC_FILE.exists() else DEFAULT_SPEC


BIN_X = (0.425, 0.625)            # ballast bins outboard of the chassis ends, below the deck lip
BIN_Y, BIN_Z = 0.32, (0.06, 0.40)


# Panel containers (showcase only, CONTAINERS = True): one lidded bin hung on each side of the deck, beside the
# wheels, where each arm can pick top-down (lunar.showcase reachability map: x -0.15..0.15, |y| 0.45..0.85 m,
# grip height 0.6..0.9 m). Panels lie face up in a sprung stack; the top panel's skin is flush with the rim.
import os as _os
CONTAINERS = _os.environ.get("LUNAR_CONTAINERS") == "1"     # other scenarios: containers with their lids shut
STATIC_LIDS = True                                           # lunar.showcase animates the lids instead
CONT = dict(cx=0.0, cy=0.645, inner=0.330, wall=0.008, z_top=0.700, pitch=0.095, n=4, rim_drop=0.030)


def container_parts():
    c = CONT
    h, w = c["inner"] / 2, c["wall"]
    rim = c["z_top"] - c["rim_drop"]
    z0 = c["z_top"] - (c["n"] - 1) * c["pitch"] - 0.060
    col, br = "#5f7182", "#a3aab0"
    out = []
    for nm, s in (("left", 1.0), ("right", -1.0)):
        cy = s * c["cy"]
        X0, X1 = c["cx"] - h - w, c["cx"] + h + w
        Y0, Y1 = sorted((cy - s * (h + w), cy + s * (h + w)))
        out.append(L.box(f"container {nm} floor", (X0, Y0, z0 - 0.012), (X1, Y1, z0), col, group="container"))
        out.append(L.box(f"container {nm} wall x-", (X0, Y0, z0), (X0 + w, Y1, rim), col, group="container"))
        out.append(L.box(f"container {nm} wall x+", (X1 - w, Y0, z0), (X1, Y1, rim), col, group="container"))
        out.append(L.box(f"container {nm} wall y-", (X0, Y0, z0), (X1, Y0 + w, rim), col, group="container"))
        out.append(L.box(f"container {nm} wall y+", (X0, Y1 - w, z0), (X1, Y1, rim), col, group="container"))
        yi = cy - s * (h + w)                                   # inner wall (deck side)
        for bx in (-0.11, 0.11):                                # T-slot brackets: deck edge -> inner wall
            ya, yb = sorted((s * 0.36, yi))
            out.append(L.box(f"container {nm} bracket", (bx - 0.0225, ya, 0.395), (bx + 0.0225, yb, 0.44), br,
                             group="container"))
            out.append(L.box(f"container {nm} strut", (bx - 0.0225, yi - s * 0.045 if s > 0 else yi, z0 - 0.012),
                             (bx + 0.0225, yi if s > 0 else yi + 0.045, 0.44), br, group="container"))
        if STATIC_LIDS:                                         # shut lid: a shallow cover over the rim
            Hs = 0.055 + c["rim_drop"]
            out.append(L.box(f"container {nm} lid", (X0, Y0, rim), (X1, Y1, rim + Hs + 0.01), "#5e7080",
                             group="container"))
    return out


def design(spec=None):
    """Platform layout + front/rear ballast bins (regolith or steel plate; masses from spec['ballast'])."""
    spec = spec or load_spec()
    params = dict(spec["params"])
    tslot = spec.get("frame") == "tslot"
    if tslot:
        from . import tslot as TS
        params["h_p"] = max(params["h_p"], TS.min_height(params["alpha"], params["beta"], params["x_m"], params["y_m"]))
    d = L.make(spec["family"], spec.get("key", "X"), name=spec.get("name"), **params)
    d.frame_clash = TS.build(d, dict(spec, params=params)) if tslot else []
    if spec.get("bins", True):
        bal = spec.get("ballast", {})
        for nm, sx in (("front", 1.0), ("rear", -1.0)):
            x0, x1 = sorted((sx * BIN_X[0], sx * BIN_X[1]))
            d.parts.append(L.box(f"ballast bin {nm}", (x0, -BIN_Y, BIN_Z[0]), (x1, BIN_Y, BIN_Z[1]), "#7d7466",
                                 mass=float(bal.get(nm, 0.0)), group="ballast"))
        for p in d.parts:                 # OAK-Ds move onto the bins' outer top edge (clear view)
            if p.name.startswith("OAK-D"):
                sx = 1.0 if "front" in p.name else -1.0
                p.c = np.array([sx * (BIN_X[1] + 0.012), 0.0, BIN_Z[1] + 0.03])
    if CONTAINERS:
        d.parts += container_parts()
    return d


def mount_frames(d):
    """Arm mounts with local Z = A1 axis and the iiwa connector (local -X) facing the structure: local X =
    world up projected (forward for a near-vertical axis)."""
    out = []
    for R, t in d.mounts:
        z = R[:, 2] / np.linalg.norm(R[:, 2])
        ref = np.array([0, 0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0, 0])
        x = ref - (ref @ z) * z
        x /= np.linalg.norm(x)
        out.append((np.stack([x, np.cross(z, x), z], 1), np.asarray(t, float)))
    return out


@dataclass
class Handles:
    base: int = -1
    base_q: int = 0
    arm_q: list = field(default_factory=list)        # per arm: 7 coord indices
    grip_q: list = field(default_factory=list)       # per arm: {joint: [right idx, left idx]}
    wheel_q: list = field(default_factory=list)
    link7: list = field(default_factory=list)
    bodies: dict = field(default_factory=dict)
    arm_bodies: list = field(default_factory=list)   # per arm: body indices of the iiwa links (base..link7)


def _cfg():
    return newton.ModelBuilder.ShapeConfig(has_shape_collision=False, has_particle_collision=False, density=0.0)


def add_platform_shapes(b, base, d):
    cfg = _cfg()
    for p in d.parts:
        if p.group in ("hidden", "armbase") or p.name in ("tyre", "rim"):
            continue
        col = rgb(p.color)
        if p.kind == "box":
            b.add_shape_box(base, xform=wp.transform(wp.vec3(*p.c), quat_from_R(p.R)), hx=float(p.h[0]),
                            hy=float(p.h[1]), hz=float(p.h[2]), cfg=cfg, color=col, label=p.name)
            prof = getattr(p, "profile", None) or ""
            if prof.startswith("45x"):             # T-slot grooves: dark strip down the middle of each slot
                for ax in (0, 1):
                    n_sl = 2 if p.h[1 - ax] > 0.03 else 1
                    for sgn in (-1, 1):
                        for k in range(n_sl):
                            off = np.zeros(3)
                            off[ax] = sgn * (p.h[ax] + 0.0005)
                            if n_sl == 2:
                                off[1 - ax] = (k - 0.5) * p.h[1 - ax]
                            hs = [0.0, 0.0, float(p.h[2]) - 0.002]
                            hs[ax], hs[1 - ax] = 0.0008, 0.0055
                            b.add_shape_box(base, xform=wp.transform(wp.vec3(*(p.c + p.R @ off)), quat_from_R(p.R)),
                                            hx=hs[0], hy=hs[1], hz=hs[2], cfg=cfg, color=rgb("#4a5157"),
                                            label="T-slot")
        else:
            ax = p.p1 - p.p0
            b.add_shape_cylinder(base, xform=wp.transform(wp.vec3(*(0.5 * (p.p0 + p.p1))), quat_from_R(z_to(ax))),
                                 radius=float(p.r), half_height=float(np.linalg.norm(ax) / 2), cfg=cfg, color=col,
                                 label=p.name)
    # a few readable details: E-stop mushroom, cable loom, cabinet handles, lift eyes
    b.add_shape_cylinder(base, xform=wp.transform((-0.36, 0.0, 0.95), wp.quat_identity()), radius=0.03,
                         half_height=0.015, cfg=cfg, color=rgb("#e3120b"), label="E-stop")
    b.add_shape_box(base, xform=wp.transform((-0.36, 0.0, 0.92), wp.quat_identity()), hx=0.035, hy=0.035, hz=0.012,
                    cfg=cfg, color=rgb("#f2c200"), label="E-stop base")
    for s in (1, -1):
        b.add_shape_capsule(base, xform=wp.transform((0.18, s * 0.30, 0.47), quat_from_R(z_to((1, 0, 0)))),
                            radius=0.018, half_height=0.16, cfg=cfg, color=rgb("#222428"), label="cable loom")
        b.add_shape_box(base, xform=wp.transform((-0.43, s * 0.17, 0.55), wp.quat_identity()), hx=0.012, hy=0.012,
                        hz=0.06, cfg=cfg, color=rgb("#9aa0a6"), label="cabinet handle")
    # lunar dust skirt / bumpers on the chassis ends
    for s in (1, -1):
        b.add_shape_box(base, xform=wp.transform((s * 0.43, 0.0, 0.22), wp.quat_identity()), hx=0.02, hy=0.24,
                        hz=0.05, cfg=cfg, color=rgb("#1d1f22"), label="bumper")


def add_wheel(b, base, sx, sy):
    c = np.array([sx * L.SUPPORT_X, sy * L.SUPPORT_Y, L.TYRE_R])
    w = b.add_link(xform=wp.transform(wp.vec3(*c), wp.quat_identity()), mass=6.0, label=f"robot/wheel_{sx}_{sy}")
    j = b.add_joint_revolute(base, w, parent_xform=wp.transform(wp.vec3(*c), wp.quat_identity()),
                             child_xform=wp.transform_identity(), axis=(0.0, 1.0, 0.0), target_ke=400.0,
                             target_kd=20.0, label=f"robot/wheel_joint_{sx}_{sy}")
    cfg = _cfg()
    qy = quat_from_R(z_to((0, 1, 0)))
    b.add_shape_cylinder(w, xform=wp.transform((0, 0, 0), qy), radius=L.TYRE_R - 0.012, half_height=L.TYRE_W / 2,
                         cfg=cfg, color=rgb("#161616"), label="tyre")
    b.add_shape_cylinder(w, xform=wp.transform((0, sy * 0.01, 0), qy), radius=0.10, half_height=L.TYRE_W / 2 + 0.004,
                         cfg=cfg, color=rgb("#8a8f94"), label="rim")
    for k in range(18):                          # bar lugs: make the spin visible
        a = 2 * np.pi * k / 18
        R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
        p = R @ np.array([0, 0, L.TYRE_R - 0.012])
        b.add_shape_box(w, xform=wp.transform(wp.vec3(*p), quat_from_R(R)), hx=0.018, hy=L.TYRE_W / 2 - 0.01,
                        hz=0.013, cfg=cfg, color=rgb("#202020"), label="lug")
    return j


def build_robot(b: newton.ModelBuilder, d=None):
    d = d or design()
    mounts = mount_frames(d)
    H = Handles()
    base = b.add_link(xform=wp.transform_identity(), mass=280.0, label="robot/base", is_kinematic=True)
    jb = b.add_joint_free(base, label="robot/base_free")
    add_platform_shapes(b, base, d)
    jw = [add_wheel(b, base, sx, sy) for sx, sy in WHEELS]
    b.add_articulation([jb] + jw, label="robot")
    H.base = base
    for i, (R, t) in enumerate(mounts):
        n0 = b.body_count
        b.add_mjcf(str(ASSETS / "iiwa14_noact.xml"), xform=wp.transform(wp.vec3(*t), quat_from_R(R)),
                   parent_body=base, floating=False, enable_self_collisions=False)
        l7 = [k for k in range(n0, b.body_count) if b.body_label[k].endswith("link7")][0]
        H.arm_bodies.append(list(range(n0, l7 + 1)))
        b.add_mjcf(str(ASSETS / "robotiq_2f85_open.xml"), xform=wp.transform((0, 0, 0.045), wp.quat_identity()),
                   parent_body=l7, floating=False, enable_self_collisions=False)
        for k in range(n0, b.body_count):                 # custom peg-lock fingertips on both pads
            if b.body_label[k].endswith(("right_pad", "left_pad")):
                b.add_shape_box(k, xform=wp.transform(FT_CENTRE, wp.quat_identity()), hx=FT_SIZE[0] / 2,
                                hy=FT_SIZE[1] / 2 + 0.0005, hz=FT_SIZE[2] / 2, cfg=_cfg(), color=rgb("#8d949b"),
                                label="peg-lock fingertip")
        cfg = _cfg()          # wrist D415 + bracket on the flange (camera looks along the tool)
        b.add_shape_box(l7, xform=wp.transform((0.0, -0.075, 0.075), wp.quat_identity()), hx=0.0495, hy=0.0115,
                        hz=0.010, cfg=cfg, color=rgb("#6d6f73"), label="D415")
        b.add_shape_box(l7, xform=wp.transform((0.0, -0.058, 0.06), wp.quat_identity()), hx=0.015, hy=0.012,
                        hz=0.03, cfg=cfg, color=rgb("#3b3d42"), label="D415 bracket")
        H.link7.append(l7)
    return H, d, mounts


def index_joints(model, H: Handles):
    """Fill coordinate indices (joint_q / joint_target_q) for arms, grippers, wheels and the base."""
    labels = list(model.joint_label)
    qs = model.joint_q_start.numpy()
    H.base_q = int(qs[labels.index("robot/base_free")])
    H.wheel_q = [int(qs[labels.index(f"robot/wheel_joint_{sx}_{sy}")]) for sx, sy in WHEELS]
    arms = [i for i, l in enumerate(labels) if l.endswith("/joint1")]
    H.arm_q = []
    H.grip_q = []
    for a, j1 in enumerate(arms):
        H.arm_q.append([int(qs[j1 + k]) for k in range(7)])
        g = {}
        # gripper joints follow the arm's joints in the label list until the next arm
        nxt = arms[a + 1] if a + 1 < len(arms) else len(labels)
        for nm in GRIP_JOINTS:
            g[nm] = [int(qs[k]) for k in range(j1, nxt) for side in ("right", "left")
                     if labels[k].endswith(f"/{side}_{nm}_joint")]
        H.grip_q.append(g)
    return H


def set_gains(b: newton.ModelBuilder):
    """PD position control for every 1-dof joint: stiff iiwa (lunar g), soft gripper linkage."""
    for j, lab in enumerate(b.joint_label):
        d0 = b.joint_qd_start[j]
        n = (b.joint_qd_start[j + 1] if j + 1 < len(b.joint_qd_start) else b.joint_dof_count) - d0
        if n != 1:
            continue
        name = lab.split("/")[-1]
        if name in ("joint1", "joint2", "joint3", "joint4"):
            ke, kd = 9000.0, 450.0
        elif name.startswith("joint"):
            ke, kd = 3000.0, 120.0
        elif "wheel" in lab:
            ke, kd = 400.0, 20.0
        else:
            ke, kd = 40.0, 0.6
        b.joint_target_ke[d0] = ke
        b.joint_target_kd[d0] = kd
        b.joint_target_mode[d0] = int(newton.JointTargetMode.POSITION)


def driver_for_jaw(jaw):
    t = np.array([r[0] for r in CALIB["jaw_table"]])
    j = np.array([r[1] for r in CALIB["jaw_table"]])
    return float(np.interp(-jaw, -j, t))


def tcp_offset(jaw):
    """link7 origin -> pad centre along the tool axis, for this jaw opening."""
    t = np.array([r[1] for r in CALIB["jaw_table"]])
    z = np.array([r[2][2] for r in CALIB["jaw_table"]])
    return float(np.interp(-jaw, -t, z))
