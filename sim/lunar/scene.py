"""Newton model for one install scenario: robot F + voxel wall + already-installed hardware + the
payload (kinematic bodies that ride on the simulated gripper until they are fastened)."""
from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np
import warp as wp

import newton

from . import plan as PL
from . import robot as RB
from .paths import ASSETS

META = json.loads((ASSETS / "meta.json").read_text())
VOXEL_RGB = (0.74, 0.72, 0.66)          # PLA voxel frames (natural)


def _cfg():
    return newton.ModelBuilder.ShapeConfig(has_shape_collision=False, has_particle_collision=False, density=0.0)


_MESH = {}


def mesh(fn):
    if fn not in _MESH:
        d = np.load(ASSETS / fn)
        _MESH[fn] = newton.Mesh(d["V"], d["F"].ravel(), compute_inertia=False, is_solid=False)
    return _MESH[fn]


def tf(M):
    return wp.transform(wp.vec3(*M[:3, 3]), RB.quat_from_R(M[:3, :3]))


def add_item_shapes(b, body, key, groups, M_local, rotor_M=None):
    """Add an item's meshes (face frame) to `body` with pose M_local (body frame); rotor group gets rotor_M."""
    for m in META["items"][key]["meshes"]:
        if m["group"] not in groups:
            continue
        Mg = M_local @ rotor_M if (m["group"] == "rotor" and rotor_M is not None) else M_local
        b.add_shape_mesh(body, xform=tf(Mg), mesh=mesh(m["file"]), cfg=_cfg(), color=tuple(m["color"]),
                         label=f"{key}:{m['group']}")


@dataclass
class Scene:
    model: object
    H: object
    payload: dict = field(default_factory=dict)       # body key -> body index
    payload_q: dict = field(default_factory=dict)     # body key -> joint_q start
    design: object = None


def build(plan) -> Scene:
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -1.62))
    newton.solvers.SolverMuJoCo.register_custom_attributes(b)
    H, d, mounts = RB.build_robot(b)
    # payload bodies (kinematic roots)
    payload, joints = {}, {}
    key = plan.key
    have = {m["group"] for m in META["items"][key]["meshes"]}
    if plan.notes.get("bodies"):                 # R-series: one kinematic body per moving group
        groups = [(f"{key}:{g}", [g]) for g in plan.notes["bodies"]]
    else:
        groups = ([(f"{key}:panel", ["panel"]), (f"{key}:rotor", ["rotor"])] if "rotor" in have
                  else [(f"{key}:box", ["box"])])
    if "adapter" in have:       # an adapter plate installed earlier on the target site (B5-type boxes)
        add_item_shapes(b, -1, key, ["adapter"], PL.payload_frame(key, plan.site["i"], plan.site["j"]))
    for bk, grp in groups:
        body = b.add_link(xform=wp.transform_identity(), mass=0.5, label=bk, is_kinematic=True)
        j = b.add_joint_free(body, label=bk + "/free")
        b.add_articulation([j], label=bk)
        add_item_shapes(b, body, key, grp, np.eye(4))
        payload[bk] = body
        joints[bk] = j
    # showcase: panels stacked in the side containers (static on the base) and kinematic extra bodies (lids)
    for it, M in plan.notes.get("stack", []):
        grp = sorted({m["group"] for m in META["items"][it]["meshes"]})
        add_item_shapes(b, H.base, it, grp, M)
    for bk, boxes in plan.notes.get("extra_bodies", {}).items():
        body = b.add_link(xform=wp.transform_identity(), mass=0.5, label=bk, is_kinematic=True)
        j = b.add_joint_free(body, label=bk + "/free")
        b.add_articulation([j], label=bk)
        for c, h, col in boxes:
            b.add_shape_box(body, xform=wp.transform(wp.vec3(*c), wp.quat_identity()), hx=h[0], hy=h[1], hz=h[2],
                            cfg=_cfg(), color=col, label=bk)
        payload[bk] = body
        joints[bk] = j
    # voxel wall (static, visual only) + footing
    vm = mesh(META["voxel"]["file"])
    for i in range(PL.ROWS):
        for j in PL.COLS:
            for k in range(PL.LAYERS):
                b.add_shape_mesh(-1, xform=tf(PL.site_frame(i, j, k)), mesh=vm, cfg=_cfg(), color=VOXEL_RGB,
                                 label="voxel")
    span = len(PL.COLS) * PL.P
    b.add_shape_box(-1, xform=wp.transform((PL.LAYERS * PL.P / 2, 0.0, 0.014), wp.quat_identity()),
                    hx=PL.LAYERS * PL.P / 2 + 0.06, hy=span / 2 + 0.06, hz=0.014, cfg=_cfg(),
                    color=(0.42, 0.42, 0.40), label="footing")
    # hardware already installed on the wall
    for it, i, j in plan.installed:            # locked state: rotating handles turned 90 degrees
        M = PL.payload_frame(it, i, j)
        grp = sorted({m["group"] for m in META["items"][it]["meshes"]})
        add_item_shapes(b, -1, it, grp, M, rotor_M=PL.T(PL.Rz(np.deg2rad(90.0))))
    RB.set_gains(b)
    model = b.finalize()
    RB.index_joints(model, H)
    qs = model.joint_q_start.numpy()
    labels = list(model.joint_label)
    pq = {bk: int(qs[labels.index(bk + "/free")]) for bk in payload}
    return Scene(model, H, payload, pq, d)
