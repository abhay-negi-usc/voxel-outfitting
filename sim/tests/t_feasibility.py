"""Feasibility: kinematic base + 2 iiwa14 (Menagerie MJCF) + 2F-85, SolverMuJoCo, headless ViewerGL frame."""
import sys
import time

import numpy as np
import warp as wp

import newton
import newton.viewer

MEN = "/home/rp/abhay_ws/voxel-outfitting/sim/third_party/menagerie"
OUT = "/tmp/claude-1000/s/112876316298/scratchpad/"

b = newton.ModelBuilder(gravity=(0.0, 0.0, -1.62))
newton.solvers.SolverMuJoCo.register_custom_attributes(b)
base = b.add_link(xform=wp.transform((0, 0, 0.3), wp.quat_identity()), mass=200.0, label="base", is_kinematic=True)
j = b.add_joint_free(base, label="base_free")
b.add_shape_box(base, hx=0.42, hy=0.42, hz=0.1, cfg=newton.ModelBuilder.ShapeConfig(has_shape_collision=False))
b.add_articulation([j], label="robot") if hasattr(b, "add_articulation") else None
n0 = b.body_count
for s, y in ((1, 0.3), (-1, -0.3)):
    q = wp.quat_from_axis_angle(wp.vec3(0, 1, 0), np.pi / 2)
    b.add_mjcf(f"{MEN}/kuka_iiwa_14/iiwa14.xml", xform=wp.transform((0.35, y, 0.44), q), parent_body=base,
               floating=False, enable_self_collisions=False)
print("bodies after iiwa", b.body_count, [b.body_label[i] for i in range(n0, b.body_count)][:10])
link7 = [i for i in range(b.body_count) if b.body_label[i].endswith("link7")]
print("link7", link7)
try:
    b.add_mjcf(f"{MEN}/robotiq_2f85/2f85.xml", xform=wp.transform((0, 0, 0.045), wp.quat_identity()),
               parent_body=link7[0], floating=False, enable_self_collisions=False)
    print("2f85 ok, bodies", b.body_count)
except Exception as ex:
    print("2f85 FAILED", repr(ex)[:300])
print("joint labels", b.joint_label[:40])
print("dof", b.joint_dof_count, "coords", b.joint_coord_count)
model = b.finalize()
print("model ok", model.body_count, model.joint_count, model.joint_dof_count)
state0, state1, control = model.state(), model.state(), model.control()
newton.eval_fk(model, model.joint_q, model.joint_qd, state0)
solver = newton.solvers.SolverMuJoCo(model, disable_contacts=True)
t = time.time()
for i in range(200):
    state0.clear_forces()
    solver.step(state0, state1, control, None, 1.0 / 600)
    state0, state1 = state1, state0
wp.synchronize()
print("200 steps", time.time() - t, "s; q finite", np.isfinite(state0.joint_q.numpy()).all())
viewer = newton.viewer.ViewerGL(width=1280, height=720, headless=True)
viewer.set_model(model)
r = viewer.renderer
r.sky_upper = (0.0, 0.0, 0.0)
r.sky_lower = (0.02, 0.02, 0.02)
viewer.set_camera(wp.vec3(3.0, -2.5, 1.6), pitch=-15, yaw=140)
viewer.begin_frame(0.0)
viewer.log_state(state0)
viewer.end_frame()
img = viewer.get_frame().numpy()
from PIL import Image
Image.fromarray(img).save(OUT + "feas.png")
print("frame", img.shape, img.mean())
