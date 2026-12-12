import numpy as np, warp as wp, newton
from lunar.paths import MEN
b = newton.ModelBuilder(gravity=(0.0, 0.0, -1.62))
newton.solvers.SolverMuJoCo.register_custom_attributes(b)
base = b.add_link(xform=wp.transform((0, 0, 0.3), wp.quat_identity()), mass=200.0, label="base", is_kinematic=True)
j = b.add_joint_free(base, label="base_free")
b.add_shape_box(base, hx=0.4, hy=0.4, hz=0.1)
b.add_articulation([j], label="robot")
b.add_mjcf(f"{MEN}/kuka_iiwa_14/iiwa14.xml", xform=wp.transform((0.0, 0, 0.1), wp.quat_identity()), parent_body=base, floating=False)
pl = b.add_link(xform=wp.transform((1, 0, 0.5), wp.quat_identity()), mass=1.0, label="payload", is_kinematic=True)
jp = b.add_joint_free(pl, label="payload_free"); b.add_shape_box(pl, hx=0.1, hy=0.1, hz=0.1); b.add_articulation([jp], label="payload")
for i in range(7, 14):
    b.joint_target_ke[i] = 2000.0; b.joint_target_kd[i] = 200.0
m = b.finalize()
print("free joints q start", m.joint_q_start.numpy()[:3], "dof", m.joint_dof_count, "coords", m.joint_coord_count)
s0, s1, c = m.state(), m.state(), m.control()
newton.eval_fk(m, m.joint_q, m.joint_qd, s0)
solver = newton.solvers.SolverMuJoCo(m, disable_contacts=True)
qs = m.joint_q_start.numpy(); pj = list(m.joint_label).index("payload_free"); print("payload q start", qs[pj])
import time; t=time.time()
for k in range(600):
    x = 0.002 * k
    q = s0.joint_q.numpy(); q[0] = x; q[qs[pj]+0] = 1 + x; q[qs[pj]+2] = 0.5 + 0.001*k
    s0.joint_q.assign(q)
    qd = s0.joint_qd.numpy(); qd[0] = 1.2; s0.joint_qd.assign(qd)
    solver.step(s0, s1, c, None, 1/600); s0, s1 = s1, s0
wp.synchronize(); print("time", time.time()-t)
bq = s0.body_q.numpy(); print("base", bq[0][:3], "link7", bq[8][:3], "payload", bq[-1][:3])
print("arm q", np.round(s0.joint_q.numpy()[7:14],3))
