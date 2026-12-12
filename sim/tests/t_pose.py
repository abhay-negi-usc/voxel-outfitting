import numpy as np, sys
from lunar import run as RN, plan as PL, robot as RB
from mobile_platform import kin
name = sys.argv[1] if len(sys.argv) > 1 else "panel"
r = RN.Runner(name, 320, 180)
tt = r.plan.site["t"]
Mi = r.plan.site["M"]
for f in range(int((tt["release"] + 1.2) * RN.FPS)):
    t = r.step_frame(f)
    if abs(t - (tt["act"] - 0.05)) < 0.5 / RN.FPS or abs(t - (tt["release"] + 1.0)) < 0.5 / RN.FPS:
        bq = r.s0.body_q.numpy()
        poses = r._payload_poses(bq)
        for bk, M in poses.items():
            dp = M[:3, 3] - Mi[:3, 3]
            dR = Mi[:3, :3].T @ M[:3, :3]
            ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
            print(f"t={t:.2f} {bk}: pos err {np.round(dp * 1000, 1)} mm, rot err {ang:.1f} deg, z-axis {np.round(M[:3, 2], 3)}")
        # planned vs actual link7 for the working arm
        a = r.plan.site["arms"][0]
        q_plan = r.plan.arms[a].q(t)
        q_act = np.array([r.s0.joint_q.numpy()[i] for i in r.H.arm_q[a]]) * RB.SIGNS
        print("   joint tracking err (deg)", np.round(np.degrees(q_act - q_plan), 2))
