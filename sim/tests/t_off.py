import numpy as np
from lunar import plan as PL, robot as RB
from mobile_platform import kin
p = PL.build_plan("panel")
a = p.site["arms"][0]
R_m, t_m = PL.MOUNTS[a]
def X7(q):
    k = kin.fk(q)
    R = R_m @ k["R7"] @ RB.R_OFF
    W = k["W"] @ R_m.T + t_m
    return PL.T(R, W + 0.081 * (R_m @ k["a"]))
xb, yb = p.site["base"]; Bf = PL.base_T(xb, yb, 0.0)
Mi_B = np.linalg.inv(Bf) @ p.site["M"]
tt = p.site["t"]
q_c = p.arms[a].q(0.0); q_s = p.arms[a].q(tt["act"] - 0.01)
oc = np.linalg.inv(X7(q_c)) @ p.site["carry_B"]
os_ = np.linalg.inv(X7(q_s)) @ Mi_B
print("offset carry p", np.round(oc[:3, 3] * 1000, 1), "seat p", np.round(os_[:3, 3] * 1000, 1))
print("rot diff deg", np.degrees(np.arccos(np.clip((np.trace(oc[:3, :3].T @ os_[:3, :3]) - 1) / 2, -1, 1))))
# check the tool pose the IK reached at seat vs the requested one
k = kin.fk(q_s); T_B = k["T"] @ R_m.T + t_m
g = np.array(PL.META["items"]["C19"]["grasp"][0])
print("TCP at seat (base)", np.round(T_B, 4), "requested", np.round((Mi_B[:3, :3] @ g + Mi_B[:3, 3]), 4))
k = kin.fk(q_c); T_B = k["T"] @ R_m.T + t_m
print("TCP at carry (base)", np.round(T_B, 4), "requested", np.round((p.site["carry_B"][:3, :3] @ g + p.site["carry_B"][:3, 3]), 4))
