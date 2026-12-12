import numpy as np
from lunar import plan as PL
PL.NPSI = 36
for name, d, dy in (("box1", 1.40, -0.1), ("box1", 1.30, 0.0), ("box2", 1.40, 0.0)):
    sc = PL.SCEN[name]; i, j = sc["site"]; Mi = PL.site_frame(i, j); Bw = PL.base_T(-d, j * PL.P + dy, 0.0)
    kps = PL.keyposes(sc, Mi, Bw, sc["carry"][0], sc["carry"][1])
    for gi, kp in enumerate(kps):
        for arm in (0, 1):
            msg = []
            for k in ("carry", "pre", "seat", "act"):
                Q, w, _ = PL.ik(arm, *kp[k], None, d if k != "carry" else d - 0.15)
                Qa, _, _ = PL.ik(arm, *kp[k], None, None)
                msg.append(f"{k}:{len(Q)}/{len(Qa)}")
            print(name, d, dy, "grasp", gi, "arm", arm, " ".join(msg), "p_seat", np.round(kp["seat"][0], 3))
