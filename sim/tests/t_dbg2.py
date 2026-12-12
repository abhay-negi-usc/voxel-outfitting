import numpy as np
from lunar import plan as PL
PL.NPSI = 36
name = "box2"; sc = PL.SCEN[name]; i, j = sc["site"]; Mi = PL.site_frame(i, j)
for d, dy in ((1.5, -0.4), (1.5, 0.0), (1.4, 0.0), (1.6, 0.3)):
    Bw = PL.base_T(-d, j * PL.P + dy, 0.0)
    kps = PL.keyposes(sc, Mi, Bw, sc["carry"][0], sc["carry"][1])
    for opt in (((1, kps[0]), (0, kps[1])), ((0, kps[0]), (1, kps[1]))):
        res = {}
        for arm, kp in opt:
            q_seat, w = PL.best_seed(arm, *kp["seat"], d)
            if q_seat is None: print(d, dy, "arm", arm, "no seat"); break
            ins = PL.cartesian(arm, PL.interp_tool(kp["seat"], kp["pre"], 13), q_seat, d)
            act = PL.cartesian(arm, PL.interp_tool(kp["seat"], kp["act"], 13), q_seat, d)
            Qc, wc, _ = PL.ik(arm, *kp["carry"], None, d - 0.15)
            print(d, dy, "arm", arm, "seat w %.2f" % w, "ins", ins is not None, "act", act is not None, "carry", len(Qc))
            if ins is None or act is None or not len(Qc): break
            res[arm] = dict(seat=q_seat, pre=ins[-1], carry=Qc[PL.pick_closest(Qc, ins[-1], wc)])
        if len(res) == 2:
            print("   clash", {k: bool(PL.arms_clash(res[0][k], res[1][k])[0]) for k in ("seat", "pre", "carry")})
