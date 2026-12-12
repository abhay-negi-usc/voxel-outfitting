"""Slip analysis of grasp/wrench.py results (load-unload cycles of rising amplitude).

For each world and each cycle k (corner force amplitude A_k): the peak rotation of the part under load and
the RESIDUAL rotation / grip-point shift / jaw opening after the load is removed. Contact compliance
recovers; slip does not. The part is held steady by the fingertips in between, so:
  slip   = first cycle whose residual rotation > RES_ROT (beyond the clearance play: rev B cheek play
           ~1.9 deg in twist, rev C peg clearance ~1.3 deg) or residual shift > RES_SHIFT or jaw open > RES_OPEN;
  lost   = part turned > LOST_DEG out of the grip, or fingertips closed past the key face (> 3 mm).
Usage: python -m grasp.analyze results/*.npz [--json out.json]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

RES_ROT, RES_SHIFT, RES_OPEN, LOST_DEG = 2.5, 1.0, 1.0, 20.0


def qrot(q, v):
    u, w = q[..., :3], q[..., 3]
    t = 2 * np.cross(u, v)
    return v + w[..., None] * t + np.cross(u, t)


def ang(q0, q1):
    d = np.abs(np.sum(q0 * q1, -1)).clip(0, 1)
    return np.degrees(2 * np.arccos(d))


def analyse(path: Path) -> list[dict]:
    z = np.load(path, allow_pickle=True)
    hq, hj, meta = z["hq"], z["hj"], json.loads(str(z["meta"]))
    dtf, t0 = float(z["dt_frame"]), float(z["t0"])
    fstep, ncyc, tc = float(z["fstep"]), int(z["ncyc"]), float(z["tcyc"])
    i0 = int(round(t0 / dtf)) - 1
    peak = [int(round((t0 + (k + 0.5) * tc) / dtf)) for k in range(ncyc)]      # mid-hold
    rest = [min(int(round((t0 + (k + 0.98) * tc) / dtf)), hq.shape[0] - 1) for k in range(ncyc)]
    out = []
    for w, m in enumerate(meta):
        q, p = hq[:, w, 3:7], hq[:, w, :3]
        rot = ang(q[i0], q)
        g = -np.array(m["com"])
        gp = p + qrot(q, np.broadcast_to(g, p.shape))
        jq = hj[:, w, :]
        n = jq.shape[1] // 2
        jaw = np.array([jq[:, 2 * a] + jq[:, 2 * a + 1] for a in range(n)])        # opening of each gripper
        open_ = np.max(jaw - jaw[:, i0:i0 + 1], 0) * 1e3
        mid_x = (jq[:, 0] - jq[:, 1]) / 2
        rel = gp - gp[i0]
        rel[:, 0] -= mid_x - mid_x[i0]
        shift = np.linalg.norm(rel, axis=1) * 1e3
        valid = bool(np.isfinite(rot).all() and np.isfinite(shift).all())
        cyc = []
        k_slip = k_lost = None
        for k in range(ncyc):
            a = fstep * (k + 1)
            seg = slice(i0, rest[k] + 1)
            lost = (np.nanmax(rot[seg]) > LOST_DEG) or (np.nanmin(jaw[:, seg] - jaw[:, i0:i0 + 1]) * 1e3 < -3.0)
            res = dict(F=a, peak_rot=float(rot[peak[k]]), res_rot=float(rot[rest[k]]), res_shift=float(shift[rest[k]]),
                       res_open=float(open_[rest[k]]), peak_open=float(open_[peak[k]]))
            cyc.append({kk: round(v, 3) for kk, v in res.items()})
            if k_slip is None and (res["res_rot"] > RES_ROT or res["res_shift"] > RES_SHIFT or res["res_open"] > RES_OPEN or lost):
                k_slip = k
            if k_lost is None and lost:
                k_lost = k
        Pw = np.array(m["P"])
        r_grip = float(np.linalg.norm(Pw + np.array(m["com"])))                 # load point to grip point [m]
        mode = None
        if k_slip is not None:
            c = cyc[k_slip]
            mode = ("lost" if k_lost == k_slip else "jaw forced open" if c["res_open"] > RES_OPEN
                    else "turned in the fingers" if c["res_rot"] > RES_ROT else "slid in the fingers")
        Fs = None if k_slip is None else fstep * (k_slip + 1)
        out.append(dict(key=m["key"], case=m["case"], rev=str(z["rev"]), grip_N=float(z["grip"]), arms=m["arms"],
                        valid=valid, held=k_slip is None and valid, F_slip_N=Fs,
                        F_lost_N=None if k_lost is None else fstep * (k_lost + 1), mode=mode,
                        M_slip_Nm=None if Fs is None else round(Fs * r_grip, 2), r_grip_mm=round(r_grip * 1e3, 1),
                        peak_rot_at_cap=cyc[-1]["peak_rot"], res_rot_at_cap=cyc[-1]["res_rot"], cycles=cyc))
    return out


def summarise(rows):
    by = {}
    for r in rows:
        by.setdefault((r["key"], r["rev"], r["grip_N"]), []).append(r)
    res = []
    for (k, rev, g), rs in sorted(by.items()):
        fails = [r for r in rs if not r["held"]]
        worst = min(fails, key=lambda r: r["F_slip_N"] or 0) if fails else None
        lost = [r["F_lost_N"] for r in rs if r["F_lost_N"] is not None]
        res.append(dict(key=k, rev=rev, grip_N=g, arms=rs[0]["arms"], cases=len(rs), held=len(rs) - len(fails),
                        min_F_slip_N=worst["F_slip_N"] if worst else None, worst_case=worst["case"] if worst else None,
                        M_slip_Nm=worst["M_slip_Nm"] if worst else None, mode=worst["mode"] if worst else None,
                        lost=len(lost), min_F_lost_N=min(lost) if lost else None,
                        r_grip_mm=max(r["r_grip_mm"] for r in rs),
                        max_peak_rot_deg=round(max(r["peak_rot_at_cap"] for r in rs), 2), valid=all(r["valid"] for r in rs)))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--json")
    a = ap.parse_args()
    rows = [r for f in a.files for r in analyse(Path(f))]
    s = summarise(rows)
    for r in s:
        print(f"{r['key']:6s} rev {r['rev']} {r['grip_N']:4.0f} N  held {r['held']:2d}/{r['cases']}  "
              f"slip {r['min_F_slip_N']} N = {r['M_slip_Nm']} Nm ({r['worst_case']}; {r['mode']})  "
              f"lost {r['lost']} (min {r['min_F_lost_N']} N)  peak rot @cap {r['max_peak_rot_deg']}")
    if a.json:
        Path(a.json).write_text(json.dumps(dict(rows=rows, summary=s), indent=1))


if __name__ == "__main__":
    main()
