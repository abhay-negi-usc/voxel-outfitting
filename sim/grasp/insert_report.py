"""Metrics for grasp/insert.py runs: seating (feet heights, pin offsets in the bores), grasp slip (panel pose
relative to the hand, from its initial value), peak push and lateral correction. Usage: python -m grasp.insert_report f.npz..."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

BORES = [(132.32, 0.0), (0.0, 132.32), (-132.32, 0.0), (0.0, -132.32)]


def Mq(x):
    p, (qx, qy, qz, qw) = x[:3], x[3:7]
    R = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                  [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                  [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, p
    return M


def rot_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def report(path):
    z = np.load(path, allow_pickle=True)
    HQ, JQ, meta = z["HQ"], z["JQ"], json.loads(str(z["meta"]))
    rows = []
    for w, m in enumerate(meta):
        com = np.array(m["com"])
        rel0 = np.linalg.inv(Mq(HQ[0, w, 1])) @ Mq(HQ[0, w, 0])
        slip_r, slip_t = [], []
        stalled = bool(z["stalled"][w]) if "stalled" in z else False
        f_rel = HQ.shape[0] if stalled or "t_rel" not in z else int(float(z["t_rel"]) / float(z["dt_frame"]))
        for f in range(f_rel):
            rel = np.linalg.inv(Mq(HQ[f, w, 1])) @ Mq(HQ[f, w, 0])
            d = np.linalg.inv(rel0) @ rel
            slip_r.append(rot_deg(d[:3, :3]))
            gp = np.linalg.inv(Mq(HQ[f, w, 0])) @ Mq(HQ[f, w, 1]) @ np.array([0, 0, 0, 1.0])   # grip point in the panel
            gp0 = np.linalg.inv(Mq(HQ[0, w, 0])) @ Mq(HQ[0, w, 1]) @ np.array([0, 0, 0, 1.0])
            slip_t.append(np.linalg.norm((gp - gp0)[:3]) * 1e3)
        P = Mq(HQ[-1, w, 0])                                   # final panel pose (body at CoM)
        feet, pins = [], []
        for bx, by in BORES:
            p = P @ np.array([bx * 1e-3 - com[0], by * 1e-3 - com[1], -com[2], 1.0])
            feet.append(p[2] * 1e3)
            pins.append(math.hypot(p[0] * 1e3 - bx, p[1] * 1e3 - by))
        jaw = (JQ[:f_rel, w, 6] + JQ[:f_rel, w, 7]) * 1e3
        seated = max(feet) < 1.0 and max(pins) < 0.8
        rows.append(dict(key=m["key"], case=m["case"], rev=str(z["rev"]), seated=bool(seated), stalled=stalled,
                         feet_z_mm=[round(v, 2) for v in feet], pin_offset_mm=[round(v, 2) for v in pins],
                         slip_rot_deg=round(float(max(slip_r)), 2), slip_shift_mm=round(float(max(slip_t)), 2),
                         final_slip_rot_deg=round(float(slip_r[-1]), 2), jaw_open_max_mm=round(float(jaw.max() - jaw[0]), 2),
                         lost=bool(max(slip_r) > 20 or jaw.min() - jaw[0] < -3)))
    return rows


if __name__ == "__main__":
    rows = [r for f in sys.argv[1:] for r in report(Path(f))]
    for r in rows:
        print(f"{r['key']:6s} rev {r['rev']} {r['case']:14s} seated {str(r['seated']):5s}{' (stalled, held)' if r['stalled'] else ''} feet {r['feet_z_mm']} pins {r['pin_offset_mm']} "
              f"slip {r['slip_rot_deg']} deg / {r['slip_shift_mm']} mm (final {r['final_slip_rot_deg']}) open {r['jaw_open_max_mm']} lost {r['lost']}")
