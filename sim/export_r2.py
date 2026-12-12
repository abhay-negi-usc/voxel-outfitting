"""Snapshot the Round 2 top-5 panels (R-series) into simulation meshes, merged into assets/meta.json
(run with the CAD venv):

    cd sim && ../.venv/bin/python export_r2.py

Per design: the open (install) state split into moving groups (the parts a robot turns or squeezes) and the
rest ("panel"), plus the locked state as one static group (item "<key>@L", for neighbours already on the
wall). Grasp features come from the CAD's own constants (voxel_panels.r2.frame / designs), in metres, in
the face frame. Install sequences mirror cad/animate_round2.py.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "cad"))

import export_assets as EA  # noqa: E402
from voxel_panels.r2 import designs as D  # noqa: E402
from voxel_panels.r2 import frame as F  # noqa: E402

TOP5 = ["R2-RD", "R3-RD", "R1-RD", "R3", "R1"]        # round-2 scores 4.50, 4.35, 4.20, 4.20, 4.15


def mm(x, y, z):
    return [x / 1000, y / 1000, z / 1000]


def spec(key: str) -> dict:
    """Moving groups (label prefixes) and grasp features (role, face-frame point, jaw yaw, turn)."""
    if key == "R1":
        return dict(groups={"rotor": ("Rotating grasp key", "Hub (crank")},
                    grasps=[dict(role="hold", p=mm(0, 0, F.grip_z(D.STD_KEY_Z0)), yaw=0.0, turn=D.TWIST, body="rotor")],
                    action="twist", arms=1)
    if key == "R1-RD":
        hx, hy = F.corner_xy(2)
        dx, dy = F.corner_xy(0, F.DRIVE_POCKET_S)
        return dict(groups={"drvA": ("Corner drive shaft", "Corner drive key")},
                    grasps=[dict(role="hold", p=mm(hx, hy, F.grip_z(F.FLUSH_KEY_Z0)), yaw=F.corner_yaw(2)),
                            dict(role="drive", p=mm(dx, dy, F.grip_z(D.DRIVE_KEY_Z0)), yaw=90.0, turn=D.TWIST,
                                 body="drvA")],
                    action="drive", arms=2)
    if key == "R2-RD":
        hx, hy = F.corner_xy(1)
        a, b = F.corner_xy(0, F.DRIVE_POCKET_S), F.corner_xy(2, F.DRIVE_POCKET_S)
        zg = F.grip_z(D.DRIVE_KEY_Z0)
        return dict(groups={"drvA": ("Corner drive A", "Corner drive key A"),
                            "drvB": ("Corner drive B", "Corner drive key B")},
                    grasps=[dict(role="hold", p=mm(hx, hy, F.grip_z(F.FLUSH_KEY_Z0)), yaw=F.corner_yaw(1)),
                            dict(role="drive", p=mm(*a, zg), yaw=90.0, turn=D.TWIST, body="drvA"),
                            dict(role="drive", p=mm(*b, zg), yaw=270.0, turn=D.TWIST, body="drvB")],
                    action="drive", arms=2)
    if key in ("R3", "R3-RD"):
        if key == "R3-RD":
            x, y = F.corner_xy(0)
            p, yaw = mm(x, y, F.grip_z(D.DRIVE_KEY_Z0)), F.corner_yaw(0)
        else:
            p, yaw = mm(0, 0, F.grip_z(F.SKIN_TOP + 1.0)), 0.0
        return dict(groups={"tabR": ("Squeeze tab (R)",), "tabL": ("Squeeze tab (L)",)},
                    grasps=[dict(role="hold", p=p, yaw=yaw)], action="squeeze", arms=1,
                    tab=dict(axis_yaw=yaw, travel=D.TAB_TRAVEL / 1000, jaw0=(D.TAB_JAW_LOCK - 2 * D.TAB_TRAVEL) / 1000))
    raise KeyError(key)


def export_r(meta: dict, key: str):
    sp = spec(key)
    grp = lambda label: next((g for g, pre in sp["groups"].items() if label.startswith(pre)), "panel")
    m, bb = EA.export_parts(ROOT / f"out/{key}/{key}_panel_open.step", grp, key)
    ml, _ = EA.export_parts(ROOT / f"out/{key}/{key}_panel_locked.step", lambda l: "panel", key + "_L")
    rec = {r["key"]: r for r in json.loads((ROOT / "out/round2.json").read_text())}[key]
    st = {r["key"]: r for r in json.loads((ROOT / "out/round2_study.json").read_text()).get("ranking", [])} \
        if (ROOT / "out/round2_study.json").exists() else {}
    vals = [v for v in bb.values()]
    lo = [min(v[i] for v in vals) for i in range(3)]
    hi = [max(v[3 + i] for v in vals) for i in range(3)]
    info = rec["info"]
    meta["items"][key] = dict(meshes=m, kind="rpanel", grasps=sp["grasps"], action=sp["action"], arms_n=sp["arms"],
                              tab=sp.get("tab"), bodies=["panel"] + list(sp["groups"]), bbox=[lo, hi],
                              sites=[(0, 0)], cell0=[0.0, 0.0], title=rec["title"], tagline=info.get("tagline", ""),
                              install=info.get("install", []), remove=info.get("remove", []), arms=info.get("arms", ""),
                              mass_g=rec.get("mass_g"), score=(st.get(key) or {}).get("score"),
                              grasp=[g["p"] for g in sp["grasps"][:1]])
    meta["items"][key + "@L"] = dict(meshes=ml, kind="rpanel_locked", sites=[(0, 0)], cell0=[0.0, 0.0], bbox=[lo, hi],
                                     title=rec["title"])
    print(key, sum(x["tris"] for x in m), "tris;", {g: sum(1 for x in m if x["group"] == g) for g in ["panel", *sp["groups"]]},
          flush=True)


def main(keys):
    meta_p = EA.OUT / "meta.json"
    meta = json.loads(meta_p.read_text())
    for k in keys or TOP5:
        export_r(meta, k)
    meta["r2_top5"] = TOP5
    meta_p.write_text(json.dumps(meta, indent=1))
    print("merged into", meta_p)


if __name__ == "__main__":
    main([a.upper() for a in sys.argv[1:]])
