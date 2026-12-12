"""Build the mechanical design package for the mobile manipulator (layout H) from the dumped layout geometry.

    cd sim && PYTHONPATH=../cad .venv/bin/python -m lunar.design_dump ../Mobile_Manipulator_Design_Package/data/layout_H_geometry.json
    cd .. && .venv/bin/python cad/mm_design_package.py
Outputs (in Mobile_Manipulator_Design_Package/): cad/*.step, cad/*.dxf, drawings/*.pdf|png, BOM.csv, cut_list.csv,
mass_budget.csv.
"""
from __future__ import annotations

import csv
import json
from collections import Counter, defaultdict
from pathlib import Path

import ezdxf
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

PKG = Path(__file__).resolve().parents[1] / "Mobile_Manipulator_Design_Package"
G = json.loads((PKG / "data" / "layout_H_geometry.json").read_text())
MM = 1000.0
COL = {"structure": "#9aa3ab", "cabinet": "#d5d9dc", "power": "#4a6d8c", "ballast": "#8d8270", "sensor": "#2b2b2b",
       "armbase": "#f1f1f1", "base": "#3a3f44", "plate": "#6f7c86"}


# ------------------------------------------------------------------ geometry helpers
def corners(p):
    if p["kind"] == "box":
        c, R, s = np.array(p["center"]), np.array(p["R"]), np.array(p["size"]) / 2
        S = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
        return c + (S * s) @ R.T
    p0, p1, r = np.array(p["p0"]), np.array(p["p1"]), p["r"]
    ax = (p1 - p0) / np.linalg.norm(p1 - p0)
    u = np.cross(ax, [0, 0, 1.0]) if abs(ax[2]) < 0.95 else np.cross(ax, [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(ax, u)
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    ring = (np.cos(ang)[:, None] * u + np.sin(ang)[:, None] * v) * r
    return np.concatenate([p0 + ring, p1 + ring])


def hull2(P):
    P = np.unique(np.round(P, 6), axis=0)
    if len(P) < 3:
        return P
    P = P[np.lexsort((P[:, 1], P[:, 0]))]
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in P[::-1]:
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def shown(p):
    return p["group"] not in ("hidden", "detail") and p["name"] not in ("SMB chassis",)


def color(p):
    if p.get("profile") and str(p["profile"]).startswith(("plate", "machined")):
        return COL["plate"]
    return COL.get(p["group"], "#bbbbbb")


# ------------------------------------------------------------------ tables
def tables():
    bom = G["bom"]
    with open(PKG / "cut_list.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["item", "profile", "length_mm", "qty", "end_cut", "notes"])
        for i, c in enumerate(bom["cuts"], 1):
            note = {"45x90": "outrigger rail laid flat (90 mm face down), bolted across the deck grid"}.get(
                c["profile"], "tower post / rail")
            w.writerow([f"E{i}", f"{c['profile']} mm T-slot, 10 mm slot (45-series)", c["length_mm"], c["qty"], "square",
                        note])
    plates = Counter()
    for p in G["parts"]:
        pr = p.get("profile") or ""
        if pr.startswith(("plate", "machined")):
            plates[(pr, p["name"].split(" ", 1)[1])] += 1
    rows = [
        ("A", "Mount structure", "45x45 T-slot extrusion, 45-series (e.g. item Profile 8 45x45 / 80/20 45 mm equiv.)",
         f"{sum(c['qty'] for c in bom['cuts'] if c['profile'] == '45x45')} pcs, see cut_list.csv", "COTS, cut to length"),
        ("A", "Mount structure", "45x90 T-slot extrusion, 45-series",
         f"{sum(c['qty'] for c in bom['cuts'] if c['profile'] == '45x90')} pcs, see cut_list.csv", "COTS, cut to length"),
        ("A", "Mount structure", "Arm adapter plate 250 x 250 x 15 mm, Al 6061-T6", "2",
         "machine: iiwa base bolt pattern + rail bolt holes (cad/adapter_plate.dxf)"),
        ("A", "Mount structure", "Tower base plate ~304 x 277 x 10 mm, Al 6061-T6", "2",
         "machine: post holes at the 60 deg tower heading + outrigger holes (cad/base_plate_L.dxf / _R)"),
        ("A", "Mount structure", "Corner brackets + T-nuts + M8 SHCS (45-series)", f"~{bom['corner_brackets']} sets",
         "COTS; add 2 gusset plates per post foot if the stiffness check asks for it"),
        ("B", "Adapter deck", "838 x 838 mm deck on the SMB: 40x40 T-slot grid + 3 mm Al skin", "1",
         "interface plate between SMB top and everything above; drill to SMB top pattern"),
        ("C", "Ballast", "Ballast bin, ~200 (x) x 640 (y) x 340 (z) mm, steel sheet, bolted to the chassis ends", "2",
         "front holds 140 kg, rear 100 kg (steel plate / lead; regolith is too light, see README)"),
        ("D", "Equipment mounts", "Sunrise cabinet stack fixture (2 cabinets, 500 x 483 x 190 each, 20 mm gap)", "1",
         "rear-centre of deck; keep fan faces clear"),
        ("D", "Equipment mounts", "Marine battery tray + strap (330 x 173 x 240, 28 kg)", "1", "rear-left strip"),
        ("D", "Equipment mounts", "Inverter bracket (420 x 110 x 220, stood on its side)", "1", "rear-right strip"),
        ("D", "Equipment mounts", "Compute / network box mount (300 x 200 x 100) on the cabinet stack", "1", ""),
        ("D", "Equipment mounts", "OAK-D bracket on the top outer edge of each ballast bin", "2", "front + rear"),
        ("D", "Equipment mounts", "E-stop pedestal, cable looms and strain reliefs", "1 set", "E-stop at the rear"),
        ("OTS", "Purchased", "Super Mega Bot mobile base", "1", ""),
        ("OTS", "Purchased", "KUKA LBR iiwa 14 R820 + Sunrise cabinet", "2", ""),
        ("OTS", "Purchased", "Robotiq 2F-85 gripper (custom V-groove fingertips)", "2", ""),
        ("OTS", "Purchased", "Intel RealSense D415 + wrist bracket", "2", ""),
        ("OTS", "Purchased", "Luxonis OAK-D", "2", ""),
        ("OTS", "Purchased", "Marine battery, DC-AC inverter, compute/network", "1 each", ""),
    ]
    with open(PKG / "BOM.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["work_package", "subsystem", "item", "qty", "notes"])
        w.writerows(rows)
    by = defaultdict(float)
    for p in G["parts"]:
        by[p["name"] if p["group"] in ("cabinet", "power", "ballast") else p["group"]] += p["mass_kg"]
    with open(PKG / "mass_budget.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["item", "mass_kg"])
        w.writerow(["Super Mega Bot base", G["base"]["mass_kg"]])
        for k, v in sorted(by.items(), key=lambda kv: -kv[1]):
            if v > 0:
                w.writerow([{"structure": "Adapter deck + arm mount structure", "hidden": "Cabling, E-stop, fasteners",
                             "sensor": "OAK-D x2 with brackets"}.get(k, k), round(v, 1)])
        w.writerow(["KUKA LBR iiwa 14 x2", 2 * G["arm"]["mass_kg"]])
        w.writerow(["Tools (2F-85 + D415 + bracket) x2", 2 * G["arm"]["tool_mass_kg"]])
        tot = G["base"]["mass_kg"] + sum(by.values()) + 2 * (G["arm"]["mass_kg"] + G["arm"]["tool_mass_kg"])
        w.writerow(["TOTAL (no payload)", round(tot, 1)])
        w.writerow(["of which on the SMB deck (SMB rating %.0f kg)" % G["base"]["payload_rating_kg"],
                    round(tot - G["base"]["mass_kg"], 1)])
    return tot


# ------------------------------------------------------------------ CAD (STEP) + DXF
def _loc(R, t):
    """build123d Location from a rotation matrix + translation (mm), without Euler-angle conventions."""
    from build123d import Location
    from OCP.gp import gp_Trsf
    R = np.asarray(R, float)
    tr = gp_Trsf()
    tr.SetValues(*R[0], t[0], *R[1], t[1], *R[2], t[2])
    return Location(tr)


def _rot_z_to(ax):
    ax = ax / np.linalg.norm(ax)
    x = np.cross(ax, [0, 0, 1.0]) if abs(ax[2]) < 0.95 else np.cross(ax, [1.0, 0, 0])
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(ax, x), ax], 1)


def step_files():
    from build123d import Box, Compound, Cylinder, export_step

    def solid(p):
        if p["kind"] == "box":
            R = np.array(p["R"], float)
            if np.linalg.det(R) < 0:
                R[:, 1] *= -1
            return Box(*(np.array(p["size"]) * MM)).moved(_loc(R, np.array(p["center"]) * MM))
        p0, p1 = np.array(p["p0"]) * MM, np.array(p["p1"]) * MM
        h = np.linalg.norm(p1 - p0)
        return Cylinder(p["r"] * MM, h).moved(_loc(_rot_z_to(p1 - p0), (p0 + p1) / 2))

    struct, full = [], []
    for p in G["parts"]:
        if p["group"] in ("hidden", "detail"):
            continue
        s = solid(p)
        s.label = p["name"]
        full.append(s)
        if " adapter" in p["name"] or p["group"] == "ballast":
            struct.append(s)
    export_step(Compound(children=struct, label="Layout H arm mount structure + ballast bins"),
                str(PKG / "cad" / "mount_structure_H.step"))
    export_step(Compound(children=full, label="Layout H full layout (component envelopes)"),
                str(PKG / "cad" / "full_layout_envelopes_H.step"))


def dxf_files():
    a = 125.0
    doc = ezdxf.new("R2010")
    ms = doc.modelspace()
    ms.add_lwpolyline([(-a, -a), (a, -a), (a, a), (-a, a)], close=True)
    for y in (-102.5, 102.5):                     # two rails behind the plate (45x45 slot centres)
        for x in (-80.0, 0.0, 80.0):
            ms.add_circle((x, y), 4.5)
    ms.add_circle((0, 0), 2.0)
    ms.add_text("ADAPTER PLATE 250x250x15 Al 6061-T6, qty 2. 6x d9 holes = M8 to the 45x45 rails behind (slot centres).",
                height=4).set_placement((-a, -a - 12))
    ms.add_text("iiwa 14 base bolt pattern + dowels: per KUKA LBR iiwa 14 R820 mounting spec (centre mark = A1 axis).",
                height=4).set_placement((-a, -a - 20))
    ms.add_text("Plate X axis = world up when mounted (A1 horizontal); cable outlet of the iiwa base points down.",
                height=4).set_placement((-a, -a - 28))
    doc.saveas(PKG / "cad" / "adapter_plate.dxf")
    for p in G["parts"]:
        if p["name"].endswith("adapter base plate"):
            lab = p["name"][0]
            c = np.array(p["center"][:2]) * MM
            sx, sy = np.array(p["size"][:2]) * MM
            doc = ezdxf.new("R2010")
            ms = doc.modelspace()
            ms.add_lwpolyline([(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)], close=True)
            for q in G["parts"]:
                if q["name"].startswith(f"{lab} adapter post"):
                    pc = np.array(q["center"][:2]) * MM - c
                    ms.add_circle(tuple(pc), 4.5)              # post foot (M8 into the post core / via bracket)
                    ms.add_circle(tuple(pc), 22.5 * 1.414)     # post outline reference (45x45 diagonal)
                if q["name"].startswith(f"{lab} adapter outrigger"):
                    qc = np.array(q["center"][:2]) * MM - c
                    for dy in (-60.0, 60.0):
                        ms.add_circle((qc[0] - 22.5, qc[1] + dy), 4.5)
                        ms.add_circle((qc[0] + 22.5, qc[1] + dy), 4.5)
            ms.add_text(f"TOWER BASE PLATE {lab} {sx:.0f}x{sy:.0f}x10 Al 6061-T6. Robot axes: +X forward, +Y left. "
                        "Small holes: M8 to post feet (tower turned 60 deg outward) and to the 45x90 outriggers.",
                        height=4).set_placement((-sx / 2, -sy / 2 - 12))
            doc.saveas(PKG / "cad" / f"base_plate_{lab}.dxf")


# ------------------------------------------------------------------ drawings
def dim(ax, p0, p1, text, off=(0, 0), fs=8, color="#c0392b"):
    p0, p1 = np.array(p0), np.array(p1)
    o = np.array(off)
    ax.annotate("", xy=p1 + o, xytext=p0 + o, arrowprops=dict(arrowstyle="<->", color=color, lw=0.8))
    for p in (p0, p1):
        ax.plot([p[0], p[0] + o[0]], [p[1], p[1] + o[1]], color=color, lw=0.4)
    m = (p0 + p1) / 2 + o
    ax.text(m[0], m[1], text, color=color, fontsize=fs, ha="center", va="center",
            bbox=dict(fc="white", ec="none", pad=0.6))


def view(ax, proj, title, order_key):
    parts = [p for p in G["parts"] if shown(p)]
    parts.sort(key=order_key)
    for p in parts:
        P = proj(corners(p)) * MM
        H = hull2(P)
        if len(H) >= 3:
            ax.add_patch(Polygon(H, closed=True, fc=color(p), ec="#222", lw=0.35, alpha=0.95))
    for w in (1, -1):                              # wheels (outline)
        for sx in (1, -1):
            c = np.array([sx * G["base"]["wheelbase"] / 2, w * G["base"]["track"] / 2, G["base"]["tyre_radius"]])
            r, tw = G["base"]["tyre_radius"], G["base"]["tyre_width"]
            cyl = dict(kind="cyl", p0=(c - [0, tw / 2, 0]).tolist(), p1=(c + [0, tw / 2, 0]).tolist(), r=r)
            H = hull2(proj(corners(cyl)) * MM)
            ax.add_patch(Polygon(H, closed=True, fc="none", ec="#555", lw=0.6, ls="--"))
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10, loc="left")
    ax.grid(True, lw=0.3, alpha=0.4)
    ax.tick_params(labelsize=7)


def overall_drawing():
    m = G["mounts"]
    tL, tR = np.array(m[0]["t"]) * MM, np.array(m[1]["t"]) * MM
    fig = plt.figure(figsize=(16.5, 11.7))
    fig.suptitle("Mobile manipulator, layout H: general arrangement (dimensions in mm; robot frame: X forward, "
                 "Y left, Z up, origin at chassis centre on the ground)", fontsize=12, x=0.02, ha="left")
    ax1 = fig.add_axes([0.04, 0.41, 0.46, 0.52])
    view(ax1, lambda X: X[:, [0, 1]], "TOP VIEW (looking down)", lambda p: max(c[2] for c in corners(p)))
    for t, a in ((tL, m[0]["a1_axis"]), (tR, m[1]["a1_axis"])):
        ax1.annotate("", xy=t[:2] + np.array(a[:2]) * 260, xytext=t[:2], arrowprops=dict(arrowstyle="-|>", color="#e3120b", lw=1.6))
        ax1.plot(*t[:2], "o", color="#e3120b", ms=4)
    ax1.text(tL[0] + 120, tL[1] + 210, "A1 axis, horizontal,\n60° outward from +X", color="#e3120b", fontsize=8)
    dim(ax1, (0, 0), (tL[0], 0), f"{tL[0]:.0f}", off=(0, -60))
    dim(ax1, (tL[0], tR[1]), (tL[0], tL[1]), f"{tL[1] - tR[1]:.0f} (mount centres)", off=(-430, 0))
    xs = [c[0] for p in G["parts"] if shown(p) for c in corners(p)]
    ys = [c[1] for p in G["parts"] if shown(p) for c in corners(p)]
    dim(ax1, (min(xs) * MM, max(ys) * MM), (max(xs) * MM, max(ys) * MM), f"{(max(xs) - min(xs)) * MM:.0f} overall", off=(0, 70))
    dim(ax1, (max(xs) * MM, min(ys) * MM), (max(xs) * MM, max(ys) * MM), f"{(max(ys) - min(ys)) * MM:.0f} overall", off=(80, 0))
    ax1.set_xlim(-800, 850)
    ax1.set_ylim(-700, 760)
    ax2 = fig.add_axes([0.53, 0.38, 0.45, 0.55])
    view(ax2, lambda X: X[:, [1, 2]], "FRONT VIEW (looking at the robot's front, -X)", lambda p: max(c[0] for c in corners(p)))
    dim(ax2, (tR[1], 0), (tR[1], tR[2]), f"{tR[2]:.0f} (mount centre height)", off=(-330, 0))
    dim(ax2, (tL[1], 440), (tL[1], tL[2]), f"{tL[2] - 440:.0f} above deck", off=(260, 0))
    zs = [c[2] for p in G["parts"] if shown(p) for c in corners(p)]
    dim(ax2, (max(ys) * MM, 0), (max(ys) * MM, max(zs) * MM), f"{max(zs) * MM:.0f} (structure top)", off=(120, 0))
    ax2.set_xlim(-800, 800)
    ax2.set_ylim(-50, 1250)
    ax3 = fig.add_axes([0.04, 0.04, 0.46, 0.29])
    view(ax3, lambda X: X[:, [0, 2]], "SIDE VIEW (from the robot's right side, looking along +Y)", lambda p: -min(c[1] for c in corners(p)))
    ax3.set_xlim(-800, 850)
    ax3.set_ylim(-50, 1150)
    ax4 = fig.add_axes([0.55, 0.05, 0.42, 0.3])
    ax4.axis("off")
    legend = [("Arm mount structure (T-slot) + deck", COL["structure"]), ("Machined flat plates", COL["plate"]),
              ("Sunrise cabinets (x2, stacked)", COL["cabinet"]), ("Battery / inverter / compute", COL["power"]),
              ("Ballast bins (front 140 kg, rear 100 kg)", COL["ballast"]), ("iiwa 14 base columns (reference)", COL["armbase"]),
              ("SMB wheels (outline)", "white")]
    for i, (t, c) in enumerate(legend):
        ax4.add_patch(Polygon([[0, 0.9 - i * 0.1], [0.04, 0.9 - i * 0.1], [0.04, 0.96 - i * 0.1], [0, 0.96 - i * 0.1]],
                              fc=c, ec="#222", lw=0.5, transform=ax4.transAxes))
        ax4.text(0.06, 0.93 - i * 0.1, t, transform=ax4.transAxes, fontsize=9, va="center")
    ax4.text(0.5, 0.92, "Key numbers", transform=ax4.transAxes, fontsize=10, weight="bold")
    keys = [f"Mount centres: X {tL[0]:.0f}, Y ±{tL[1]:.0f}, Z {tL[2]:.0f}",
            "A1 axes horizontal, turned 60° outward",
            f"Wheelbase {G['base']['wheelbase'] * MM:.0f}, track {G['base']['track'] * MM:.0f}",
            f"Deck top Z {G['base']['deck_top_z'] * MM:.0f}",
            f"Mount structure ~{G['bom']['mass_kg']:.0f} kg, {G['bom']['total_length_m']:.1f} m extrusion",
            "Ballast 140 kg front + 100 kg rear"]
    for i, t in enumerate(keys):
        ax4.text(0.5, 0.82 - i * 0.1, t, transform=ax4.transAxes, fontsize=9)
    for ext in ("pdf", "png"):
        fig.savefig(PKG / "drawings" / f"01_general_arrangement.{ext}", dpi=150)
    plt.close(fig)


def tower_drawing():
    """Tower L in its own frame: u = A1 direction (horizontal), v = lateral, z up; origin at the mount centre."""
    m = G["mounts"][0]
    t = np.array(m["t"])
    a1 = np.array(m["a1_axis"])
    u = a1 / np.linalg.norm(a1)
    v = np.cross([0, 0, 1.0], u)
    Rl = np.stack([u, v, [0, 0, 1.0]], 0)
    parts = [p for p in G["parts"] if p["name"].startswith("L adapter") or p["name"] == "L iiwa base"]
    fig, axs = plt.subplots(1, 3, figsize=(16.5, 8.5))
    fig.suptitle("Arm tower (left shown; right is the mirror image about the robot's XZ plane). Dimensions in mm. "
                 "Tower frame: u = A1 axis (horizontal, 60° outward), v = across the plate, z = up; origin = mount centre",
                 fontsize=11, x=0.02, ha="left")
    views = [(lambda X: X[:, [0, 2]], "SIDE (looking along -v): plate on the front face, posts behind", axs[0]),
             (lambda X: X[:, [1, 2]], "FRONT (looking along -u at the adapter plate)", axs[1]),
             (lambda X: X[:, [0, 1]], "TOP (looking down)", axs[2])]
    loc = lambda P: (P - t) @ Rl.T
    for proj, title, ax in views:
        for p in sorted(parts, key=lambda p: 0 if "post" in p["name"] else 1):
            P = proj(loc(corners(p))) * MM
            H = hull2(P)
            if len(H) >= 3:
                ax.add_patch(Polygon(H, closed=True, fc=color(p) if p["group"] != "armbase" else "#eeeeee",
                                     ec="#222", lw=0.5, alpha=0.9))
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=9, loc="left")
        ax.grid(True, lw=0.3, alpha=0.4)
        ax.tick_params(labelsize=7)
    deck = (0.44 - t[2]) * MM
    ax = axs[0]
    posts = [p for p in parts if "post" in p["name"]]
    zt = max(c[2] for p in posts for c in loc(corners(p))) * MM
    zb = min(c[2] for p in posts for c in loc(corners(p))) * MM
    dim(ax, (-200, zb), (-200, zt), f"posts {zt - zb:.0f}", off=(-40, 0))
    dim(ax, (-175, deck), (-175, 0), f"{-deck:.0f} deck → A1", off=(260, 0))
    dim(ax, (-175, -125), (0, -125), "160 + 15", off=(0, -60))
    ax.axhline(deck, color="#555", lw=0.8, ls="--")
    ax.text(-260, deck + 8, "deck top", fontsize=7)
    ax.set_xlim(-380, 330)
    ax.set_ylim(deck - 80, zt + 80)
    ax = axs[1]
    dim(ax, (-125, -125), (125, -125), "250 plate", off=(0, -40))
    dim(ax, (125, -125), (125, 125), "250", off=(40, 0))
    dim(ax, (-102.5, 140), (102.5, 140), "205 rail/post c-c", off=(0, 25))
    ax.set_xlim(-260, 260)
    ax.set_ylim(deck - 80, zt + 80)
    ax.axhline(deck, color="#555", lw=0.8, ls="--")
    ax = axs[2]
    ax.set_xlim(-380, 330)
    ax.set_ylim(-300, 300)
    cnt = Counter()
    for p in parts:
        if p.get("profile"):
            kind = p["name"].split(" adapter ", 1)[1].rstrip("0123456789 ")
            dims = (f"{p['profile']} x {round(p['size'][2] * MM / 5) * 5:.0f}" if not p["profile"].startswith("plate")
                    else p["profile"])
            cnt[(kind, dims)] += 1
    notes = "Parts per tower: " + "; ".join(f"{n} x {k} ({d})" for (k, d), n in sorted(cnt.items())) + \
        ". Corner brackets at every extrusion joint; M8 into the rails' T-slots."
    fig.text(0.02, 0.03, notes, fontsize=9, wrap=True)
    for ext in ("pdf", "png"):
        fig.savefig(PKG / "drawings" / f"02_arm_tower_detail.{ext}", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    tot = tables()
    overall_drawing()
    tower_drawing()
    dxf_files()
    step_files()
    print("total mass", round(tot, 1), "->", PKG)
