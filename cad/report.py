"""Turn out/concepts.json + renders + videos into the comparison deliverables:
  out/comparison.md                      - markdown summary
  out/Panel_Fastening_Comparison.xlsx    - concepts (images, STEP + video links), scoring, taxonomy, BOM
  out/report/index.html (+ img/, vid/)   - visual design-review page
  out/videos_page/index.html             - phone-friendly video gallery (published separately)
Usage: ../.venv/bin/python report.py
"""
from __future__ import annotations

import html
import json
import shutil
import subprocess
from pathlib import Path

from openpyxl import Workbook
from openpyxl.drawing.image import Image as XLImage
from openpyxl.styles import Alignment, Font, PatternFill
from openpyxl.utils import get_column_letter
from PIL import Image, ImageChops

from voxel_panels import voxel
from voxel_panels.reversibility import REV, RULED_OUT
from voxel_panels.taxonomy import ASSIGN, AXES, AXIS_LABEL, group_order

OUT = Path(__file__).resolve().parents[1] / "out"
DATA = sorted(json.loads((OUT / "concepts.json").read_text()), key=lambda r: int(r["key"][1:]))
for _r in DATA:                      # the reversibility audit sets the removal rating
    _r["info"]["ratings"]["removability"] = REV[_r["key"]]["score"]
    _r["info"]["reversibility"] = REV[_r["key"]]
REPORT_URL = "https://claude.ai/artifact/GamXbGTxbRhkGWoJtwVgkv"

CRITERIA = [  # key, label, default weight (mobile dual-arm platform emphasis)
    ("robot_simplicity", "Robot simplicity (actions, arms)", 3),
    ("insertion_force", "Low insertion force (base + light lattice react it)", 3),
    ("retention", "Retention when installed", 2),
    ("removability", "Reversibility (robot removal, voxel load, cycle life)", 3),
    ("tolerance", "Tolerance capture and final accuracy", 2),
    ("robustness", "Robustness / cycle life / FDM insensitivity", 2),
    ("parts", "Part count and cost", 1),
    ("bar_loading", "Load path into stiff voxel nodes", 1),
]

# headline forces (N): (push-in, retention, note); frame-limited where noted
NUM = {
    "C1": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], ""),
    "C2": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], ""),
    "C3": (lambda c: c["total_N"][1], lambda c: c["total_N"][1], " (range ~60–100)"),
    "C4": (lambda c: c["total_insert_N"], lambda c: 300.0, "+ (locked, est.)"),
    "C5": (lambda c: 20.0, lambda c: 150.0, " (frame-bar limit)"),
    "C6": (lambda c: 10.0, lambda c: 240.0, " (frame-strut limit)"),
    "C7": (lambda c: 0.0, lambda c: 150.0, " (frame-bar limit)"),
    "C8": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], " (one snap)"),
    "C9": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], ""),
    "C10": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], " (est.)"),
    "C11": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], " (bond, est.)"),
    "C12": (lambda c: 20.0, lambda c: 150.0, " (frame-bar limit)"),
    "C13": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], " (est.)"),
    "C14": (lambda c: c["click_N"], lambda c: c["retain_N"], " (frame-strut limit)"),
    "C15": (lambda c: 0.0, lambda c: c["retain_N"], "+ (boss-limited, est.)"),
    "C16": (lambda c: c["total_insert_N"], lambda c: c["retain_N"], " (frame-strut limit)"),
    "C17": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], ""),
    "C18": (lambda c: c["seat_N"], lambda c: c["retain_N"], " (frame-bar limit)"),
    "C19": (lambda c: c["seat_N"], lambda c: c["retain_N"], "+ (boss-limited, est.)"),
    "C20": (lambda c: c["total_insert_N"], lambda c: c["retain_N"], "+ (boss-limited, est.)"),
    "C21": (lambda c: c["seat_N"], lambda c: c["retain_N"], " (frame-strut limit)"),
    "C22": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], " (at 2 bar, est.)"),
    "C23": (lambda c: c["total_insert_N"], lambda c: c["total_retain_N"], ""),
    "C24": (lambda c: c["seat_N"], lambda c: c["retain_N"], "+ (2 seam bosses, est.)"),
    "C25": (lambda c: c["total_insert_N"], lambda c: c["retain_N"], "+ (2 seam bosses, est.)"),
    "C26": (lambda c: c["seat_N"], lambda c: c["retain_N"], " (frame-bar limit, 4 voxels)"),
}
ACTIONS = {"C1": "1 arm · 1 push", "C2": "1 arm · 1 push", "C3": "1 arm · 1 push",
           "C4": "1–2 arms · place + 4 plunger pushes", "C5": "1 arm · push + 15° wrist twist",
           "C6": "2 arms · place + 4 × 90° knob turns", "C7": "1 arm · grasp, place, release",
           "C8": "1 arm · tilt, slide 9 mm, swing", "C9": "1 arm · 1 push",
           "C10": "1–2 arms · place + 4 lever flips", "C11": "1 arm · push and hold ~5 s",
           "C12": "1 arm · 1 push (twist a knob to remove)", "C13": "1 arm · 1 push",
           "C14": "1 arm · push to seat, push again to lock", "C15": "1 arm · grasp, place, release",
           "C16": "1 arm · 1 push (pull the handle to remove)", "C17": "1 arm · 1 push",
           "C18": "1 arm · place and let go (BLE unlock to remove)",
           "C19": "1 arm · push + 90° wrist twist", "C20": "1 arm · 1 push (grasp + 1 s pulse to remove)",
           "C21": "1–2 arms · place + 4 lever presses", "C22": "1 arm · place, inflate ~3 s (vent to remove)",
           "C23": "1 arm · 1 push (release key to remove)",
           "C24": "1 arm · push + 90° wrist twist (on a seam)", "C25": "1 arm · 1 push (grasp + 1 s pulse to remove)",
           "C26": "1 arm · push + 21° wrist twist (on a corner)"}
ROBOT_IF = {
    "C1": "Grasp key (12 mm; peg-lock fingertips, form-fit in every direction)", "C2": "Grasp key", "C3": "Grasp key",
    "C4": "Grasp key + 4 plunger keys (arm 2)", "C5": "Rotating grasp key = torque input",
    "C6": "Grasp key (arm 1) + 4 latch keys (arm 2)",
    "C7": "Two spring-loaded squeeze tabs with key faces (68 → 44 mm)", "C8": "Grasp key; tilt/slide/swing path",
    "C9": "Grasp key", "C10": "Grasp key + 4 cam levers with key paddles", "C11": "Grasp key",
    "C12": "Fixed grasp key + reset key (removal)", "C13": "Grasp key",
    "C14": "Grasp key on a push-push plunger", "C15": "Two spring-loaded squeeze tabs with key faces (68 → 44 mm)",
    "C16": "Grasp key on a sprung release plunger", "C17": "Grasp key",
    "C18": "Fixed grasp key; lock/unlock over BLE",
    "C19": "Rotating grasp key = torque input (90°)",
    "C20": "Grasp key with contact pads; spring contacts in the fingertips",
    "C21": "Grasp key (arm 1) + 4 lever keys (arm 2)",
    "C22": "Grasp key + valve; air nozzle in a fingertip",
    "C23": "Grasp key; release key tool with its own grasp key (tool rack)",
    "C24": "Rotating grasp key on a three-gear drive",
    "C25": "Grasp key with contact pads; spring contacts in the fingertips",
    "C26": "Rotating grasp key = torque input (21°)"}
VOXEL_IF = {
    "C1": "4 × Ø20 boss bores: barbs catch the boss end face",
    "C2": "4 corner struts (C-clips) + 2 bores (pilot noses)",
    "C3": "4 × Ø20 boss bores: balls detent over the bore end edge",
    "C4": "4 × Ø20 boss bores: locked collet behind the boss end",
    "C5": "4 diamond bars near the nodes (bayonet arms) + 2 bores (pilot noses)",
    "C6": "4 corner struts (cam arms) + 2 bores (pilot noses)",
    "C7": "Corner struts + diamond bars (spring-driven cross-heads) + 2 bores (noses)",
    "C8": "-X corner strut (hooks) + +X bore (snap) + ±Y bores",
    "C9": "4 diamond bars, 8 clips near the nodes + 2 bores (noses)",
    "C10": "4 × Ø20 boss bores: squashed sleeves bulge behind the boss",
    "C11": "Flat coplanar face under the feet (boss ends, struts, corners)",
    "C12": "Diamond bars near the nodes + corner strut (trigger) + 2 bores",
    "C13": "4 × Ø20 boss bores: TPU ribs grip the bore and flare behind the boss",
    "C14": "4 corner struts (cone-driven bolts) + 2 bores (pilot noses)",
    "C15": "4 × Ø20 boss bores: spring dogs behind the boss end (pins locate)",
    "C16": "4 corner struts (bevelled slam bolts) + 2 bores (pilot noses)",
    "C17": "4 diamond bars, 8 integral skin tongues near the nodes + 2 bores",
    "C18": "4 diamond bars near the nodes (servo-driven bayonet) + 2 bores",
    "C19": "4 × Ø20 boss bores: cam-driven dogs behind the boss ends (pins locate)",
    "C20": "4 × Ø20 boss bores: bevelled spring dogs behind the boss ends (pins locate)",
    "C21": "4 corner struts (preloaded draw hooks) + 2 bores (pilot noses)",
    "C22": "4 × Ø20 boss bores: bladders bulge behind the boss ends",
    "C23": "4 diamond bars, 8 integral tongues + 2 bores; key blades via the lance windows",
    "C24": "2 seam bosses (one per voxel): cam dogs behind both boss ends; pins locate",
    "C25": "2 seam bosses (one per voxel): bevelled dogs behind both boss ends",
    "C26": "4 diamond bars around a 4-voxel corner (one per voxel); feet on the seams"}
CLOSEUPS = [("key_anatomy", "The key (rev C): side cheeks centre the fingertip; two Ø4 pegs per tip drop into reamed sockets"),
            ("key_section", "Section through a peg axis: every load goes through the pegs in shear, not friction"),
            ("c19", "C19: rotating key; the cheeks carry the 90° twist by shape"),
            ("c15", "C15: squeeze tabs carry the same key faces"),
            ("c21", "C21: arm 2 grips a toggle-lever key"),
            ("b3", "B3 box: lid key, 12.5 mm proud"),
            ("m1", "M1 3 × 2 box: one of its two lid keys")]
IMG_ORDER = [("hero", "Installed, with 2F-85 on the grasp feature"),
             ("section", "Section through the fastening element"),
             ("detail", "Detail, seen from inside the voxel"),
             ("states", "Open versus locked"),
             ("underside", "Contact side (voxel face translucent)"),
             ("exploded", "Exploded"),
             ("front", "As the robot sees it, with installed neighbours")]


def approx(v: float) -> str:
    step = 5 if v < 30 else 10
    return f"~{round(v / step) * step:.0f}"


def nums(r):
    fi, fr, note = NUM[r["key"]]
    c = r["info"]["calc"]
    return float(fi(c)), float(fr(c)), note


def score(r, weights=None):
    w = weights or {k: d for k, _, d in CRITERIA}
    rt = r["info"]["ratings"]
    return sum(rt[k] * w[k] for k in w) / sum(w.values())


def part_counts(r):
    n = {"custom": 0, "cots": 0}
    for b in r["bom"]:
        n["cots" if b["kind"] == "cots" else "custom"] += b["qty"]
    return n


def tax(r) -> dict:
    return ASSIGN[r["key"]]


def check_text(r):
    c = r["checks"]
    sweep = "clear" if not c["sweep_rigid"] else "COLLISION"
    if c.get("adhesive"):
        return f"0 unintended interferences; insertion sweep {sweep}; retention is adhesive (no geometric interlock to check)"
    eng = sum(e["engaged"] for e in c["engagement"])
    s = (f"0 unintended interferences; insertion {'path' if r['key'] == 'C8' else 'sweep'} {sweep}; "
         f"{eng}/{len(c['engagement'])} retention elements engage on pull-out")
    if c.get("open_state_free") is True:
        s += "; open state fully free"
    return s


def ranked_groups():
    groups = []
    for r in sorted(DATA, key=score, reverse=True):
        if groups and abs(score(r) - score(groups[-1][0])) < 1e-9:
            groups[-1].append(r)
        else:
            groups.append([r])
    return groups


def lc(t: str) -> str:
    """Lower-case a short name for running text, keeping acronyms (SMA, BLE, TPU, VHB)."""
    return " ".join(w if sum(ch.isupper() for ch in w) > 1 else w.lower() for w in t.split(" "))


def names(rs):
    return " and ".join(f"{lc(r['info']['short'])} ({r['key']})" for r in rs)


def by_key(k):
    return next(r for r in DATA if r["key"] == k)


# ---------------------------------------------------------------------------------------
def write_markdown():
    L = ["# Panel fastening architectures for the Hex Box voxel", "",
         "Robot: 2 × KUKA iiwa 14 + Robotiq 2F-85 + wrist RealSense D415 on a Super Mega Bot base. "
         "Voxel used as-is. Panel: 2 mm 5052 sheet (bent flanges) + FDM + COTS parts. Concept-level, approximate.", "",
         "## Categories", "",
         "| Concept | " + " | ".join(AXIS_LABEL[a] for a in AXES) + " |",
         "|---|" + "---|" * len(AXES)]
    for r in DATA:
        L.append(f"| {r['title']} | " + " | ".join(tax(r)[a] for a in AXES) + " |")
    L += ["", "## Comparison", "",
          "| Concept | Robot actions | Push-in N | Retention N | Mass g | Score | Checks |",
          "|---|---|---:|---:|---:|---:|---|"]
    for r in sorted(DATA, key=score, reverse=True):
        i, ret, note = nums(r)
        L.append(f"| **{r['title']}** | {ACTIONS[r['key']]} | {approx(i)} | {approx(ret)}{note} | "
                 f"~{round(r['mass_g'], -1):.0f} | {score(r):.2f} | {'pass' if r['checks']['pass'] else 'FAIL'} |")
    L += ["", "## Reversibility", "",
          "| Concept | Removal by the robot | Voxel load N | Cycle life | What wears | Score |", "|---|---|---:|---|---|---:|"]
    for r in sorted(DATA, key=lambda r: (-REV[r["key"]]["score"], REV[r["key"]]["voxel_load_N"])):
        v = REV[r["key"]]
        L.append(f"| {r['title']} | {v['steps']} | ~{v['voxel_load_N']} | {v['life']} | {v['wear']} | {v['score']} |")
    L += ["", "Set aside: " + "; ".join(f"{a} ({b})" for a, b in RULED_OUT)]
    L += ["", "Scores are 1–5 judgements weighted as: " +
          ", ".join(f"{lab} ×{w}" for _, lab, w in CRITERIA) + ". Edit them in the workbook's Scoring sheet.", ""]
    for r in DATA:
        inf = r["info"]
        L += [f"## {r['title']}", "", f"*{inf['tagline']}*", "",
              "Category: " + " · ".join(tax(r)[a] for a in AXES), "", inf["principle"], "",
              f"![hero]({r['key']}/hero.png) ![section]({r['key']}/section.png)", "",
              f"Install + removal video: [videos/{r['key']}_assembly.mp4](videos/{r['key']}_assembly.mp4)", "",
              "**Install**", ""] + [f"{n}. {s}" for n, s in enumerate(inf["install"], 1)] + \
             ["", "**Remove**", ""] + [f"- {s}" for s in inf["remove"]] + \
             ["", f"**Rough sizing.** {inf['calc_text']}", "", f"**Capture.** {inf['capture']}", "",
              "**Pros**", ""] + [f"- {s}" for s in inf["pros"]] + ["", "**Cons**", ""] + \
             [f"- {s}" for s in inf["cons"]] + ["", "**Variants:** " + "; ".join(inf["variants"]),
                                                "", "**Tests:** " + "; ".join(inf["tests"]),
                                                "", f"**Verification:** {check_text(r)}.",
                                                "", "STEP: " + ", ".join(f"[{s}]({r['key']}/{s})" for s in r["step"]), ""]
    (OUT / "comparison.md").write_text("\n".join(L))


# ---------------------------------------------------------------------------------------
def write_xlsx():
    wb = Workbook()
    ws = wb.active
    ws.title = "Concepts"
    head = ["Concept", "Family"] + [AXIS_LABEL[a] for a in AXES] + \
           ["Robot interface (2F-85)", "Voxel attachment interface", "Robot actions", "Install sequence",
            "Remove sequence", "Push-in force [N]", "Retention [N]", "Capture range", "Panel mass [g]",
            "Parts (custom / COTS)", "Geometry checks vs. voxel STEP", "Pros", "Cons", "Concept image",
            "STEP files", "Assembly video"]
    ws.append(["Panel fastening architectures for the Hex Box voxel (iiwa 14 ×2 + 2F-85 + D415, Super Mega Bot) · concept level"])
    ws["A1"].font = Font(bold=True, size=14)
    ws.append(head)
    for c in ws[2]:
        c.font = Font(bold=True, color="FFFFFF")
        c.fill = PatternFill("solid", fgColor="2E6F8E")
        c.alignment = Alignment(wrap_text=True, vertical="top")
    widths = {"Concept": 22, "Family": 22, "Install sequence": 48, "Remove sequence": 36, "Pros": 42,
              "Cons": 42, "Concept image": 46, "Geometry checks vs. voxel STEP": 34}
    for i, h in enumerate(head, 1):
        ws.column_dimensions[get_column_letter(i)].width = widths.get(h, 20)
    col = {h: get_column_letter(i) for i, h in enumerate(head, 1)}
    thumbs = OUT / "summary" / "xl_thumbs"
    thumbs.mkdir(parents=True, exist_ok=True)
    for row, r in enumerate(DATA, start=3):
        inf = r["info"]
        i, ret, note = nums(r)
        pc = part_counts(r)
        ws.append([r["title"], inf["family"]] + [tax(r)[a] for a in AXES] +
                  [ROBOT_IF[r["key"]], VOXEL_IF[r["key"]], ACTIONS[r["key"]],
                   "\n".join(f"{n}. {s}" for n, s in enumerate(inf["install"], 1)),
                   "\n".join(inf["remove"]), approx(i), f"{approx(ret)}{note}", inf["capture"],
                   f"~{round(r['mass_g'], -1):.0f}", f"{pc['custom']} / {pc['cots']}", check_text(r),
                   "\n".join("• " + s for s in inf["pros"]), "\n".join("• " + s for s in inf["cons"]),
                   "", "\n".join(f"{r['key']}/{s}" for s in r["step"]), f"videos/{r['key']}_assembly.mp4"])
        for c in ws[row]:
            c.alignment = Alignment(wrap_text=True, vertical="top")
        ws.row_dimensions[row].height = 240
        t = thumbs / f"{r['key']}_hero.png"
        im = Image.open(OUT / r["key"] / "hero.png").convert("RGB")
        im.thumbnail((440, 320))
        im.save(t)
        ws.add_image(XLImage(str(t)), f"{col['Concept image']}{row}")
        for h, link in (("STEP files", f"{r['key']}/{r['step'][0]}"),
                        ("Assembly video", f"videos/{r['key']}_assembly.mp4")):
            cell = ws[f"{col[h]}{row}"]
            cell.hyperlink = link
            cell.font = Font(color="0563C1", underline="single")
    ws.freeze_panes = "B3"

    sc = wb.create_sheet("Scoring")
    sc.append(["Weighted decision matrix: edit the weights (column B) or the 1–5 ratings to re-rank."])
    sc["A1"].font = Font(bold=True, size=13)
    sc.append(["Criterion", "Weight"] + [r["key"] for r in DATA])
    for c in sc[2]:
        c.font = Font(bold=True, color="FFFFFF")
        c.fill = PatternFill("solid", fgColor="2E6F8E")
    for k, lab, w in CRITERIA:
        sc.append([lab, w] + [r["info"]["ratings"][k] for r in DATA])
    first, last = 3, 2 + len(CRITERIA)
    srow = last + 1
    sc.cell(srow, 1, "Weighted score (1–5)").font = Font(bold=True)
    sc.cell(srow + 1, 1, "Rank").font = Font(bold=True)
    lastcol = get_column_letter(2 + len(DATA))
    for j in range(len(DATA)):
        cl = get_column_letter(3 + j)
        sc[f"{cl}{srow}"] = f"=SUMPRODUCT($B${first}:$B${last},{cl}{first}:{cl}{last})/SUM($B${first}:$B${last})"
        sc[f"{cl}{srow}"].number_format = "0.00"
        sc[f"{cl}{srow + 1}"] = f"=RANK({cl}{srow},$C${srow}:${lastcol}${srow})"
    sc.column_dimensions["A"].width = 52
    for j in range(len(DATA) + 1):
        sc.column_dimensions[get_column_letter(2 + j)].width = 8

    tx = wb.create_sheet("Taxonomy")
    tx.append(["Concept map: robot actuation (rows) × retention principle (columns). Empty cells are unexplored combinations."])
    tx["A1"].font = Font(bold=True, size=13)
    rets = list(AXES["retention"])
    tx.append(["Robot actuation \\ Retention"] + rets)
    for c in tx[2]:
        c.font = Font(bold=True, color="FFFFFF")
        c.fill = PatternFill("solid", fgColor="2E6F8E")
        c.alignment = Alignment(wrap_text=True, vertical="top")
    for act in AXES["actuation"]:
        tx.append([act] + [", ".join(r["key"] for r in DATA if tax(r)["actuation"] == act and tax(r)["retention"] == ret)
                           for ret in rets])
    tx.append([])
    tx.append(["Concept"] + [AXIS_LABEL[a] for a in AXES])
    for c in tx[tx.max_row]:
        c.font = Font(bold=True)
    for r in DATA:
        tx.append([r["title"]] + [tax(r)[a] for a in AXES])
    tx.append([])
    tx.append(["Axis", "Value", "Meaning"])
    for c in tx[tx.max_row]:
        c.font = Font(bold=True)
    for a, vals in AXES.items():
        for v, d in vals.items():
            tx.append([AXIS_LABEL[a], v, d])
    tx.column_dimensions["A"].width = 30
    for j in range(len(rets)):
        tx.column_dimensions[get_column_letter(2 + j)].width = 22

    bom = wb.create_sheet("BOM")
    bom.append(["Concept", "Part", "Material", "Kind", "Qty", "Mass [g]"])
    for c in bom[1]:
        c.font = Font(bold=True)
    for r in DATA:
        for b in r["bom"]:
            bom.append([r["key"], b["part"], b["material"], b["kind"], b["qty"], round(b["mass_g"], 1)])
    for cl, w in zip("ABCDEF", (8, 40, 22, 10, 6, 10)):
        bom.column_dimensions[cl].width = w

    rv = wb.create_sheet("Reversibility")
    rv.append(["Reversibility audit: how each concept comes off again (robot-only). Score 5 = ~0 N through the voxel, nothing wears."])
    rv["A1"].font = Font(bold=True, size=13)
    rv.append(["Concept", "Removal category", "Removal by the robot", "Actions", "Voxel load while removing [N]",
               "Cycle life (est.)", "What wears", "How the robot checks", "Fallback", "Score"])
    for c in rv[2]:
        c.font = Font(bold=True, color="FFFFFF")
        c.fill = PatternFill("solid", fgColor="2E6F8E")
        c.alignment = Alignment(wrap_text=True, vertical="top")
    for r in sorted(DATA, key=lambda r: (-REV[r["key"]]["score"], REV[r["key"]]["voxel_load_N"])):
        v = REV[r["key"]]
        rv.append([r["title"], tax(r)["removal"], v["steps"], v["actions"], v["voxel_load_N"], v["life"], v["wear"],
                   v["verify"], v["fallback"], v["score"]])
        for c in rv[rv.max_row]:
            c.alignment = Alignment(wrap_text=True, vertical="top")
    rv.append([])
    rv.append(["Investigated and set aside", "Why"])
    rv[rv.max_row][0].font = Font(bold=True)
    for a, b in RULED_OUT:
        rv.append([a, b])
    for cl, w in zip("ABCDEFGHIJ", (30, 22, 40, 8, 12, 12, 36, 28, 34, 7)):
        rv.column_dimensions[cl].width = w

    for st in [x for x in all_studies() if x["id"] != "panels"]:   # round 2 + box studies: one sheet each
        bx = wb.create_sheet(st["tab_label"].split(" · ")[0][:31])
        bx.append([st["lede"] or st["tab_label"]])
        bx["A1"].font = Font(bold=True, size=13)
        crit = st["criteria"]
        hd = (["Concept", "Builds on"] + [st["axis_label"][a] for a in st["axes"]] +
              ["Robot actions", "Push-in [N]", "Retention [N]", "Mass [g]", "Clear payload bay", "Reversibility"] +
              [f"{lab} (×{w})" for _, lab, w in crit] + ["Score", "Checks"])
        bx.append(hd)
        for c in bx[2]:
            c.font = Font(bold=True, color="FFFFFF")
            c.fill = PatternFill("solid", fgColor="2E6F8E")
            c.alignment = Alignment(wrap_text=True, vertical="top")
        for r in st["data"]:
            n = st["nums"](r)
            rv = st["rev"](r)
            bx.append([r["title"], r["info"].get("derived_from") or "–"] + [st["tax"](r)[a] for a in st["axes"]] +
                      [st["actions"](r), approx(n[0]), f"{approx(n[1])}{n[2]}", f"~{round(f_num(r.get('mass_g')), -1):.0f}",
                       (f"{st['payload'](r)[0]:.1f} L ({st['payload'](r)[1]:.0f} %)" if st.get("payload", lambda r: None)(r) else "–"),
                       f"{rv.get('score', '–')}: {rv.get('steps', '')}"] +
                      [r["info"]["ratings"].get(k, "") for k, _, _ in crit] +
                      [round(study_score(st, r), 2), "pass" if r.get("checks", {}).get("pass") else "check"])
            for c in bx[bx.max_row]:
                c.alignment = Alignment(wrap_text=True, vertical="top")
        for j in range(len(hd)):
            bx.column_dimensions[get_column_letter(j + 1)].width = 26 if j < 2 + len(st["axes"]) + 6 else 12

    vx = wb.create_sheet("Voxel interface")
    vx.append(["Constant", "Value [mm]", "Meaning"])
    for name, val, mean in [
        ("PITCH", voxel.PITCH, "outer face to outer face"), ("BAR", voxel.BAR, "frame bar width = depth"),
        ("BORE_D", voxel.BORE_D, "boss through-bore"), ("BOSS_OD", voxel.BOSS_OD, "boss outside diameter"),
        ("BOSS_L", voxel.BOSS_L, "boss length (protrudes inward)"),
        ("BORE_OFFSET", voxel.BORE_OFFSET, "bore axis from face centre along X/Y"),
        ("DIAMOND_IN", voxel.DIAMOND_IN, "|x|+|y| of diamond-bar inner edge"),
        ("DIAMOND_OUT", voxel.DIAMOND_OUT, "|x|+|y| of diamond-bar outer edge"),
        ("STRUT_IN", voxel.STRUT_IN, "corner strut inner edge"), ("STRUT_OUT", voxel.STRUT_OUT, "corner strut outer edge")]:
        vx.append([name, val, mean])
    for cl, w in zip("ABC", (16, 12, 44)):
        vx.column_dimensions[cl].width = w
    wb.save(OUT / "Panel_Fastening_Comparison.xlsx")


# ---------------------------------------------------------------------------------------
def export_images(studies=None) -> dict:
    d = OUT / "report" / "img"
    d.mkdir(parents=True, exist_ok=True)
    out = {}
    recs = [r for st in (studies or []) for r in st["data"]] or DATA
    fams = [OUT / st["family"][0] / f"{st['family'][1]}.png" for st in (studies or [])]
    for src in [OUT / "summary" / "family.png", OUT / "summary" / "voxel_face.png",
                OUT / "summary" / "grasp_key.png", OUT / "summary" / "grasp_key_section.png",
                OUT / "summary" / "r2_architecture.png", OUT / "summary" / "r2_rd_wall.png"] + \
               [OUT / "summary" / f"closeup_{n}.png" for n, _ in CLOSEUPS] + fams + \
               [OUT / r["key"] / f"{n}.png" for r in recs for n, _ in IMG_ORDER]:
        if not src.exists():
            continue
        name = f"{src.parent.name}_{src.stem}.jpg"
        save_img(src, d / name)
        out[(src.parent.name, src.stem)] = f"img/{name}"
    # failure study: rev A snapshots of the redesigned concepts, for before/after
    fs = OUT / "failure_study.json"
    if fs.exists():
        res = json.loads(fs.read_text())
        for r in res.get("designs_b", []):
            for v in (r.get("redesign") or {}).get("images", []):
                src = OUT / "failure" / "rev_a" / "img" / f"{r['key']}_{v}.png"
                if src.exists():
                    save_img(src, d / f"reva_{r['key']}_{v}.jpg")
                    out[("rev_a", f"{r['key']}_{v}")] = f"img/reva_{r['key']}_{v}.jpg"
    return out


def save_img(src: Path, dest: Path) -> None:
    im = Image.open(src).convert("RGB")
    im.paste((255, 255, 255), (0, 0, im.width, 34 if src.stem != "states" else 0))
    bg = Image.new("RGB", im.size, (255, 255, 255))
    box = ImageChops.difference(im, bg).convert("L").point(lambda v: 255 if v > 12 else 0).getbbox()
    if box:
        pad = 24
        im = im.crop((max(box[0] - pad, 0), max(box[1] - pad, 0),
                      min(box[2] + pad, im.width), min(box[3] + pad, im.height)))
    im.thumbnail((1500, 1500))
    im.save(dest, quality=84, optimize=True)


def video_duration(path: Path) -> str:
    try:
        s = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0",
                            str(path)], capture_output=True, text=True, check=True).stdout.strip()
        sec = round(float(s))
        return f"0:{sec:02d}" if sec < 60 else f"{sec // 60}:{sec % 60:02d}"
    except Exception:
        return ""


def web_encode(v: Path) -> Path:
    """H.264 CRF 27 copy for the pages (about 1/4 the render size; cached in out/videos/web)."""
    w = v.parent / "web" / v.name
    if not w.exists() or w.stat().st_mtime < v.stat().st_mtime:
        import subprocess
        import imageio_ffmpeg
        w.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-i", str(v), "-c:v", "libx264",
                        "-preset", "slow", "-crf", "27", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(w)],
                       check=True)
    return w


def export_videos(dest: Path, studies=None) -> dict:
    src = OUT / "videos"
    dest.mkdir(parents=True, exist_ok=True)
    out = {}
    for r in [r for st in (studies or []) for r in st["data"]] or DATA:
        v, pst = src / f"{r['key']}_assembly.mp4", src / "posters" / f"{r['key']}_poster.jpg"
        if v.exists():
            shutil.copy2(web_encode(v), dest / v.name)
            if pst.exists():
                shutil.copy2(pst, dest / pst.name)
            out[r["key"]] = (f"vid/{v.name}", f"vid/{pst.name}" if pst.exists() else "", video_duration(v))
    return out


CSS = """
:root{color-scheme:light dark;--bg:light-dark(#ffffff,#10191e);--ink:light-dark(#121212,#e9eef1);--mute:light-dark(#4b5560,#a9b6bf);
--red:#e3120b;--slate:light-dark(#2e6f8e,#6fb3d2);--panel:light-dark(#e3ecf0,#17252d);--rule:light-dark(#d5dde2,#2a3b45);--ins:light-dark(#e3120b,#ff5a4f)}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Inter,system-ui,sans-serif;overflow-x:clip}
.band{padding:clamp(24px,4vw,56px) max(5vw,16px);max-width:1340px;margin:0 auto}
h1,h2{font-family:"Source Serif 4",Georgia,serif;font-weight:600;line-height:1.08;text-wrap:balance;margin:0 0 10px}
h1{font-size:clamp(30px,4.2vw,48px)}h2{font-size:clamp(26px,3vw,36px)}
h3{font-size:16px;margin:18px 0 4px}p,li{max-width:72ch}
.tab{display:inline-block;background:var(--red);color:#fff;font-weight:600;font-size:14px;padding:4px 10px;margin-bottom:14px}
.lede{font-size:18px;color:var(--mute);max-width:80ch}
.top{display:grid;grid-template-columns:minmax(0,1.45fr) minmax(0,1fr);gap:28px;align-items:start;margin-top:18px}
.shot{background:#fff;border-radius:6px;border:1px solid var(--rule);overflow:hidden}.shot img{display:block;width:100%;height:auto}
.panel{background:var(--panel);padding:18px 18px 8px;border-radius:6px}
.fr{display:grid;grid-template-columns:4.4em minmax(0,1fr);gap:8px;align-items:center;margin:0 0 7px}
.fk{font-weight:600}.fb{display:grid;grid-template-columns:minmax(0,1fr);gap:2px}
.fb i{display:block;height:6px;border-radius:2px}.fb .ins{background:var(--ins)}.fb .ret{background:var(--slate)}
.fb b{font-weight:400;font-size:13px;color:var(--mute);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}.fb small{font-size:12px}
.key{font-size:13px;color:var(--mute)}.key i{display:inline-block;width:10px;height:10px;margin:0 4px 0 10px;vertical-align:-1px}
nav.scroll{display:flex;gap:18px;white-space:nowrap;padding:10px max(5vw,16px);border-block:1px solid var(--rule);background:var(--bg)}
nav a{flex:none;color:var(--ink);text-decoration:none;font-weight:600;font-size:14px}nav a:hover{color:var(--red)}
@media(min-width:900px){nav.scroll{position:sticky;top:0;z-index:5}}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{text-align:left;padding:7px 8px;border-bottom:1px solid var(--rule);vertical-align:top}
th{font-weight:600}td.n,th.n{text-align:right;white-space:nowrap}a{color:var(--slate)}
.mx{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1.35fr);gap:28px}
.w{display:grid;grid-template-columns:minmax(0,1fr) 120px 1.5em;gap:10px;align-items:center;font-size:14px;margin:6px 0}
.w input{width:120px;accent-color:var(--red);height:28px}.w output{text-align:right;font-weight:600}
.rank{margin-top:14px}.rk{display:grid;grid-template-columns:4.4em minmax(0,1fr) 3em;gap:8px;align-items:center;margin:5px 0;font-size:14px}
.rk i{display:block;height:12px;background:var(--slate);border-radius:2px;transition:width .35s}.rk:first-child i{background:var(--red)}
.map td,.map th{font-size:13px;min-width:110px}.map th[scope=row]{min-width:150px}
.chip{display:inline-block;margin:2px 4px 2px 0;padding:2px 8px;border-radius:12px;background:var(--slate);color:#fff;font-weight:600;font-size:13px;text-decoration:none;white-space:nowrap}
.chip:hover{background:var(--red)}.map td:empty{background:var(--panel)}
.filters{display:flex;flex-wrap:wrap;gap:10px 18px;align-items:end;margin:12px 0}
.filters label{display:grid;gap:4px;font-size:13px;color:var(--mute)}
.filters select,.filters button{font:inherit;font-size:16px;min-height:44px;padding:6px 10px;border:1px solid var(--rule);border-radius:6px;background:var(--bg);color:var(--ink)}
.filters button{cursor:pointer}.count{font-size:14px;color:var(--mute)}
.grp{background:var(--panel);border-top:3px solid var(--red)}.grp p{margin:0;color:var(--mute)}
.concept{border-top:3px solid var(--ink)}.ch .tag{font-size:18px;margin:0}.meta{color:var(--mute);font-size:14px;margin:4px 0 6px}
.tags{margin:0 0 14px}.tags span{display:inline-block;font-size:12px;padding:2px 8px;margin:2px 4px 2px 0;border:1px solid var(--rule);border-radius:12px;color:var(--mute)}
.vid{margin:0 0 16px;background:#fff;border:1px solid var(--rule);border-radius:6px;overflow:hidden}
.vid video{display:block;width:100%;height:auto;aspect-ratio:1600/912;background:#fff}
.gal{position:relative}.track{display:flex;gap:14px;overflow-x:auto;scroll-snap-type:x mandatory;padding-bottom:8px}
.slide{flex:0 0 min(88%,860px);scroll-snap-align:start;margin:0;background:#fff;border:1px solid var(--rule);border-radius:6px;overflow:hidden}
.slide img{display:block;width:100%;height:min(62vh,540px);object-fit:contain;background:#fff}figcaption{font-size:13px;color:#333;padding:6px 10px;border-top:1px solid #e5e5e5}
.nav{position:absolute;top:42%;z-index:2;width:44px;height:44px;border-radius:50%;border:1px solid var(--rule);background:var(--bg);color:var(--ink);font-size:24px;cursor:pointer}
.nav:focus-visible,.track:focus-visible,select:focus-visible,button:focus-visible{outline:2px solid var(--red);outline-offset:2px}.prev{left:-6px}.next{right:-6px}
.cols{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:32px;margin-top:10px}
.pc{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:16px}ul,ol{padding-left:1.2em;margin:4px 0}
details{margin-top:14px;background:var(--panel);padding:10px 14px;border-radius:6px}summary{cursor:pointer;font-weight:600}
.ok{color:var(--slate);font-weight:600}.files{font-size:14px;color:var(--mute)}code{overflow-wrap:anywhere}
.scroll{overflow-x:auto}.note{font-size:13px;color:var(--mute)}[hidden]{display:none!important}
.tabbar{display:flex;gap:4px;flex-wrap:wrap;padding:12px max(5vw,16px) 0;border-bottom:2px solid var(--ink);background:var(--bg)}
.tabbar [role=tab]{font:inherit;font-weight:600;font-size:15px;min-height:44px;padding:8px 16px;border:1px solid var(--rule);border-bottom:0;border-radius:6px 6px 0 0;background:var(--panel);color:var(--ink);cursor:pointer}
.tabbar [role=tab][aria-selected=true]{background:var(--ink);color:var(--bg);border-color:var(--ink)}
.tabbar [role=tab]:focus-visible{outline:2px solid var(--red);outline-offset:2px}
@media(max-width:860px){.top,.mx,.cols,.pc{grid-template-columns:minmax(0,1fr)}}
@media(max-width:600px){table{font-size:13px}.stack thead{display:none}.stack tr{display:grid;padding-block:10px}.stack td{display:flow-root;border:0;padding:3px 0;padding-inline-start:8em;text-align:start}.stack td::before{content:attr(data-l);float:inline-start;width:7.5em;margin-inline-start:-8em;white-space:normal;color:var(--mute)}.stack td:empty{display:none}.w{grid-template-columns:minmax(0,1fr) 96px 1.5em}.w input{width:96px}}
@media(prefers-reduced-motion:reduce){.rk i{transition:none}.track{scroll-behavior:auto}}
"""
STACK_JS = ("<script>new MutationObserver(()=>{for(const c of document.querySelectorAll('.stack td:not([data-l])')){let i=0,p=c;"
            "while(p=p.previousElementSibling)i+=p.colSpan;c.dataset.l=c.closest('table').rows[0].cells[i]?.textContent||''}})"
            ".observe(document,{childList:true,subtree:true})</script>")
FONTS = ('<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>'
         '<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;600&family=Source+Serif+4:opsz,wght@8..60,600&display=swap" rel="stylesheet">')
PAGE_JS = """
function initStudy(root,R,T,N){
const ins=[...root.querySelectorAll('.w input')];const rank=root.querySelector('.rank');
function draw(){const w={};ins.forEach(i=>{w[i.dataset.k]=+i.value;i.nextElementSibling.textContent=i.value});
 const tot=Object.values(w).reduce((a,b)=>a+b,0)||1;
 const s=Object.keys(R).map(k=>[k,Object.keys(w).reduce((a,c)=>a+w[c]*(R[k][c]||0),0)/tot]).sort((a,b)=>b[1]-a[1]);
 rank.textContent='';
 s.forEach(([k,v])=>{const d=document.createElement('div');d.className='rk';
  const a=document.createElement('span');a.textContent=k;const bar=document.createElement('div');const i=document.createElement('i');i.style.width=(v/5*100).toFixed(1)+'%';bar.appendChild(i);bar.title=T[k];
  const b=document.createElement('span');b.textContent=v.toFixed(2);d.append(a,bar,b);rank.appendChild(d)});}
if(rank){ins.forEach(i=>i.addEventListener('input',draw));draw();}
const sels=[...root.querySelectorAll('.filters select')];const cnt=root.querySelector('.count');
function filt(){const f={};sels.forEach(s=>{if(s.value)f[s.dataset.axis]=s.value});
 const ok=el=>Object.entries(f).every(([a,v])=>el.dataset[a]===v);let n=0;
 root.querySelectorAll('section.concept,table.tax tbody tr,table.glance tbody tr,table.rev tbody tr').forEach(el=>{const show=ok(el);el.hidden=!show;if(show&&el.matches('section.concept'))n++});
 root.querySelectorAll('section.grp').forEach(g=>{g.hidden=![...root.querySelectorAll('section.concept')].some(c=>!c.hidden&&c.dataset[g.dataset.axis]===g.dataset.group)});
 if(cnt)cnt.textContent=Object.keys(f).length?n+' of '+N+' concepts shown':''}
sels.forEach(s=>s.addEventListener('change',filt));
const rs=root.querySelector('.f-reset');if(rs)rs.addEventListener('click',()=>{sels.forEach(s=>s.value='');filt()});
root.querySelectorAll('.gal').forEach(g=>{const t=g.querySelector('.track');
 const step=d=>{const s=t.querySelector('.slide');t.scrollBy({left:d*(s?s.getBoundingClientRect().width+14:400),behavior:'smooth'})};
 g.querySelector('.prev').addEventListener('click',()=>step(-1));g.querySelector('.next').addEventListener('click',()=>step(1));
 t.addEventListener('keydown',ev=>{if(ev.key==='ArrowRight'){ev.preventDefault();step(1)}if(ev.key==='ArrowLeft'){ev.preventDefault();step(-1)}});});
}
const SD=__SD__;
for(const [id,d] of Object.entries(SD)){const r=document.getElementById('tab-'+id);if(r)initStudy(r,d.R,d.T,d.N)}
const tabs=[...document.querySelectorAll('[role=tab]')];
function show(id){tabs.forEach(t=>{const on=t.dataset.tab===id;t.setAttribute('aria-selected',on);t.tabIndex=on?0:-1;
 document.getElementById('tab-'+t.dataset.tab).hidden=!on})}
tabs.forEach((t,i)=>{t.addEventListener('click',()=>{show(t.dataset.tab);history.replaceState(null,'','#'+t.dataset.tab);window.scrollTo(0,0)});
 t.addEventListener('keydown',ev=>{const d=ev.key==='ArrowRight'?1:ev.key==='ArrowLeft'?-1:0;if(d){const n=tabs[(i+d+tabs.length)%tabs.length];n.focus();n.click()}})});
function fromHash(){const h=decodeURIComponent(location.hash.slice(1));if(!h){show(tabs[0].dataset.tab);return}
 if(document.getElementById('tab-'+h)){show(h);return}
 const el=document.getElementById(h);const p=el&&el.closest('.tabpanel');if(p){show(p.id.slice(4));el.scrollIntoView()}else show(tabs[0].dataset.tab)}
window.addEventListener('hashchange',fromHash);fromHash();
"""

BOX_AXIS_LABEL = {"carry": "Carry / handling", "datum": "Datum scheme"}


def f_num(v) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return 0.0


def generic_check_text(r) -> str:
    c = r.get("checks", {})
    if isinstance(c.get("summary"), str):
        return c["summary"]
    parts = []
    if "static_unintended" in c:
        parts.append(f"{len(c['static_unintended'])} unintended interferences")
    if "sweep_rigid" in c:
        parts.append("insertion sweep " + ("clear" if not c["sweep_rigid"] else "COLLISION"))
    eng = c.get("engagement") or []
    if eng:
        parts.append(f"{sum(bool(x.get('engaged')) for x in eng)}/{len(eng)} retention elements engage on pull-out")
    if c.get("open_state_free") is True:
        parts.append("open state fully free")
    for k in ("tolerance", "tolerance_check", "moment", "peel", "notes"):
        v = c.get(k)
        if isinstance(v, str):
            parts.append(v)
        elif isinstance(v, list):
            parts += [str(x) for x in v if isinstance(x, str)]
    return "; ".join(parts) or "see build log"


def panel_study() -> dict:
    groups = ranked_groups()
    g0 = groups[0][:2]
    behind = [r["key"] for g in groups[1:] for r in g][:2]
    headline = (f"Low-force, reversible locks suit a mobile two-arm cell best: of {len(DATA)} options, {names(g0)} "
                f"score{'s' if len(g0) == 1 else ''} highest, with {' and '.join(behind)} close behind.")
    e = html.escape
    rk = sorted(DATA, key=score, reverse=True)
    t0 = rk[0]
    alt = next(r for r in rk[1:] if tax(r)["actuation"] != tax(t0)["actuation"])
    bp = max((r for r in DATA if tax(r)["actuation"] == "Push only"), key=score)
    nm = lambda r: f"{e(lc(r['info']['short']))} ({r['key']})"
    bars = ", ".join(r["key"] for r in DATA if tax(r)["feature"] == "Diamond bars")
    pull = ", ".join(r["key"] for r in DATA if tax(r)["removal"] == "Pull off")
    rec = (f"<p>Print <b>{nm(t0)}</b> and <b>{nm(alt)}</b> first, with <b>{nm(bp)}</b> as the best push-only option. "
           f"{t0['key']} scores highest ({score(t0):.2f}): {e(t0['info']['tagline'])} A first print should test "
           f"its main drawback ({e(t0['info']['cons'][0].rstrip('.').lower())}). "
           f"{alt['key']} ({score(alt):.2f}) is the strongest option that works differently "
           f"({e(tax(alt)['actuation'].lower())}). {bp['key']} ({score(bp):.2f}) needs nothing from the robot "
           f"but a push to install. The pull-off designs ({pull}) are reversible only at the cost of the full "
           f"retention load through the voxel and wear on every removal. Concepts that hook the slender diamond bars "
           f"({bars}) need a bar-strength check on the first prints. C11 shows why bonding fits poorly here: the "
           "highest push force, a hold time, and no robot removal.</p>")
    stk = [r.get("stack", {}).get("thickness_mm") for r in DATA if r.get("stack")]
    stk = sorted(v for v in stk if v)
    med = stk[len(stk) // 2] if stk else 0
    grasp_html = f"""<section class="band" id="grasp"><h2>One grasp interface for every option</h2>
 <div class="mx"><div class="shot"><img src="__IMG_summary_grasp_key__" alt="The standard grasp key gripped by two peg-lock fingertips, next to the old 49 mm spool handle" loading="lazy"></div>
 <div><p>The first handle was a 49 mm "spool". With the standard flat 37.5 mm pads, the only way to stop a pull is a 40 mm groove between two lips, so the handle has to be tall. The pads could also slide sideways along its 30 mm flats, and twisting designs relied on friction to turn the handle.</p>
 <p>Every robot-operated feature now carries the same <b>grasp key</b>: 31 × 31 × 12 mm, gripped by custom <b>peg-lock fingertips</b> (22 × 20 × 8 mm aluminium, in place of the standard pads, each with two hardened Ø4 dowel pegs 13 mm apart, 4 mm proud). On each grip face, two side cheeks centre the fingertip, then the pegs drop into reamed Ø4.1 sockets as the jaw closes. Push, pull, shear, twist and, above all, the tipping moment from a load on the far corner of a 300 mm panel then go through the pegs in shear, not through friction, and straight pegs put no opening force on the jaw. (Rev B used a V-rib in a V-groove; a V cams the fingers open, and the contact-dynamics study in the "Grasp validation" tab showed R1 lost at about 70 N on a corner and R2-RD slipping at 20 N.) The handles, squeeze tabs, plunger heads, knobs and levers all use this one key, so one fingertip set serves every panel and box. The electrical contacts and air nozzle of C20, C22 and C25 sit on the key's flats.</p>
 <p>The key stands 12 mm proud instead of 49 mm, so the robot side of the wall is nearly flat, and panels stack 37 mm thinner. A carried panel is now {med:.0f} mm thick (median; the stack column in the table above gives each concept).</p>
 </div></div>
 <h3>Close-ups</h3>
 <div class="gal"><button class="nav prev" aria-label="Previous image">‹</button>
  <div class="track" tabindex="0">__CLOSEUP_SLIDES__</div>
  <button class="nav next" aria-label="Next image">›</button></div>
</section>"""
    voxel_html = f"""<section class="band" id="voxel"><h2>The interface every option shares</h2>
 <div class="mx"><div class="shot"><img src="__IMG_summary_voxel_face__" alt="Exposed voxel face with bores, struts and diamond bars labelled" loading="lazy"></div>
 <div><p>Measured from <code>assets/Hex Box Cell.step</code>, shown as the robot sees one face of the wall. The outer face is flat: bars and boss ends are coplanar, and the bosses protrude 5 mm <em>into</em> the voxel. On an exposed face the four bores are unused, so they make natural datum and fastening points.</p>
 <div class="scroll"><table><tbody>
 <tr><td>Lattice pitch</td><td class="n">{voxel.PITCH} mm</td></tr><tr><td>Frame bars</td><td class="n">5 × 5 mm</td></tr>
 <tr><td>Boss bore / OD / length</td><td class="n">Ø20 / Ø25 / 10 mm</td></tr><tr><td>Bore axis from face centre</td><td class="n">{voxel.BORE_OFFSET} mm</td></tr>
 <tr><td>Corner strut</td><td class="n">{voxel.STRUT_IN}–{voxel.STRUT_OUT} mm</td></tr><tr><td>Diamond bar (|x|+|y|)</td><td class="n">{voxel.DIAMOND_IN}–{voxel.DIAMOND_OUT} mm</td></tr>
 <tr><td>Panel skin (shared)</td><td class="n">302.25 mm sq, 2 mm 5052, 8 mm flanges</td></tr><tr><td>Standoff (feet)</td><td class="n">4 mm</td></tr>
 </tbody></table></div></div></div>
</section>"""
    method = """<section class="band" id="method"><h2>Method and fidelity</h2>
 <ul>
 <li>Concept level: dimensions are approximately right and mechanisms are physically plausible. Detailing (fillets, tolerances, fastener specs) is left for whichever options go forward.</li>
 <li>CAD is parametric build123d in <code>cad/</code>. <code>build_all.py</code> regenerates STEP, renders and checks; <code>animate.py</code> the videos; <code>report.py</code> this page, the workbook and the video page. Categories live in <code>cad/voxel_panels/taxonomy.py</code>, the reversibility audit in <code>cad/voxel_panels/reversibility.py</code>.</li>
 <li>Checks run on the real voxel STEP: interference when installed; a rigid insertion sweep (or the planned path, for C8); and a 1 mm pull-out test proving each retention element bears on voxel material (except C11, which has no geometric interlock).</li>
 <li>Grasp: every robot-operated feature is the standard 12 mm grasp key, held by custom peg-lock fingertips (see "One grasp interface"). "Stack mm" is the thickness of a panel as carried, which sets how densely panels pack in a magazine on the robot base.</li>
 <li>Rough inputs: standard 2F-85 pads about 22 × 37.5 mm (now replaced by 22 × 20 mm peg-lock tips); the D415 cannot see the joint at contact (minimum range about 0.45 m), so final alignment comes from chamfers and compliance. The gripper is a simplified 2F-85 model: housing, coupling and the parallel four-bar fingers (85 mm stroke), so the fingertips stay parallel and ride an arc, rising about 10 mm at full open. The arm flange and camera are envelopes.</li>
 <li>Lattice registration: most panels are centred on one voxel face, but C24–C26 are centred where voxels join. A seam-centred panel sits over the two bosses that straddle a seam (one per voxel, 43.6 mm apart), and a corner-centred panel over the open window where four voxels meet, bounded by four diamond bars, one from each voxel. Their panel grid is offset by half a pitch from the voxel grid, so they need partial panels at the wall edges; in return each panel grips two or four voxels and ties the lattice together. Their checks run against all the voxels they touch.</li>
 <li>The panels form a vertical wall: every picture and video is drawn with the voxel faces vertical and the robot in front, so a panel's weight (~6 N) acts in the face plane and is carried by the pilot noses and locators, not by the latches. The face frame's +X axis is up; the −X edge is the bottom edge (C8 hangs its hooks there).</li>
 <li>Videos are choreography, not a dynamics simulation: each installs the panel and then removes it. Most removals replay the install backwards; C20 and C23 have their own. Compliant parts deflect by roughly what the voxel geometry demands.</li>
 </ul></section>"""
    return dict(id="panels", tab_label=f"Panels · {len(DATA)}", tabline="Voxel outfitting · panel fastening study",
                headline=headline,
                lede=(f"{len(DATA)} concept-level ways for two KUKA iiwa 14 arms with Robotiq 2F-85 grippers and wrist D415 "
                      "cameras, on a Super Mega Bot base, to fasten 302 mm sheet-metal panels to unmodified Hex Box "
                      "voxel faces so that they form a wall, and to take them off again. Most panels are centred on one voxel; "
                      "three are centred on the seams and corners where voxels join. All are built on the real voxel "
                      "CAD: each clears the voxel, has a free insertion path, and engages where it should. Forces are rough "
                      "estimates for comparing options."),
                family=("summary", "family"), family_alt=f"All {len(DATA)} panel concepts installed side by side on a voxel wall",
                data=DATA, criteria=CRITERIA, axes=AXES, axis_label=AXIS_LABEL, tax=tax, nums=nums,
                actions=lambda r: ACTIONS[r["key"]], check=check_text, group_axis="actuation", rec=rec,
                rev=lambda r: REV[r["key"]], ruled_out=RULED_OUT, prefix="", extra_after_matrix=grasp_html + voxel_html,
                extra_top="", method=method, noun="panel")


def box_study(name: str, tab_label: str, tabline: str):
    recs, stf = OUT / f"boxes_{name}.json", OUT / f"boxes_{name}_study.json"
    if not recs.exists() or not stf.exists():
        return None
    data = sorted(json.loads(recs.read_text()), key=lambda r: int(r["key"][1:]))
    st = json.loads(stf.read_text())
    crit = [(c["key"], c["label"], c["weight"]) for c in st["criteria"]]
    sc = lambda r: sum(f_num(r["info"]["ratings"].get(k)) * w for k, _, w in crit) / (sum(w for *_, w in crit) or 1)
    axes = st.get("axes") or {}
    axl = {a: AXIS_LABEL.get(a, BOX_AXIS_LABEL.get(a, a.replace("_", " ").capitalize())) for a in axes}
    txf = lambda r: {a: str(r["info"].get("taxonomy", {}).get(a, "–")) for a in axes}
    sm = lambda r: r["info"].get("summary", {})
    def nm(r):
        note = str(sm(r).get("force_note", "")).strip()
        return (f_num(sm(r).get("push_N")), f_num(sm(r).get("retain_N")),
                (note if note[:1] in ("+", "") else " " + note))
    rk = sorted(data, key=sc, reverse=True)
    e = html.escape
    lead = rk[0]
    second = rk[1] if len(rk) > 1 else None
    top = [r for r in rk if abs(sc(r) - sc(lead)) < 1e-6]
    if len(top) > 1:
        headline = (f"Of {len(data)} ways to mount the box, " + ", ".join(r["key"] for r in top[:-1]) +
                    f" and {top[-1]['key']} tie for the highest score ({sc(lead):.2f}); the recommendation below "
                    "breaks the tie.")
    else:
        headline = (f"Of {len(data)} ways to mount the box, {lc(lead['info']['short'])} ({lead['key']}) scores highest"
                    + (f", with {lc(second['info']['short'])} ({second['key']}) close behind." if second else "."))
    rec = (f"<p>{e(st.get('recommendation', ''))}</p><p class='note'>Ranking under the default weights: " +
           ", ".join(f"{r['key']} {sc(r):.2f}" for r in rk) + ".</p>")
    lis = lambda xs: "".join(f"<li>{e(str(x))}</li>" for x in xs)
    top = f"""<section class="band" id="{name}-problem"><h2>The problem</h2>
 <div class="cols"><div><p>{e(st.get('question', ''))}</p><h3>Assumptions</h3><ul>{lis(st.get('assumptions', []))}</ul></div>
 <div><h3>Load cases</h3><ul>{lis(st.get('load_cases', []))}</ul><h3>Findings</h3><ul>{lis(st.get('findings', []))}</ul></div></div>
</section>"""
    ruled = [(x.get("idea", ""), x.get("why", "")) for x in st.get("ruled_out", [])]
    return dict(id=name, tab_label=f"{tab_label} · {len(data)}", tabline=tabline, headline=headline,
                lede=(f"{len(data)} concept-level ways for the same two-arm robot to hang {tab_label.lower()} on the voxel "
                      "wall and take them off again, reusing the panel-study interfaces where they carry the load. "
                      "Each is built on the real voxel CAD and checked like the panels; forces are rough estimates."),
                family=("summary", f"boxes_{name}_family"),
                family_alt=f"All {len(data)} {tab_label.lower()} concepts", data=data, criteria=crit, axes=axes,
                axis_label=axl, tax=txf, nums=nm, actions=lambda r: str(sm(r).get("actions", "")),
                check=generic_check_text, group_axis=None, rec=rec,
                rev=lambda r: r["info"].get("reversibility", {}), ruled_out=ruled, prefix=f"{name}-",
                payload=lambda r: ((f_num(sm(r).get("payload_L")), f_num(sm(r).get("payload_pct")))
                                   if sm(r).get("payload_L") is not None else None),
                extra_after_matrix="", extra_top=top, method="", noun="box", score=sc)


def study_score(st, r):
    return st["score"](r) if "score" in st else score(r)


def concept_html(st, r, imgs, vids) -> str:
    e = html.escape
    inf, k = r["info"], r["key"]
    tx = st["tax"](r)
    attrs = " ".join(f'data-{a}="{e(tx[a])}"' for a in st["axes"])
    slides = "".join(
        f'<figure class="slide"><img loading="lazy" src="{imgs[(k, n)]}" alt="{e(r["title"])}: {e(cap)}">'
        f'<figcaption>{e(cap)}</figcaption></figure>' for n, cap in IMG_ORDER if (k, n) in imgs)
    gal = (f'<div class="gal"><button class="nav prev" aria-label="Previous image">‹</button>'
           f'<div class="track" tabindex="0">{slides}</div>'
           f'<button class="nav next" aria-label="Next image">›</button></div>') if slides else ""
    bom_rows = "".join(f'<tr><td>{e(str(b["part"]))}</td><td>{e(str(b["material"]))}</td><td>{e(str(b["kind"]))}</td>'
                       f'<td class="n">{b["qty"]}</td><td class="n">{f_num(b["mass_g"]):.0f}</td></tr>' for b in r.get("bom", []))
    vid = ""
    if k in vids:
        vsrc, vpost, dur = vids[k]
        vid = (f'<figure class="vid"><video controls muted playsinline loop preload="metadata" '
               f'poster="{vpost}" src="{vsrc}" aria-label="{e(r["title"])} install and removal animation"></video>'
               f'<figcaption>Install, then removal {e(dur)} (concept-level animation). Left: the robot; the amber '
               f'marker shows where the close-up is taken, and at the locking step the camera moves in and the '
               f'panel turns see-through. Right: close-up of the fastening element. Red = the mechanism.</figcaption></figure>')
    tags = "".join(f'<span title="{e(st["axis_label"][a])}">{e(tx[a])}</span>' for a in st["axes"])
    rv = st["rev"](r)
    rev_line = (f'<h3>Reversibility ({rv.get("score", "–")}/5)</h3><p>{e(str(rv.get("steps", "")))}. '
                f'Load through the voxel while removing: ~{f_num(rv.get("voxel_load_N")):.0f} N; cycle life {e(str(rv.get("life", "–")))}; '
                f'wears: {e(str(rv.get("wear", "–")).lower())}. Fallback: {e(str(rv.get("fallback", "–")).lower())}.</p>') if rv else ""
    derived = inf.get("derived_from")
    der = (f' · builds on <a href="#{derived.lower()}" data-x="1">{e(derived)}</a>' if derived else "")
    mass = f_num(r.get("mass_g"))
    pv = st.get("payload", lambda r: None)(r)
    pay_meta = f" · clear payload bay {pv[0]:.1f} L ({pv[1]:.0f} % of the envelope)" if pv else ""
    return f"""
<section class="band concept" id="{k.lower()}" {attrs}>
 <div class="ch"><h2>{e(r['title'])}</h2><p class="tag">{e(inf['tagline'])}</p>
  <p class="meta">{e(st['actions'](r))} · ~{round(mass, -1):.0f} g{pay_meta} · score {study_score(st, r):.2f}{der}</p>
  <p class="tags">{tags}</p>
  {f'<p class="meta"><b style="color:var(--red)">{e(str(inf["revision"]).split(":")[0])}</b>:{e(":".join(str(inf["revision"]).split(":")[1:]))} <a href="#fm-{k.lower()}">Failure modes</a></p>' if inf.get("revision") else ''}</div>
 {vid}
 {gal}
 <div class="cols">
  <div><h3>How it works</h3><p>{e(inf['principle'])}</p>
   <h3>Robot sequence: install</h3><ol>{''.join(f'<li>{e(s)}</li>' for s in inf['install'])}</ol>
   <h3>Removal</h3><ul>{''.join(f'<li>{e(s)}</li>' for s in inf['remove'])}</ul>{rev_line}</div>
  <div><h3>Rough sizing (order of magnitude)</h3><p>{e(inf['calc_text'])}</p>
   <h3>Capture range</h3><p>{e(inf['capture'])}</p>
   <div class="pc"><div><h3>For</h3><ul>{''.join(f'<li>{e(s)}</li>' for s in inf['pros'])}</ul></div>
   <div><h3>Against</h3><ul>{''.join(f'<li>{e(s)}</li>' for s in inf['cons'])}</ul></div></div>
   <h3>Variants worth trying</h3><p>{e('; '.join(inf['variants']))}.</p>
   <h3>Bench tests</h3><p>{e('; '.join(inf['tests']))}.</p></div>
 </div>
 <details><summary>Parts list, verification and files</summary>
  <p class="ok">{e(st['check'](r))}.</p>
  <div class="scroll"><table><thead><tr><th>Part</th><th>Material</th><th>Kind</th><th>Qty</th><th>g</th></tr></thead>
  <tbody>{bom_rows}</tbody></table></div>
  <p class="files">STEP in <code>out/{k}/</code>: {e(', '.join(r.get('step', [])))}</p></details>
</section>"""


def study_html(st, imgs, vids) -> str:
    e = html.escape
    D, axes, P = st["data"], st["axes"], st["prefix"]
    tx = st["tax"]
    attrs = lambda r: " ".join(f'data-{a}="{e(tx(r)[a])}"' for a in axes)
    sc = lambda r: study_score(st, r)
    fam = imgs.get(st["family"])
    nums_ = [st["nums"](r) for r in D]
    maxf = max([max(a, b) for a, b, _ in nums_] + [1.0])
    force_rows = "".join(
        f'<div class="fr"><span class="fk">{r["key"]}</span><div class="fb">'
        f'<i class="ins" style="width:{max(100*n[0]/maxf, 0.6):.1f}%"></i>'
        f'<i class="ret" style="width:{100*n[1]/maxf:.1f}%"></i>'
        f'<b>{approx(n[0])} N in · {approx(n[1])} N out<small>{e(n[2])}</small></b>'
        f'</div></div>' for r, n in zip(D, nums_))
    top = f"""<div class="top">
  <div class="shot">{f'<img src="{fam}" alt="{e(st["family_alt"])}">' if fam else ''}</div>
  <div class="panel"><h3 style="margin-top:0">Force the base and lattice must react</h3>
   <p class="key"><i style="background:var(--ins)"></i>push-in to install<i style="background:var(--slate)"></i>pull-off retention</p>
   {force_rows}
   <p class="note">Approximate: good for ranking the options, not for sizing parts. Frame-limited values are capped by the 5 × 5 mm voxel members, not the fastener.</p></div>
 </div>"""
    # concept map: first two axes
    ax = list(axes)
    map_html = ""
    if len(ax) >= 2:
        a1, a2 = ax[0], ax[1]
        cols_v = [v for v in axes[a2] if any(tx(r)[a2] == v for r in D)] if P else list(axes[a2])
        rows_v = [v for v in axes[a1] if any(tx(r)[a1] == v for r in D)] if P else list(axes[a1])
        head = "".join(f'<th scope="col" title="{e(axes[a2].get(v, ""))}">{e(v)}</th>' for v in cols_v)
        rows = ""
        for v1 in rows_v:
            cells = "".join("<td>" + "".join(
                f'<a class="chip" href="#{r["key"].lower()}" title="{e(r["title"])}">{r["key"]}</a>'
                for r in D if tx(r)[a1] == v1 and tx(r)[a2] == v2) + "</td>" for v2 in cols_v)
            rows += f'<tr><th scope="row" title="{e(axes[a1].get(v1, ""))}">{e(v1)}</th>{cells}</tr>'
        map_html = (f'<div class="scroll"><table class="map"><thead><tr><th>{e(st["axis_label"][a1])} ↓ · '
                    f'{e(st["axis_label"][a2])} →</th>{head}</tr></thead><tbody>{rows}</tbody></table></div>')
    tax_rows = "".join(f'<tr {attrs(r)}><td><a href="#{r["key"].lower()}">{e(r["title"])}</a></td>' +
                       "".join(f"<td>{e(tx(r)[a])}</td>" for a in axes) + "</tr>" for r in D)
    legend = "".join(f"<div><h3>{e(st['axis_label'][a])}</h3><ul>" +
                     "".join(f"<li><b>{e(v)}</b>: {e(d)}</li>" for v, d in vals.items()) + "</ul></div>"
                     for a, vals in axes.items())
    selects = "".join(
        f'<label>{e(st["axis_label"][a])}<select data-axis="{a}" id="{P}f-{a}"><option value="">All</option>' +
        "".join(f'<option>{e(v)}</option>' for v in vals if any(tx(r)[a] == v for r in D)) +
        "</select></label>" for a, vals in axes.items())
    crit_inputs = "".join(
        f'<label class="w"><span>{e(lab)}</span><input type="range" min="0" max="5" step="1" '
        f'value="{w}" data-k="{k}" id="{P}w-{k}"><output>{w}</output></label>' for k, lab, w in st["criteria"])
    matrix_head = "".join(f"<th>{r['key']}</th>" for r in D)
    matrix_rows = "".join(
        f"<tr><td>{e(lab)}</td>" + "".join(f'<td class="n">{r["info"]["ratings"].get(k, "–")}</td>' for r in D) + "</tr>"
        for k, lab, _ in st["criteria"])
    cat = lambda r: " · ".join(tx(r)[a] for a in ax[:2])
    stack_of = lambda r: (r.get("stack") or {}).get("thickness_mm") or (r.get("info", {}).get("summary", {}) or {}).get("stack_mm")
    has_stack = any(stack_of(r) for r in D)
    stack_td = (lambda r: f'<td class="n">{f_num(stack_of(r)):.0f}</td>' if stack_of(r) else '<td class="n">–</td>') \
        if has_stack else (lambda r: "")
    pay = st.get("payload")
    has_pay = bool(pay) and any(pay(r) for r in D)
    pay_td = (lambda r: f'<td class="n">{pay(r)[0]:.1f} L · {pay(r)[1]:.0f} %</td>' if pay(r) else '<td class="n">–</td>') \
        if has_pay else (lambda r: "")
    glance = "".join(
        f'<tr {attrs(r)}><td><a href="#{r["key"].lower()}">{e(r["title"])}</a></td><td>{e(cat(r))}</td>'
        f'<td>{e(st["actions"](r))}</td><td class="n">{approx(n[0])}</td><td class="n">{approx(n[1])}{e(n[2])}</td>'
        f'{pay_td(r)}{stack_td(r)}<td class="n">~{round(f_num(r.get("mass_g")), -1):.0f}</td><td class="n">{sc(r):.2f}</td>'
        f'<td>{"✔ pass" if r.get("checks", {}).get("pass") else "✖ check"}</td></tr>' for r, n in zip(D, nums_))
    rv_sorted = sorted(D, key=lambda r: (-f_num(st["rev"](r).get("score")), f_num(st["rev"](r).get("voxel_load_N"))))
    rev_rows = "".join(
        f'<tr {attrs(r)}><td><a href="#{r["key"].lower()}">{e(r["title"])}</a></td>'
        f'<td>{e(str(st["rev"](r).get("steps", "")))}</td><td class="n">{e(str(st["rev"](r).get("actions", "")))}</td>'
        f'<td class="n">~{f_num(st["rev"](r).get("voxel_load_N")):.0f}</td><td>{e(str(st["rev"](r).get("life", "")))}</td>'
        f'<td>{e(str(st["rev"](r).get("wear", "")))}</td><td>{e(str(st["rev"](r).get("verify", "")))}</td>'
        f'<td>{e(str(st["rev"](r).get("fallback", "")))}</td><td class="n"><b>{e(str(st["rev"](r).get("score", "")))}</b></td></tr>'
        for r in rv_sorted)
    nrev5 = sum(1 for r in D if f_num(st["rev"](r).get("score")) >= 5)
    npull = sum(1 for r in D if f_num(st["rev"](r).get("voxel_load_N")) >= 50)
    ruled = "".join(f"<li><b>{e(a)}</b>: {e(b)}</li>" for a, b in st["ruled_out"])
    rev_html = f"""<section class="band" id="{P}rev"><h2>Reversibility: what it costs to take it off again</h2>
 <p>{nrev5} of {len(D)} concepts come off with no load through the voxel and nothing that wears; {npull} put 50 N or more through the voxel frame every time they are removed. Each concept was scored on robot-only removal, load through the voxel, wear and cycle life, and that score is the reversibility row of the decision matrix.</p>
 <div class="scroll"><table class="stack rev"><thead><tr><th>Concept</th><th>Removal by the robot</th><th class="n">Actions</th><th class="n">Voxel load N</th><th>Cycle life (est.)</th><th>What wears</th><th>How the robot checks</th><th>Fallback</th><th class="n">Score</th></tr></thead><tbody>{rev_rows}</tbody></table></div>
 {f'<h3>Reversible approaches investigated and set aside</h3><ul>{ruled}</ul>' if ruled else ''}
 <p class="note">5 = robot-only, ~0 N through the voxel, nothing wears; 4 = low load but a wear part or a dependency (battery, air, tool); 3 = pull-off through stiff nodes; 2 = pull-off through slender members or wearing plastic; 1 = not robot-removable.</p>
</section>"""
    # concept sections
    sections = []
    ga = st["group_axis"]
    if ga:
        for gv in (group_order() if ga == "actuation" else list(axes[ga])):
            members = [r for r in D if tx(r)[ga] == gv]
            if not members:
                continue
            sections.append(f'<section class="band grp" data-axis="{ga}" data-group="{e(gv)}"><h2>{e(gv)}</h2>'
                            f'<p>{e(axes[ga][gv])} {len(members)} concept{"s" if len(members) > 1 else ""}: '
                            f'{", ".join(r["key"] for r in members)}.</p></section>')
            sections += [concept_html(st, r, imgs, vids) for r in members]
    else:
        sections = [concept_html(st, r, imgs, vids) for r in D]
    nav = (f'<nav class="scroll" aria-label="Sections"><a href="#{P}map">Categories</a><a href="#{P}matrix">Decision matrix</a>'
           f'<a href="#{P}rev">Reversibility</a>' + st.get("nav_extra", "") + ('<a href="#grasp">Grasp key</a><a href="#voxel">Voxel interface</a>' if not P else '') +
           "".join(f'<a href="#{r["key"].lower()}">{r["key"]} {e(r["info"]["short"])}</a>' for r in D) +
           ('<a href="#method">Method</a>' if not P else '') + '</nav>')
    return f"""
<header class="band">
 <span class="tab">{e(st['tabline'])}</span>
 <h1>{e(st['headline'])}</h1>
 <p class="lede">{e(st['lede'])}</p>
 {top}
</header>
{nav}
{st['extra_top']}
<section class="band" id="{P}map"><h2>How the concepts group</h2>
 <p>Every concept is tagged on independent axes. The map crosses the first two: what the robot has to do (rows) and what holds it on (columns). Empty cells are combinations nobody has explored yet.</p>
 {map_html}
 <h3>Filter by category</h3>
 <div class="filters">{selects}<button type="button" class="f-reset">Show all</button><span class="count"></span></div>
 <div class="scroll"><table class="stack tax"><thead><tr><th>Concept</th>{''.join(f'<th>{e(st["axis_label"][a])}</th>' for a in axes)}</tr></thead><tbody>{tax_rows}</tbody></table></div>
 <details><summary>What each category means</summary><div class="pc">{legend}</div></details>
</section>
<section class="band" id="{P}matrix"><h2>Decision matrix</h2>
 <p>Ratings are 1–5 engineering judgements backed by the numbers here; the default weights favour a mobile platform (low force, few robot actions) and reversible removal. Move the sliders to re-weight. Your weights are not saved.</p>
 <div class="mx"><div>{crit_inputs}<div class="rank"></div></div>
 <div class="scroll"><table><thead><tr><th>Criterion</th>{matrix_head}</tr></thead><tbody>{matrix_rows}</tbody></table></div></div>
 <h3>At a glance</h3>
 <div class="scroll"><table class="stack glance"><thead><tr><th>Concept</th><th>Category</th><th>Robot actions</th><th class="n">Push-in N</th><th class="n">Retention N</th>{'<th class="n">Clear payload bay</th>' if has_pay else ''}{'<th class="n">Stack mm</th>' if has_stack else ''}<th class="n">Mass g</th><th class="n">Score</th><th>Geometry checks</th></tr></thead><tbody>{glance}</tbody></table></div>
 <h3>Recommendation</h3>{st['rec']}
</section>
{rev_html}
{st['extra_after_matrix']}
{''.join(sections)}
{st['method']}"""


def all_studies() -> list[dict]:
    import report_round2
    r2 = report_round2.study(f_num, DATA)
    out = ([r2] if r2 else []) + [panel_study()]
    if __import__("os").environ.get("PANELS_ONLY"):          # publish panels before the box studies land
        return out
    for name, lab, line in (("single", "Single-voxel boxes", "Voxel outfitting · single-voxel box mounting"),
                            ("multi", "2×3 boxes", "Voxel outfitting · multi-voxel (2×3) box mounting")):
        st = box_study(name, lab, line)
        if st and name not in __import__("os").environ.get("SKIP_STUDIES", "").split(","):
            out.append(st)
    return out


def write_html():
    studies = all_studies()
    imgs = export_images(studies)
    vids = export_videos(OUT / "report" / "vid", studies)
    e = html.escape
    from failure.report_tab import CSS as FM_CSS, failure_tab_html
    fm = failure_tab_html(imgs)
    from grasp_tab import CSS as GV_CSS, grasp_tab_html
    gv = grasp_tab_html(web_encode, OUT / "report" / "vid")
    tablist = ([(s["id"], s["tab_label"]) for s in studies] + ([("failure", "Failure modes")] if fm else [])
               + ([("grasp", "Grasp validation")] if gv else []))
    tabs = "".join(f'<button role="tab" type="button" id="t-{i_}" data-tab="{i_}" aria-controls="tab-{i_}" '
                   f'aria-selected="{"true" if i == 0 else "false"}">{e(lab)}</button>' for i, (i_, lab) in enumerate(tablist))
    panels = "".join(f'<div class="tabpanel" role="tabpanel" id="tab-{s["id"]}" aria-labelledby="t-{s["id"]}"'
                     f'{"" if i == 0 else " hidden"}>{study_html(s, imgs, vids)}</div>' for i, s in enumerate(studies))
    if fm:
        panels += f'<div class="tabpanel" role="tabpanel" id="tab-failure" aria-labelledby="t-failure" hidden>{fm}</div>'
    if gv:
        panels += f'<div class="tabpanel" role="tabpanel" id="tab-grasp" aria-labelledby="t-grasp" hidden>{gv}</div>'
    panels = panels.replace("__IMG_summary_voxel_face__", imgs.get(("summary", "voxel_face"), ""))
    panels = panels.replace("__IMG_summary_grasp_key__", imgs.get(("summary", "grasp_key"), ""))
    for n_ in ("r2_architecture", "r2_rd_wall"):
        panels = panels.replace(f"__IMG_summary_{n_}__", imgs.get(("summary", n_), ""))
    slides = "".join(f'<figure class="slide"><img loading="lazy" src="{imgs[("summary", "closeup_" + n)]}" alt="{e(cap)}">'
                     f'<figcaption>{e(cap)}</figcaption></figure>' for n, cap in CLOSEUPS if ("summary", "closeup_" + n) in imgs)
    panels = panels.replace("__CLOSEUP_SLIDES__", slides)
    sd = {s["id"]: dict(R={r["key"]: r["info"]["ratings"] for r in s["data"]},
                        T={r["key"]: r["info"]["short"] for r in s["data"]}, N=len(s["data"])) for s in studies}
    js = PAGE_JS.replace("__SD__", json.dumps(sd))
    doc = f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Panel fastening study</title>
<meta name="claude:search" content="Engineering design review and down-select of ways to fasten sheet-metal cladding panels that form a wall, and modular boxes (one voxel, and 2 × 3 voxels: 3 wide × 2 high) to an open-lattice cuboctahedral voxel with two robot arms and parallel grippers, with emphasis on reversible robotic removal. A first tab holds the round-2 down-select (screening rules, a shared frame with alignment petals, flat-face variants, an SMA evidence note and eight new designs); then tabs for panels, single-voxel boxes and 2x3 boxes; each has a concept map, filters, CAD renders, install-and-removal videos, robot sequences, rough force estimates, a reversibility audit and an adjustable weighted decision matrix, plus a failure-modes tab: an FMEA heat map across every design, shared failure families and a before/after redesign round, and a grasp-validation tab: contact-dynamics simulations of the gripper holding each design under far-corner loads, old versus new grasp, and installs of the top five. Reads like a design-review board or trade study.">
{FONTS}
<style>
/* VOICE: engineering design review - findings first, then evidence, calm and exact.
   IDEA: a design-review board with one tab per problem (panels, single-voxel boxes, 1x2 boxes); categories first, then one sheet per option.
   PICTURE: all the concepts installed on a voxel block, plus the force chart.
   COLOUR and TYPE: white ground, ink, red tab, slate data; Source Serif 4 headings, Inter text.
   LAYOUT: tab bar; headline across; picture + forces; concept map; matrix; reversibility; concept bands. */
{CSS}{FM_CSS if fm else ""}{GV_CSS if gv else ""}
</style>{STACK_JS}</head><body>
<div class="tabbar" role="tablist" aria-label="Study">{tabs}</div>
{panels}
<script>{js}</script>
</body></html>"""
    (OUT / "report" / "index.html").write_text(doc)


VIDEO_CSS = """
:root{color-scheme:light dark;--bg:light-dark(#ffffff,#10191e);--ink:light-dark(#121212,#e9eef1);--mute:light-dark(#4b5560,#a9b6bf);--rule:light-dark(#d5dde2,#2a3b45);--red:#e3120b;--slate:light-dark(#2e6f8e,#6fb3d2)}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Inter,system-ui,sans-serif;overflow-x:clip}
.band{padding:clamp(20px,4vw,48px) max(4vw,14px);max-width:1340px;margin:0 auto}
.tab{display:inline-block;background:var(--red);color:#fff;font-weight:600;font-size:14px;padding:4px 10px;margin-bottom:12px}
h1{font-family:"Source Serif 4",Georgia,serif;font-weight:600;font-size:clamp(28px,4vw,44px);line-height:1.08;margin:0 0 8px;text-wrap:balance}
h2{font-family:"Source Serif 4",Georgia,serif;font-weight:600;font-size:20px;line-height:1.2;margin:0}
h3{font-family:"Source Serif 4",Georgia,serif;font-weight:600;font-size:24px;margin:28px 0 2px;border-top:3px solid var(--red);padding-top:10px}
.gd{color:var(--mute);margin:0 0 14px}.lede{color:var(--mute);max-width:72ch;margin:0}
.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:22px}
.card{margin:0;border:1px solid var(--rule);border-radius:8px;overflow:hidden;background:var(--bg)}
video{display:block;width:100%;height:auto;aspect-ratio:1600/912;background:#fff}
.meta{padding:12px 14px 14px}.row{display:flex;justify-content:space-between;gap:10px;align-items:baseline;flex-wrap:wrap}
.dur{font-size:13px;color:var(--slate);white-space:nowrap;font-weight:600}
.meta p{margin:4px 0 0;font-size:15px;color:var(--mute)}.meta .cat{font-size:13px}
a{color:var(--slate)}.foot{font-size:14px;color:var(--mute)}
.study{font-size:clamp(24px,3vw,32px);margin:36px 0 0}.jump{display:flex;gap:16px;flex-wrap:wrap;margin-top:14px}
.jump a{font-weight:600;text-decoration:none;min-height:44px;display:inline-flex;align-items:center}
@media(max-width:820px){.grid{grid-template-columns:minmax(0,1fr)}}
"""


def write_videos_page():
    d = OUT / "videos_page"
    studies = all_studies()
    vids = export_videos(d / "vid", studies)
    e = html.escape

    def card(st, r):
        tx = st["tax"](r)
        ax = list(st["axes"])
        return (f'<figure class="card" id="{r["key"].lower()}"><video controls muted playsinline preload="metadata" '
                f'poster="{vids[r["key"]][1]}" src="{vids[r["key"]][0]}" aria-label="{e(r["title"])} install and removal animation"></video>'
                f'<figcaption class="meta"><div class="row"><h2>{e(r["title"])}</h2><span class="dur">{e(vids[r["key"]][2])}</span></div>'
                f'<p>{e(r["info"]["tagline"])}</p><p class="cat">{" · ".join(e(tx[a]) for a in ax[1:3])}</p></figcaption></figure>')
    blocks, nav, n = "", "", 0
    films = sorted((OUT / "top5" / "videos").glob("*.mp4"))
    if films:
        (d / "vid").mkdir(parents=True, exist_ok=True)
        fc = ""
        for f in films:
            shutil.copy2(f, d / "vid" / f"top5_{f.name}")
            rank, key = f.stem.split("_")[:2]
            fc += (f'<figure class="card" id="film-{key.lower()}"><video controls muted playsinline preload="metadata" '
                   f'src="vid/top5_{f.name}" aria-label="{e(key)} standalone film"></video><figcaption class="meta">'
                   f'<div class="row"><h2>#{rank} · {e(key)}</h2><span class="dur">{e(video_duration(f))}</span></div>'
                   f'<p>{e(f.stem.split("_", 2)[2].replace("-", " ").replace("_", ", "))}</p></figcaption></figure>')
        nav += '<a href="#v-top5">Top five films</a>'
        blocks += ('<section id="v-top5"><h2 class="study">Top five: standalone films</h2><p class="gd">One film per Round 2 '
                   'finalist: design stills, the peg-lock grasp, the install + removal animation with its mechanism '
                   'close-up, two Newton contact-dynamics checks (the grasp under a corner load, old vs new; the install '
                   'carried by fingertip contact only), the lunar mobile-manipulator demo (with an X-ray and section inset of the mechanism as it locks) and a results card.</p>'
                   f'<div class="grid">{fc}</div></section>')
    for st in studies:
        members = [r for r in st["data"] if r["key"] in vids]
        if not members:
            continue
        n += len(members)
        nav += f'<a href="#v-{st["id"]}">{e(st["tab_label"])}</a>'
        blocks += f'<section id="v-{st["id"]}"><h2 class="study">{e(st["tab_label"].split(" · ")[0])}</h2>'
        if st["group_axis"] == "actuation":
            for act in group_order():
                grp = [r for r in members if st["tax"](r)["actuation"] == act]
                if grp:
                    blocks += (f'<h3>{e(act)}</h3><p class="gd">{e(AXES["actuation"][act])}</p>'
                               f'<div class="grid">{"".join(card(st, r) for r in grp)}</div>')
        else:
            blocks += f'<p class="gd">{e(st["lede"])}</p><div class="grid">{"".join(card(st, r) for r in members)}</div>'
        blocks += "</section>"
    doc = f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Panel assembly videos</title>
<meta name="claude:search" content="A gallery of short animations showing robot arms with parallel grippers mounting, then removing, sheet-metal panels and modular boxes on an open-lattice cube structure, one per fastening concept. Sections for panels (grouped by what the robot has to do), single-voxel boxes and 2x3 boxes. Each card has a video player with a split view of the robot motion and a close-up of the latch, snap, cam, bladder or hook. Works like a video playlist or media gallery.">
{FONTS}
<style>
/* VOICE: plain, calm playlist of engineering animations.
   IDEA: a screening reel: panels grouped by robot actuation, then the two box studies.
   PICTURE: the videos themselves, large.
   COLOUR and TYPE: white ground, ink, red tab, slate meta; Source Serif 4 titles, Inter text.
   LAYOUT: jump links; one column on phones, two on wide screens. */
{VIDEO_CSS}
</style></head><body>
<header class="band">
 <span class="tab">Voxel outfitting · fastening studies</span>
 <h1>Install and removal videos</h1>
 <p class="lede">{n} concept-level animations of two KUKA iiwa 14 arms with Robotiq 2F-85 grippers mounting panels and modular boxes on Hex Box voxels, then taking them off again. Each video shows the robot on the left and a close-up of the fastening element on the right. The amber plane or outline on the left marks where the close-up is taken. The fastening mechanism is red in both views. At the locking step, and again at release, the left camera moves in on the mechanism and the panel or box turns see-through.</p>
 <nav class="jump">{nav}</nav>
</header>
<main class="band" style="padding-top:0">{blocks}
 <p class="foot">Approximate geometry and simplified robot models; flexing parts move by roughly what the voxel geometry demands, not by a physics simulation. Full write-up with categories, renders, reversibility and scoring: <a href="{REPORT_URL}">Panel fastening study</a>.</p>
</main>
</body></html>"""
    (d / "index.html").write_text(doc)


if __name__ == "__main__":
    write_markdown()
    write_xlsx()
    write_html()
    write_videos_page()
    for st in [x for x in all_studies() if x["id"] != "panels"]:
        print(f"  tab {st['id']}: {len(st['data'])} concepts")
    print("wrote comparison.md, Panel_Fastening_Comparison.xlsx, report/index.html, videos_page/index.html")
    for g in ranked_groups():
        for r in g:
            print(f"  {r['key']:>4} {score(r):.3f}  {ASSIGN[r['key']]['actuation']:<28} {ASSIGN[r['key']]['retention']}")
