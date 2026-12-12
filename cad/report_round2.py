"""Round 2 tab of the report: the down-select after the 2026-12-09 design review (R-series panels).
Reads out/round2.json + out/round2_study.json (written by build_round2.py)."""
from __future__ import annotations

import html
import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "out"
e = html.escape

AXES = {
    "actuation": {
        "Grasp = actuation: wrist twist": "The carrying grasp turns about the panel's centre of mass to lock (one arm).",
        "Grasp = actuation: squeeze": "Closing the gripper on two tabs unlocks; opening it locks. The grasp point does not move.",
        "Hold + actuate (second arm)": "Arm 1 holds a fixed key; arm 2 operates the lock at or near the fastening points.",
        "Push only (powered release)": "A plain push locks; a current pulse through the grasp releases.",
    },
    "face": {"Keys on the face": "Grasp and actuation keys stand 12 mm proud of the skin.",
             "Flat face (RD)": "Reduced dimension: corners cut back, every robot feature flush in a corner pocket."},
    "retention": {
        "Cam-driven dogs (positive both ways)": "A cam drives the dogs out and back in; no spring involved.",
        "Spring dogs, rigid in the load direction": "Springs only hold the dogs out; the load presses their flat tops on the boss.",
        "Bevelled spring dogs, rigid in the load direction": "As above, with a lead bevel so the push cams them in.",
    },
    "input": {},
}
AXIS_LABEL = {"actuation": "Robot actuation", "face": "Face", "retention": "Retention", "input": "Robot input"}
MARK = {"pass": "✔", "partly": "◐", "fail": "✖"}
SHORT = {"load": "Bosses only", "rigid": "Rigid", "posed": "Well-posed", "reg": "4 points", "rev": "Reversible"}
SOURCES = [
    ("EBAD (Ensign-Bickford): TiNi™ SMA pin pullers and hold-down release mechanisms, 30+ years in aerospace use",
     "https://ebad.com/tini-mechanisms/"),
    ("EBAD TiNi pin puller data sheet (SMA wire releases a latch; resettable; satellite deployments and launch locks)",
     "https://www.ebad.com/wp-content/uploads/2022/04/TiNi_Pin_Puller_released_3-18-22.pdf"),
    ("NASA NTRS: Frangibolt SMA release (flew on Clementine, 1994)", "https://ntrs.nasa.gov/citations/19920015825"),
    ("NASA Glenn: SMA retention/release and hinge mechanisms flown on the ALBus CubeSat",
     "https://technology.nasa.gov/patent/LEW-TOPS-135"),
    ("NASA NTRS: ALBus deployable arrays with a two-stage SMA pin-puller (testable and resettable before flight)",
     "https://ntrs.nasa.gov/api/citations/20180003332/downloads/20180003332.pdf"),
    ("Utah State SmallSat 2017: SMA actuators as an alternative to burn wires (and their pitfalls)",
     "https://digitalcommons.usu.edu/smallsat/2017/Alternates/7"),
]


def load():
    recs, stf = OUT / "round2.json", OUT / "round2_study.json"
    if not recs.exists() or not stf.exists():
        return None
    return json.loads(recs.read_text()), json.loads(stf.read_text())


def study(f_num, panel_data) -> dict | None:
    got = load()
    if not got:
        return None
    data, st = got
    crit = [(c["key"], c["label"], c["weight"]) for c in st["criteria"]]
    W = sum(w for *_, w in crit)
    sc = lambda r: sum(f_num(r["info"]["ratings"].get(k)) * w for k, _, w in crit) / W
    for r in data:                                    # cross-tab link to the round-1 concept it builds on
        r["info"]["derived_from"] = r["info"]["derived_from"].split()[0]
    axes = {a: dict(v) for a, v in AXES.items()}
    axes["input"] = {r["info"]["taxonomy"]["input"]: "" for r in data}
    tx = lambda r: {a: r["info"]["taxonomy"][a] for a in axes}
    R = {r["key"]: r for r in data}
    rk = sorted(data, key=sc, reverse=True)
    sh = {r["key"]: r["info"]["short"] for r in panel_data}

    # ---- the review's rules and the screen of round 1
    rules = st["rules"]
    rule_li = "".join(f"<li><b>{e(x['label'])}.</b> {e(x['text'])}</li>" for x in rules)
    rows = ""
    for k, v in st["screen"].items():
        cells = "".join(f'<td class="v" title="{e(x["label"])}: {v["verdicts"][i]}">{MARK[v["verdicts"][i]]}</td>'
                        for i, x in enumerate(rules))
        out = v["outcome"]
        strong = out.startswith(("Carried", "Re-based", "Merged", "Folded"))
        rows += (f'<tr><td><a href="#{k.lower()}">{k}</a> {e(sh.get(k, ""))}</td>{cells}'
                 f'<td>{"<b>" if strong else ""}{e(out)}{"</b>" if strong else ""}</td><td>{e(v["note"])}</td></tr>')
    surv = st["survivors"]
    n_load = sum(1 for v in st["screen"].values() if v["verdicts"][0] == "fail")
    screen_html = f"""<section class="band" id="r2-review"><h2>What the review changed</h2>
 <div class="cols"><div>
 <p>Round 1 explored 26 ways to fasten a panel. The review set five rules for the down-select:</p>
 <ol>{rule_li}</ol></div>
 <div><h3>And three directions for the designs</h3>
 <ul><li><b>Families to keep:</b> C19's grasp = actuation (centre twist); hold at the centre and actuate at each fastening point (C6's two arms, with C19's bore cams); squeeze to actuate (C15, from C7); and, my call, the SMA release (C20).</li>
 <li><b>A Soll-E-inspired back frame with alignment petals</b> on every design, as in the design package's gripper panels.</li>
 <li><b>A reduced-dimension (flat-face) variant</b> of every design: nothing on the face, robot features reached between neighbouring panels, as in the package's Reduced_Dimension_Active_Gripper_Panel.</li>
 <li>Voxel-centred placement (four bosses, one per side) over seam-centred (two shared bosses).</li></ul>
 <p class="note">The review message ended mid-sentence ("C19 for grasping point = actuation point"); the rest of the list is read from the paragraphs above it.</p></div></div>
 <h3>Screening the 26 round-1 concepts</h3>
 <p>{n_load} of 26 load the voxel's bars or struts and fail the first rule outright. {len(surv)} pass every rule ({", ".join(surv)}); C24 and C25 fail only on registration. Each kept family became one Round 2 design, plus its flat-face variant.</p>
 <style>table.screen td.v,table.screen th.v{{text-align:center;white-space:nowrap;width:1%}}table.screen td:first-child{{min-width:14ch}}table.screen td:last-child{{min-width:30ch}}</style>
 <div class="scroll"><table class="screen"><thead><tr><th>Concept</th>{"".join(f'<th class="v" title="{e(x["text"])}">{e(SHORT[x["key"]])}</th>' for x in rules)}<th>Outcome</th><th>Why</th></tr></thead><tbody>{rows}</tbody></table></div>
 <p class="note">✔ pass · ◐ partly · ✖ fail. "Partly" on the posed rule means a centre twist: acceptable, because its axis passes through the panel's centre of mass, so gravity puts no torque on it.</p>
</section>"""

    arch_html = f"""<section class="band" id="r2-arch"><h2>One architecture under every Round 2 design</h2>
 <div class="mx"><div class="shot"><img src="__IMG_summary_r2_architecture__" alt="Exploded Round 2 panel: flat skin, standoff posts, cables, a Soll-E-style back frame with four alignment petals, four bore pins with dogs and four feet on the boss tops" loading="lazy"></div>
 <div><ul>
 <li><b>Back frame.</b> One 4 mm waterjet-cut 6061 plate: a rim, a hub ring and spokes, as in the package's Soll-E panels, but with its four axial spokes ending on pads over the four bosses. Every mechanism is mounted on it.</li>
 <li><b>Alignment petals.</b> Four PETG leaves on the face diagonals reach 50 mm into the open face window: a 45° funnel, then a straight section 2.5 mm inside the window edge. They steer out about ±27 mm of approach error from a coarse, vision-only approach and bring the panel to ±2.5 mm before the bore pins touch the bosses (rev C; the first, single-cone petals let 10–16 mm errors stall the pins on the boss rims in the contact simulation). Once the panel is seated they touch nothing.</li>
 <li><b>Bore pins: the only load path.</b> One round datum pin, one diamond pin and two relieved pins locate the panel in the bores to ±0.2 mm without over-constraint. Dogs under the boss end faces hold it on, exactly where a screw's nut would bear.</li>
 <li><b>Feet on the boss tops only.</b> The checks push each panel 0.3 mm further into the voxel: only the four Ø23 feet touch it. No bar or strut is loaded by any Round 2 design.</li>
 <li><b>Skin.</b> A flat 2 mm cover on standoff posts; it carries nothing, so it can be anything (a radiator, a sensor plate, a solar cell).</li>
 <li><b>Stack.</b> Feet 0–4 mm, frame 4–8, mechanism bay 8–18, skin 18–20; petals and pins below the face.</li></ul></div></div>
</section>"""

    rd = R.get("R2-RD", data[0])
    rd_html = f"""<section class="band" id="r2-rd"><h2>Flat-face (reduced-dimension) variants</h2>
 <div class="mx"><div class="shot"><img src="__IMG_summary_r2_rd_wall__" alt="A 3 by 3 wall of flat-face R2-RD panels with keys flush in the corner pockets between neighbours" loading="lazy"></div>
 <div><ul>
 <li><b>Corner pockets.</b> Each skin has its corners cut back by 90 mm legs from the cell corner (about 9 % of the face), as in the package's reduced-dimension panel. Where four panels meet, the pockets form one open diamond.</li>
 <li><b>Flush keys.</b> Hold, drive, squeeze and contact keys sit in the pockets with their tops flush with the skin. Their grip faces are perpendicular to the panel, so the 2F-85 reaches down between the neighbours.</li>
 <li><b>Why corners and not notches over the bores.</b> The 2F-85's inner fingers are about 58 mm across at fingertip height, so a flush key over a bore needs a ~35 mm notch (another ~13 % of the face). Corner pockets serve two bores each: R2-RD's corner keys lock the two cams beside them through short parallel links.</li>
 <li><b>Checked against neighbours.</b> The gripper's fingers, at every grasp and through each 90° turn, clear the panel's own skin and the skins and keys of all eight installed neighbours.</li>
 <li><b>What changes for grasp = actuation.</b> A twist at the centre is free of gravity torque; at a corner it is not (~3 N·m on a vertical wall). So R1-RD splits hold and actuate between two arms, while R3-RD keeps one arm, because a squeeze does not move the grasp point.</li></ul></div></div>
</section>"""

    src_li = "".join(f'<li><a href="{u}">{e(t)}</a></li>' for t, u in SOURCES)
    sma_html = f"""<section class="band" id="r2-sma"><h2>Is an SMA release accepted practice?</h2>
 <div class="cols"><div>
 <p><b>Yes, for release and hold-down mechanisms.</b> Shape-memory-alloy pin pullers and hold-down releases are catalogue flight hardware: TiNi pin pullers (now sold by Ensign-Bickford) have been in aerospace use for over 30 years, the Frangibolt SMA release flew on Clementine in 1994, and NASA's ALBus CubeSat flew SMA retention, release and hinge mechanisms. They replace pyrotechnics and burn wires because they can be tested and reset before flight, which is exactly the property a robot-removable panel needs.</p>
 <p><b>Decision: keep R4 in the study, ranked last, not in the first build.</b> It is the only family with a push-only install and no actuation input to hold, and its release can only come through a robot grasp. But it adds things the purely mechanical families do not need: contact fingertips and a current source on the arm, ~40 N of push, and thermal limits.</p></div>
 <div><h3>Caveats that drive that ranking</h3><ul>
 <li>Common NiTi wires transform at roughly 70–90 °C. A sunlit site (lunar day) or a hot bay can trigger them, so a hot site needs a high-temperature alloy (NiTiHf) or a shade.</li>
 <li>The wire must cool for seconds before the dogs can re-latch; in vacuum it can overheat unless the current is pulsed (Utah State SmallSat notes).</li>
 <li>A mechanical override (kept from C20 rev B) covers a failed pulse.</li></ul>
 <h3>Sources</h3><ul class="note">{src_li}</ul></div></div>
</section>"""

    top3 = rk[:3]
    rec = (f"<p><b>Down-select: carry three families into prototyping, and keep the fourth on paper.</b></p><ol>"
           f"<li><b>R3 / R3-RD, squeeze-release bore pins</b> ({sc(R['R3']):.2f} / {sc(R['R3-RD']):.2f}). One arm, and "
           "the carrying grasp is the lock: the tabs close symmetrically, so the panel never moves in the gripper. "
           "The dogs are spring-held but rigid in the load direction. Its flat-face version keeps one arm.</li>"
           f"<li><b>R2 / R2-RD, hold + turn bore cams</b> ({sc(R['R2']):.2f} / {sc(R['R2-RD']):.2f}). Two arms; the "
           "simplest and most robust mechanism (R2: one cam per bore, no linkage). R2-RD scores highest of all: flat face, "
           "two turns, short links.</li>"
           f"<li><b>R1, hub-twist bore cams</b> ({sc(R['R1']):.2f}). C19's one-arm, one-twist lock, now hidden inside the "
           f"frame. Prefer the standard version: its flat-face version ({sc(R['R1-RD']):.2f}) needs a second arm and the "
           "most linkage, which gives away R1's main advantage.</li></ol>"
           f"<p><b>R4 / R4-RD (SMA release)</b> ({sc(R['R4']):.2f}) stays as the push-only backup (see the SMA section). "
           "<b>Build order:</b> the shared parts first, which are the frame, petals, one bore pin with dogs and a printed "
           "boss: test petal capture from a vision-only approach and the boss-ring pull-out (~300 N estimate). Then the R3 "
           "and R2-RD mechanisms, which reuse those parts.</p>"
           "<p class='note'>Ranking under the default weights: " + ", ".join(f"{r['key']} {sc(r):.2f}" for r in rk) + ".</p>")
    method = """<section class="band" id="r2-method"><h2>Method</h2><ul>
 <li>Same pipeline as round 1: parametric build123d CAD on the real voxel STEP (<code>cad/voxel_panels/r2/</code>), <code>cad/build_round2.py</code> for checks, STEP and renders, <code>cad/animate_round2.py</code> for the videos, and this tab from <code>cad/report_round2.py</code>.</li>
 <li>Checks: no voxel interference when installed; a clear insertion sweep with petals and pins; every dog set bears on a boss end face when pulled 1 mm and none in the open state; only the feet touch the voxel face; and the gripper fingers clear their pockets and neighbours.</li>
 <li>Every video approaches with a deliberate ~15 mm / 3° vision error that the petals steer out.</li>
 <li>Ratings are 1–5 judgements against the review's criteria. The "well-posed" criterion carries a weight of 3: no spring-held DOF carries the panel, and its pose is known when it locks.</li></ul></section>"""

    nm = lambda r: (f_num(r["info"]["summary"].get("push_N")), f_num(r["info"]["summary"].get("retain_N")),
                    r["info"]["summary"].get("force_note", ""))
    return dict(id="round2", tab_label=f"Round 2 · down-select · {len(data)}", tabline="Voxel outfitting · round 2 down-select",
                headline=(f"Round 2: four families that load only the bosses, each on a Soll-E-style frame with alignment "
                          f"petals and a flat-face variant. Squeeze bore pins (R3) and hold + turn cams (R2) lead, "
                          f"with the hub twist (R1) close behind."),
                lede=(f"{len(data)} designs from the review of round 1: the families the review kept (C19, C6 + C19, C15, C20), "
                      "rebuilt on one shared architecture. Every design is checked on the real voxel CAD, has an install-and-removal "
                      "video, and comes in a standard and a reduced-dimension (flat-face) version. Forces are rough estimates."),
                family=("summary", "r2_family"), family_alt="The eight Round 2 designs on a voxel wall, standard on top, flat-face below",
                data=data, criteria=crit, axes=axes, axis_label=AXIS_LABEL, tax=tx, nums=nm,
                actions=lambda r: r["info"]["actions"], check=lambda r: r["checks"]["text"], group_axis=None, rec=rec,
                rev=lambda r: r["info"]["reversibility"], ruled_out=[], prefix="r2-",
                extra_after_matrix=arch_html + rd_html + sma_html, extra_top=screen_html, method=method, noun="panel",
                nav_extra=('<a href="#r2-review">Review + screen</a><a href="#r2-arch">Architecture</a>'
                           '<a href="#r2-rd">Flat-face variants</a><a href="#r2-sma">SMA?</a>'),
                score=sc)
