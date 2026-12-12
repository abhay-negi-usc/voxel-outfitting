"""HTML for the report's 'Grasp validation' tab: the Newton contact-dynamics checks of the grasp (rev B V-rib vs
rev C peg-lock) under far-corner loads for every design, and the install-with-contact runs of the top five.
Data: sim/grasp/results/summary.json (grasp.analyze) and insert_<rev>_<key>.npz (grasp.insert)."""
from __future__ import annotations

import html
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "out"
RES = ROOT / "sim" / "grasp" / "results"
TOP5 = ["R2-RD", "R3-RD", "R1-RD", "R3", "R1"]
e = html.escape

CSS = """
.gv{--s1:#257de0;--s2:#f47230}
@media (prefers-color-scheme: dark){:root:where(:not([data-theme="light"])) .gv{--s1:#338ced;--s2:#e76624}}
:root[data-theme="dark"] .gv{--s1:#338ced;--s2:#e76624}
.gv-top{display:grid;grid-template-columns:minmax(0,1.25fr) minmax(0,1fr);gap:28px;align-items:start;margin-top:18px}
.gv-chart svg{width:100%;height:auto;display:block}.gv-chart text{fill:var(--mute);font:12px Inter,system-ui,sans-serif}
.gv-chart .ax line{stroke:var(--rule);stroke-width:1}.gv-chart .ref{stroke:var(--ink);stroke-width:1.5;stroke-dasharray:4 3}
.gv-chart .ref-t{fill:var(--ink);font-weight:600}.gv-chart .b{fill:var(--s1)}.gv-chart .l{fill:var(--s2);stroke:var(--bg);stroke-width:2}
.gv-chart g.r:hover .b{opacity:.75}.gv-chart g.r:hover text.k{fill:var(--ink);font-weight:600}
.gv-chart .hit{fill:transparent}.gv .key2{display:flex;gap:16px;flex-wrap:wrap;font-size:13px;color:var(--mute);margin:6px 0 8px}
.gv .key2 i{display:inline-block;width:14px;height:10px;border-radius:2px;margin-right:6px;vertical-align:middle}
.gv .key2 i.d{width:10px;height:10px;transform:rotate(45deg);border-radius:1px}
.gv .stat{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px;margin:0 0 14px}
.gv .stat div{border-top:3px solid var(--ink);padding-top:6px}.gv .stat b{display:block;font:600 30px "Source Serif 4",Georgia,serif}
.gv .stat span{font-size:13px;color:var(--mute)}
.gv table.t{font-size:13px;border-collapse:collapse;width:100%}.gv .t th,.gv .t td{padding:5px 8px;border-bottom:1px solid var(--rule);text-align:left;vertical-align:top}
.gv .t td.n{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}.gv .t .ok{color:var(--slate);font-weight:600}.gv .t .bad{color:var(--red);font-weight:600}
.gv .vids{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:18px}.gv .vids figure{margin:0;border:1px solid var(--rule);border-radius:8px;overflow:hidden}
.gv .vids video{display:block;width:100%;height:auto;aspect-ratio:16/9;background:#fff}.gv .vids figcaption{padding:8px 12px;font-size:14px;color:var(--mute)}
.gv .chg{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:18px}.gv .chg div{border-top:3px solid var(--red);padding-top:8px}
.gv .chg h4{font:600 19px "Source Serif 4",Georgia,serif;margin:0 0 4px}.gv .chg p{margin:4px 0;font-size:14px}
@media(max-width:860px){.gv-top,.gv .vids,.gv .chg{grid-template-columns:minmax(0,1fr)}}
"""


def _summary():
    p = RES / "summary.json"
    if not p.exists():
        return None
    d = json.loads(p.read_text())
    return {(r["key"], r["rev"], r["grip_N"]): r for r in d["summary"]}, d["rows"]


def _order(keys):
    pre = {"R": 0, "C": 1, "B": 2, "M": 3}
    return sorted(keys, key=lambda k: (pre[k[0]], int("".join(ch for ch in k[1:].split("-")[0] if ch.isdigit()) or 0), k))


def chart(S, keys) -> str:
    cap = 150.0
    rows = []
    for k in keys:
        b = S.get((k, "B", 100.0))
        if not b:
            continue
        rows.append((k, b["min_F_slip_N"] or cap, b["min_F_lost_N"], b["min_F_slip_N"] is None, b))
    rows.sort(key=lambda r: (r[1], r[2] or 999))
    L, Wp, rh, top = 64, 600, 15, 26
    H = top + rh * len(rows) + 30
    x = lambda v: L + Wp * v / cap
    g = [f'<g class="ax">' + "".join(f'<line x1="{x(v):.1f}" x2="{x(v):.1f}" y1="{top - 6}" y2="{H - 24}"/>'
                                     f'<text x="{x(v):.1f}" y="{H - 8}" text-anchor="middle">{v:.0f} N</text>' for v in (0, 50, 100, 150)) + "</g>"]
    for i, (k, fs, fl, held, b) in enumerate(rows):
        y = top + i * rh
        w = max(x(fs) - L, 2)
        tip = (f"{k}: rev B first slip at {fs:.0f} N on the corner ({b['M_slip_Nm']} N·m), "
               + (f"part lost at {fl:.0f} N" if fl else "not lost by 150 N") if not held else f"{k}: rev B held all cases to 150 N")
        tip += f" · rev C held {S[(k, 'C', 100.0)]['held']}/{S[(k, 'C', 100.0)]['cases']}" if (k, "C", 100.0) in S else ""
        d = (f'<path class="l" d="M{x(fl):.1f} {y + rh / 2 - 6:.1f} l6 6 l-6 6 l-6 -6z"/>' if fl else "")
        g.append(f'<g class="r"><title>{e(tip)}</title><rect class="hit" x="0" y="{y}" width="{L + Wp + 10}" height="{rh}"/>'
                 f'<text class="k" x="{L - 8}" y="{y + rh / 2 + 4:.1f}" text-anchor="end">{e(k)}</text>'
                 f'<path class="b" d="M{L} {y + 2.5} h{w - 4:.1f} a4 4 0 0 1 4 4 v2 a4 4 0 0 1 -4 4 h{-(w - 4):.1f}z"/>{d}</g>')
    g.append(f'<line class="ref" x1="{x(cap):.1f}" x2="{x(cap):.1f}" y1="{top - 14}" y2="{H - 24}"/>'
             f'<text class="ref-t" x="{x(cap) - 4:.1f}" y="{top - 16}" text-anchor="end">rev C: held to the 150 N test cap</text>')
    return (f'<svg viewBox="0 0 {L + Wp + 20} {H}" role="img" aria-label="Corner force at which the rev B grasp first slips, '
            f'per design; rev C held every case to 150 N">{"".join(g)}</svg>')


def insert_rows():
    sys.path.insert(0, str(ROOT / "sim"))
    from grasp.insert_report import report
    out = {}
    for rev in ("C", "B"):
        for k in TOP5:
            f = RES / f"insert_{rev}_{k}.npz"
            if f.exists():
                for r in report(f):
                    out[(k, rev, r["case"])] = r
    return out


def _cell(r):
    if r is None:
        return "<td>–</td>"
    if r["lost"]:
        return '<td class="bad">lost from the grasp</td>'
    if r["seated"]:
        return f'<td><span class="ok">seated</span> · {r["slip_rot_deg"]:.2f}° in the fingers</td>'
    if r.get("stalled"):
        return f'<td>stalled, held ({r["slip_rot_deg"]:.2f}°): back off, retry</td>'
    return f'<td class="bad">not seated ({max(r["feet_z_mm"]):.1f} mm up)</td>'


def _video(src: Path, dest: Path, web_encode) -> str | None:
    if not src.exists():
        return None
    dest.mkdir(parents=True, exist_ok=True)
    w = web_encode(src)
    shutil.copy2(w, dest / src.name)
    return f"vid/{src.name}"


def grasp_tab_html(web_encode=None, vid_dest: Path | None = None) -> str:
    sm = _summary()
    if not sm:
        return ""
    S, _ = sm
    keys = _order({k for k, _, _ in S})
    n = len(keys)
    b = [S[(k, "B", 100.0)] for k in keys if (k, "B", 100.0) in S]
    c = [S[(k, "C", 100.0)] for k in keys if (k, "C", 100.0) in S]
    c20 = [S[(k, "C", 20.0)] for k in keys if (k, "C", 20.0) in S]
    b235 = [S[(k, "B", 235.0)] for k in keys if (k, "B", 235.0) in S]
    b_slip = sorted(r["min_F_slip_N"] for r in b if r["min_F_slip_N"])
    med = b_slip[len(b_slip) // 2] if b_slip else None
    n_lost = sum(1 for r in b if r["lost"])
    c_ok = sum(1 for r in c if r["held"] == r["cases"])
    c20_ok = sum(1 for r in c20 if r["held"] == r["cases"])
    b235_slip = sum(1 for r in b235 if r["min_F_slip_N"])
    title = (f"The old grasp let go under a corner push of {med:.0f} N (median); the peg-lock grasp held every design to the 150 N test cap"
             if med else "Grasp validation")
    # install table
    ins = insert_rows()
    cases = ["nominal", "large offset", "corner strike"]
    trs = ""
    for k in TOP5:
        trs += (f"<tr><th scope=row>{k}</th>" + "".join(_cell(ins.get((k, "C", cs))) for cs in cases)
                + _cell(ins.get((k, "B", "large offset"))).replace("<td>", "<td>").replace("seated</span> ·", "seated</span> (rev B) ·") + "</tr>")
    # videos
    vids = ""
    if web_encode and vid_dest:
        for k in TOP5:
            for kind, cap in (("wrench", "same corner load cycles on the old (left) and new (right) grasp"),
                              ("insert", "install with contact dynamics, carried by fingertip contact only")):
                v = _video(OUT / "sim" / "grasp" / f"{kind}_{k}.mp4", vid_dest, web_encode)
                if v:
                    vids += (f'<figure><video controls muted playsinline preload="metadata" src="{v}" '
                             f'aria-label="{e(k)} {kind} simulation"></video><figcaption><b>{e(k)}</b>: {e(cap)}</figcaption></figure>')
    full = ""
    for k in keys:
        rb, rc, r20, rbx = (S.get((k, "B", 100.0)), S.get((k, "C", 100.0)), S.get((k, "C", 20.0)), S.get((k, "B", 235.0)))
        if not rb:
            continue
        fs = (f'{rb["min_F_slip_N"]:.0f} N · {rb["M_slip_Nm"]:.1f} N·m' if rb["min_F_slip_N"] else "held")
        full += (f"<tr><th scope=row>{k}</th><td class=n>{rb['arms']}</td><td class=n>{rb['r_grip_mm']:.0f}</td>"
                 f"<td class=n>{rb['held']}/{rb['cases']}</td><td class=n>{fs}</td>"
                 f"<td class=n>{'%.0f N' % rb['min_F_lost_N'] if rb['min_F_lost_N'] else '–'}</td>"
                 f"<td class=n>{'%d/%d' % (rbx['held'], rbx['cases']) if rbx else '–'}</td>"
                 f"<td class=n>{'%d/%d' % (rc['held'], rc['cases']) if rc else '–'}</td>"
                 f"<td class=n>{'%d/%d' % (r20['held'], r20['cases']) if r20 else '–'}</td>"
                 f"<td class=n>{rc['max_peak_rot_deg']:.1f}°</td></tr>" if rc else "")
    return f"""<div class="gv"><section class="band"><span class="tab">Grasp validation</span>
 <h1>{e(title)}</h1>
 <p class="lede">Review comment: a 300 mm panel held by a small, largely friction-held key slips out of the gripper when
 something pushes on its far corner, because the long lever turns a small force into a large moment. Every design was
 checked in a contact-dynamics simulation (Newton 1.8 + MuJoCo-Warp on the lab GPU PC). The part hangs in the 2F-85
 fingertips by contact only, at lunar gravity. Load–unload cycles of 10, 20, … 150 N are applied at each corner where the
 part meets the wall (normal to the wall) and tangentially at the farthest corner. Slip counts only if it remains after
 the load comes off, so contact compliance is not mistaken for slip.</p>
 <div class="gv-top">
  <div class="gv-chart"><h3 style="margin-top:0">Corner force at which the old (rev B) grasp first slips, per design</h3>
   <p class="key2"><span><i style="background:var(--s1)"></i>rev B first slip (100 N grip)</span><span><i class="d" style="background:var(--s2)"></i>rev B part lost</span><span>dashed line: rev C held every case to 150 N</span></p>
   {chart(S, keys)}<p class="note">Hover a row for numbers; the full table is below.</p></div>
  <div><div class="stat"><div><b>{n - len(b_slip)}/{len(b)}</b><span>designs whose rev B grasp held all 10 load cases (100 N grip)</span></div>
   <div><b>{n_lost}</b><span>designs whose rev B grasp lost the part completely by 150 N</span></div>
   <div><b>{c_ok}/{len(c)}</b><span>designs held by rev C in every case to 150 N (100 N grip)</span></div>
   <div><b>{c20_ok}/{len(c20)}</b><span>held by rev C at the 2F-85's minimum 20 N grip: the pegs carry the load, not friction</span></div></div>
   <p>Even at the 2F-85's maximum 235 N grip, {b235_slip} of {len(b235)} designs still slip with the rev B grasp: more squeeze buys only
   friction. The V-rib in its V-groove cams the fingers apart once the moment beats the grip × key height, so the key turns
   in the fingers. Corner-carried flat-face panels (RD) and the 2×3 boxes, which have the longest levers, go first.</p></div>
 </div></section>
<nav class="scroll" aria-label="Grasp sections"><a href="#gv-fix">What changed</a><a href="#gv-install">Install with contact</a><a href="#gv-vids">Simulation videos</a><a href="#gv-table">All designs</a><a href="#gv-method">Method</a></nav>
<section class="band" id="gv-fix"><h2>What changed in every design</h2><div class="chg">
 <div><h4>Peg-lock grasp (rev C), on every key and squeeze tab</h4><p>Each 2F-85 fingertip carries two hardened Ø4 dowel pegs,
 13 mm apart and 4 mm proud. They drop into reamed Ø4.1 sockets in the key's grip faces as the jaw closes, after the cheeks
 have centred the tip. Push, pull, shear, twist and the tipping moment go through the pegs in shear. Straight pegs put no
 opening force on the jaw, so only opening the gripper releases the part. The jaw must open 10 mm past the key to clear the
 pegs; every animation now approaches at 34 mm or more. The same fingertip set still serves all 47 designs.</p></div>
 <div><h4>Tight sockets: 0.05 mm, not 0.15 mm</h4><p>Peg play times the lever is the error at the far corner. At 0.15 mm
 the panel hung 1.3° in the fingers; on a corner-carried RD panel that is 4–5 mm at the far bores, enough to jam the pins
 half-way. At 0.05 mm (reamed, H7/g6-class fit) the play is 0.45°.</p></div>
 <div><h4>Alignment petals rev C (all R designs)</h4><p>The first petals (one cone) only touched the window edge for offsets
 above about 16 mm by the time the 18 mm pins reached the bosses. Offsets of 10–16 mm stalled the pins on the boss rims. The new petal is
 a 45° funnel to Z −50 mm and then a straight section 2.5 mm inside the window edge, so the panel is within ±2.5 mm before the pins
 touch.</p></div>
 <div><h4>Install procedure for corner-carried panels</h4><p>Pushing at a corner tilts the panel about the near feet, and the far
 side stays up. The fix is to seat the near side, release, then press the panel centre with the closed gripper, or with the
 other arm on the two-arm designs (30 N). The wrist runs in Cartesian impedance: soft laterally (400 N/m) and in yaw
 (15 N·m/rad) so the petals and pins can steer, stiff in tilt (150 N·m/rad), with the payload gravity-compensated and a
 40 N push limit.</p></div>
</div></section>
<section class="band" id="gv-install"><h2>Install with contact dynamics: the top five</h2>
 <p class="lede">Carried only by fingertip contact on the compliant wrist, pushed in along the face normal from 50 mm out with
 a base/perception error. Nominal: 3/−2 mm, 1° yaw, 0.5° tilt. Large offset: 10/6 mm, 2°, 1° (inside the petals' capture).
 Corner strike: 30 mm toward a neighbour, beyond the capture, so the panel lands on the frame and the wrist pushes at its
 force limit. "In the fingers" is the largest rotation of the part relative to the gripper while carried.</p>
 <table class="t"><thead><tr><th>Design</th><th>Nominal (rev C)</th><th>Large offset (rev C)</th><th>Corner strike (rev C)</th><th>Large offset, old rev B grasp</th></tr></thead>
 <tbody>{trs}</tbody></table></section>
<section class="band" id="gv-vids"><h2>Simulation videos</h2><div class="vids">{vids}</div></section>
<section class="band" id="gv-table"><h2>All designs</h2>
 <p class="lede">r = distance from the grip point to the farthest load point. Rev B columns: grip 100 N unless marked. A case "held" means no residual
 rotation above 2.5° (beyond the cheek or socket play), no residual shift above 1 mm and no forced jaw opening after every load cycle up to 150 N.</p>
 <table class="t"><thead><tr><th>Design</th><th>Arms</th><th>r mm</th><th>Rev B held</th><th>Rev B first slip</th><th>Rev B lost</th>
 <th>Rev B held at 235 N grip</th><th>Rev C held</th><th>Rev C held at 20 N grip</th><th>Rev C peak rotation</th></tr></thead><tbody>{full}</tbody></table></section>
<section class="band" id="gv-method"><h2>Method and fidelity</h2><div class="cols"><div>
 <p>Newton 1.8 with the MuJoCo-Warp solver (elliptic friction cones, impratio 10, stiff contacts: solref 2 ms,
 solimp 0.99–0.999 over 0.2 mm). μ = 0.4 (aluminium fingertip on aluminium or PETG key), lunar gravity in the part's plane.
 The 2F-85 is a palm with two linked prismatic fingers, each pushed closed by a constant grip force (20, 100 or 235 N).
 The part is one rigid body with the CAD's mass, centre of mass and inertia. Its contact geometry is the grasp key built
 from boxes and cylinders: cheeks, V-rib or socketed faces. The fingertips are boxes, with a V-groove (rev B) or two
 cylindrical pegs (rev C).</p>
 <p>Each design: 10 load cases (4 corners × ±normal, ±tangential at the farthest corner); 15 load–unload cycles each.
 The 2×3 boxes are carried by both arms, one key each.</p></div>
 <div><p>The install runs add the voxel's four boss rings, the face window's frame bars and the eight installed neighbours
 (box primitives), plus the panel's feet, bore pins (round datum, others relieved), petals and skin. The wrist is a 6-dof
 PD chain about the grip point.</p>
 <p class="note">Concept level: rigid fingers (the real 2F-85 inner finger has some passive compliance), rigid keys,
 primitives instead of meshes, and the fastening mechanism is not simulated (dogs and cams stay retracted). Structural
 strength of the pegs, sockets and key mounts is a separate check: a Ø4 hardened pin carries kN in shear, well above what
 the iiwa can apply. Sources: sim/grasp/wrench.py, insert.py, analyze.py, run on gpu1 (RTX 3080).</p></div></div></section></div>"""
