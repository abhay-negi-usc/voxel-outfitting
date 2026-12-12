"""HTML for the report's 'Failure modes' tab, built from out/failure_study.json."""
from __future__ import annotations

import html
import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "out"
e = html.escape

CSS = """
.fm-top{display:grid;grid-template-columns:minmax(0,1.1fr) minmax(0,1fr);gap:28px;align-items:start;margin-top:18px}
.par{display:grid;grid-template-columns:3em minmax(0,1fr) 7.5em;gap:8px;align-items:center;margin:5px 0;font-size:14px}
.par .bar{display:flex;height:14px;border-radius:2px;overflow:hidden;background:var(--panel)}
.par .bar i{display:block;height:100%}.par .h{background:var(--red)}.par .m{background:color-mix(in srgb,var(--red) 35%,var(--bg))}
.par .l{background:color-mix(in srgb,var(--slate) 35%,var(--bg))}.par small{color:var(--mute);font-size:12px;white-space:nowrap}
.par.pri span:first-child{color:var(--red);font-weight:600}
.prim{counter-reset:p;list-style:none;padding:0;margin:0}.prim li{margin:0 0 12px;padding-left:2.2em;position:relative;max-width:none}
.prim li::before{counter-increment:p;content:counter(p);position:absolute;left:0;top:0;width:1.6em;height:1.6em;border-radius:50%;background:var(--red);color:#fff;font-weight:600;font-size:13px;display:grid;place-items:center}
.prim b{display:block}.prim p{margin:2px 0 4px;color:var(--mute);font-size:14px}
table.hm{font-size:12px;border-collapse:separate;border-spacing:2px}.hm th,.hm td{padding:3px 4px;border:0;text-align:center;white-space:nowrap}
.hm thead th{font-size:12px;vertical-align:bottom}.hm th[scope=row]{text-align:left}.hm th.pri{color:var(--red)}
.hm td.h{background:var(--red);color:#fff;font-weight:600}.hm td.m{background:color-mix(in srgb,var(--red) 30%,var(--bg))}
.hm td.l{background:var(--panel);color:var(--mute)}.hm td.x{background:transparent}.hm tr.sg th{text-align:left;padding-top:10px;font-size:13px}
.hm td.sum{background:transparent;color:var(--ink);font-weight:600;text-align:right}
.fams{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:18px}
.fam{border-top:3px solid var(--ink);padding-top:8px}.fam.pri{border-top-color:var(--red)}
.fam h4{font-family:"Source Serif 4",Georgia,serif;font-size:19px;margin:0 0 4px}.fam p{margin:4px 0;font-size:14px}
.fam .lab{font-weight:600;color:var(--ink)}.chip.h{background:var(--red)}.chip.m{background:color-mix(in srgb,var(--red) 55%,#555)}.chip.l{background:#7f8b93}
.ex{font-size:13px;color:var(--mute);margin:4px 0 0;padding-left:1.1em}
table.fmea td{font-size:13px}.fmea td.r{font-weight:600}.fmea td.r.h{color:var(--red)}
.ba{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px}.ba figure{margin:0;background:#fff;border:1px solid var(--rule);border-radius:6px;overflow:hidden}
.ba img{display:block;width:100%;height:auto}.delta{font-weight:600}.delta.dn{color:var(--slate)}.delta.up{color:var(--red)}
@media(max-width:860px){.fm-top,.fams,.ba{grid-template-columns:minmax(0,1fr)}}
"""


def chip(key: str, risk: str = "", title: str = "") -> str:
    cls = {"high": "h", "medium": "m", "low": "l"}.get(risk, "")
    return f'<a class="chip {cls}" href="#{key.lower()}" title="{e(title)}">{key}</a>'


def heat_map(rows, fams, prim) -> str:
    fids = [f["id"] for f in fams]
    head = "".join(f'<th scope="col" class="{"pri" if f in prim else ""}" title="{e(next(x["name"] for x in fams if x["id"] == f))}">{f}</th>'
                   for f in fids)
    body, cur = "", None
    for r in rows:
        st = {"C": "Panels", "B": "Single-voxel boxes", "M": "3 × 2 boxes"}[r["key"][0]]
        if st != cur:
            body += f'<tr class="sg"><th colspan="{len(fids) + 2}">{st}</th></tr>'
            cur = st
        best = {}
        for m in r["modes"]:
            if m["family"] not in best or m["rpn"] > best[m["family"]]["rpn"]:
                best[m["family"]] = m
        cells = ""
        for f in fids:
            m = best.get(f)
            if m is None:
                cells += '<td class="x"></td>'
            else:
                cells += f'<td class="{m["risk"][0]}" title="{e(r["key"] + " · " + m["mode"])}">{m["rpn"]}</td>'
        tot = sum(m["rpn"] for m in r["modes"] if m["family"] != "F15")
        body += f'<tr><th scope="row"><a href="#{r["key"].lower()}">{r["key"]}</a></th>{cells}<td class="sum">{tot}</td></tr>'
    return (f'<div class="scroll"><table class="hm"><thead><tr><th scope="col">Design</th>{head}'
            f'<th scope="col" class="n">Σ lab</th></tr></thead><tbody>{body}</tbody></table></div>')


def pareto(fams, prim) -> str:
    order = sorted(fams, key=lambda f: (-f["n_high"], -f["sum_rpn"]))
    n_max = max(f["n_designs"] for f in fams) or 1
    out = ""
    for f in order:
        lo = f["n_designs"] - f["n_high"] - f["n_med"]
        w = lambda n: f"{100 * n / n_max:.1f}%"
        out += (f'<div class="par{" pri" if f["id"] in prim else ""}" title="{e(f["name"])}"><span>{f["id"]}</span>'
                f'<div class="bar"><i class="h" style="width:{w(f["n_high"])}"></i><i class="m" style="width:{w(f["n_med"])}"></i>'
                f'<i class="l" style="width:{w(lo)}"></i></div><small>{f["n_high"]} high · {f["n_designs"]} designs</small></div>')
    return out


def fmea_table(r) -> str:
    rows = "".join(
        f'<tr><td>{m["family"]}</td><td>{e(m["mode"])}<br><span class="note">{e(m.get("cause", ""))}</span></td>'
        f'<td class="n">{m["S"]}</td><td class="n">{m["O"]}</td><td class="n">{m["D"]}</td>'
        f'<td class="n r {m["risk"][0]}">{m["rpn"]}</td><td>{e(m.get("mitigation", ""))}</td></tr>' for m in r["modes"])
    return (f'<div class="scroll"><table class="fmea stack"><thead><tr><th>Family</th><th>Failure mode · cause</th>'
            f'<th class="n">S</th><th class="n">O</th><th class="n">D</th><th class="n">RPN</th><th>Mitigation</th>'
            f'</tr></thead><tbody>{rows}</tbody></table></div>')


def redesign_html(res, imgs) -> str:
    if "designs_b" not in res:
        return ""
    A = {r["key"]: r for r in res["designs"]}
    B = {r["key"]: r for r in res["designs_b"]}
    sa = {s["key"]: s for s in res["summary"]}
    sb = {s["key"]: s for s in res["summary_b"]}
    fa = {f["id"]: f for f in res["families"]}
    fb = {f["id"]: f for f in res["families_b"]}
    prim = res["primary"]
    fam_rows = "".join(
        f'<tr><td>{p}</td><td>{e(fa[p]["name"])}</td><td class="n">{fa[p]["n_high"]} → {fb[p]["n_high"]}</td>'
        f'<td class="n">{fa[p]["sum_rpn"]} → {fb[p]["sum_rpn"]}</td></tr>' for p in prim)
    changed = [k for k in B if B[k].get("redesign")]
    rows, figs = "", ""
    for k in changed:
        rd = B[k]["redesign"]
        d = sb[k]["sum_rpn"] - sa[k]["sum_rpn"]
        rows += (f'<tr><td><a href="#{k.lower()}">{k}</a></td><td>{e(rd.get("change", ""))}</td>'
                 f'<td>{e(", ".join(rd.get("families", [])))}</td>'
                 f'<td class="n">{sa[k]["n_high"]} → {sb[k]["n_high"]}</td>'
                 f'<td class="n">{sa[k]["max_rpn"]} → {sb[k]["max_rpn"]}</td>'
                 f'<td class="n delta {"dn" if d < 0 else "up"}">{d:+d}</td></tr>')
        for v in rd.get("images", []):
            a, b = imgs.get(("rev_a", f"{k}_{v}")), imgs.get((k, v))
            if a and b:
                figs += (f'<figure><img loading="lazy" src="{a}" alt="{k} before ({v})"><figcaption>{k} rev A · {v}</figcaption></figure>'
                         f'<figure><img loading="lazy" src="{b}" alt="{k} after ({v})"><figcaption>{k} rev B · {v}</figcaption></figure>')
    return f"""<section class="band" id="fm-redesign"><h2>Redesign round: removing the primary failure modes</h2>
 <p class="lede">{e(res.get("redesign_lede", ""))}</p>
 <div class="scroll"><table><thead><tr><th>Family</th><th>Primary failure mode</th><th class="n">Designs at high risk</th><th class="n">Σ RPN</th></tr></thead>
 <tbody>{fam_rows}</tbody></table></div>
 <h3>What changed, design by design</h3>
 <div class="scroll"><table class="stack"><thead><tr><th>Design</th><th>Change</th><th>Families addressed</th><th class="n">High-risk modes</th><th class="n">Worst RPN</th><th class="n">Δ Σ lab RPN</th></tr></thead>
 <tbody>{rows}</tbody></table></div>
 {f'<h3>Before and after</h3><div class="ba">{figs}</div>' if figs else ''}
</section>"""


def failure_tab_html(imgs: dict) -> str:
    p = OUT / "failure_study.json"
    if not p.exists():
        return ""
    res = json.loads(p.read_text())
    F, prim = res["families"], res["primary"]
    fm = {f["id"]: f for f in F}
    meta = res["meta"]["FAMILIES"]
    rows = res.get("designs_b") or res["designs"]          # show the current (rev B) sheets when present
    n_modes = sum(len(r["modes"]) for r in res["designs"])
    n_hi = sum(m["risk"] == "high" for r in res["designs"] for m in r["modes"] if m["family"] != "F15")
    share = sum(fm[p_]["n_high"] for p_ in prim) / max(n_hi, 1)
    title = (f"{len(prim)} failure modes account for {share:.0%} of the high-risk findings across all "
             f"{len(res['designs'])} designs")
    prim_li = "".join(
        f'<li><b>{p_} · {e(fm[p_]["name"])}</b><p>{e(meta[p_]["what"])}</p>'
        f'{"".join(chip(k, "high", fm[p_]["name"]) for k in fm[p_]["high_keys"])}'
        f'<p class="note">Fix pattern: {e(meta[p_]["fixes"])}</p></li>' for p_ in prim)
    cards = ""
    for ph in res["meta"]["PHASE_ORDER"]:
        for f in [f for f in F if f["phase"] == ph]:
            m = meta[f["id"]]
            if not f["n_designs"]:
                continue
            risk_of = {t["key"]: t["risk"] for t in f["top"]}
            all_chips = "".join(chip(k, next((x["risk"] for x in [mm for r in res["designs"] if r["key"] == k for mm in r["modes"] if mm["family"] == f["id"]]), ""))
                                for k in f["keys"])
            ex = "".join(f'<li><b>{t["key"]}</b> {e(t["mode"])} (RPN {t["rpn"]})</li>' for t in f["top"][:3])
            cards += (f'<div class="fam{" pri" if f["id"] in prim else ""}" id="fm-{f["id"].lower()}">'
                      f'<h4>{f["id"]} · {e(f["name"])}</h4><p class="note">{e(ph)} · {f["n_designs"]} designs · '
                      f'{f["n_high"]} high risk · mean RPN {f["mean_rpn"]}</p>'
                      f'<p>{e(m["what"])}</p><p><span class="lab">Causes: </span>{e(m["causes"])}</p>'
                      f'<p><span class="lab">How the robot notices: </span>{e(m["detect"])}</p>'
                      f'<p><span class="lab">Designs: </span>{all_chips}</p><ul class="ex">{ex}</ul>'
                      f'<p><span class="lab">Fix pattern: </span>{e(m["fixes"])}</p></div>')
    sheets = ""
    for st, pre in (("Panels", "C"), ("Single-voxel boxes", "B"), ("3 × 2 boxes", "M")):
        items = "".join(
            f'<details id="fm-{r["key"].lower()}"><summary>{r["key"]} · {len(r["modes"])} modes · worst RPN '
            f'{r["modes"][0]["rpn"] if r["modes"] else 0}{" · revised" if r.get("redesign") else ""}</summary>{fmea_table(r)}</details>'
            for r in rows if r["key"].startswith(pre))
        sheets += f"<h3>{st}</h3>{items}"
    scales = res["meta"].get("SCALES") or {}
    return f"""<section class="band"><span class="tab">Failure modes</span>
 <h1>{e(title)}</h1>
 <p class="lede">A concept-level FMEA of every design: {n_modes} failure modes, each rated 1–5 for severity (S),
 likelihood (O) and how late the robot would notice (D), and filed under one of {len(F)} shared families, so a weakness
 that several designs share is seen, and fixed, once. Primary failure modes are the families that are high risk
 (RPN ≥ {res["meta"]["HIGH_RPN"]}, or severity 5 that is not rare) in the most designs; the lunar-only family F15 is shown but not chosen.</p>
 <div class="fm-top">
  <div class="panel"><h3 style="margin-top:0">Families by number of designs at high risk</h3>
   <p class="key"><i style="background:var(--red)"></i>high<i style="background:color-mix(in srgb,var(--red) 35%,var(--bg))"></i>medium<i style="background:color-mix(in srgb,var(--slate) 35%,var(--bg))"></i>low</p>
   {pareto(F, prim)}</div>
  <div><h3 style="margin-top:0">The primary failure modes</h3><ol class="prim">{prim_li}</ol></div>
 </div></section>
<nav class="scroll" aria-label="Failure-mode sections"><a href="#fm-heat">Heat map</a><a href="#fm-families">Families</a>
 {'<a href="#fm-redesign">Redesign round</a>' if "designs_b" in res else ''}<a href="#fm-sheets">FMEA sheets</a><a href="#fm-method">Method</a></nav>
<section class="band" id="fm-heat"><h2>Where each failure mode bites</h2>
 <p class="lede">Worst RPN of each family in each design (S × O × D, 1–125). Red = high risk, pink = medium, grey = low, blank = does not apply.
 Σ lab adds the design's RPNs without the lunar-only family. {"Shows the revised (rev B) designs; the redesign section compares them with rev A." if "designs_b" in res else ""}</p>
 {heat_map(rows, res.get("families_b") or F, prim)}</section>
{redesign_html(res, imgs)}
<section class="band" id="fm-families"><h2>The {len(F)} failure-mode families</h2>
 <p class="lede">Grouped by when they happen. Chips are coloured by each design's risk in that family; click one for the design.</p>
 <div class="fams">{cards}</div></section>
<section class="band" id="fm-sheets"><h2>FMEA sheets</h2><p class="lede">Every mode with its cause, ratings and the design change that would remove it.</p>{sheets}</section>
<section class="band" id="fm-method"><h2>Method and scales</h2>
 <div class="cols"><div><h3>Severity S</h3><ul>{"".join(f"<li><b>{k}</b> {e(v)}</li>" for k, v in sorted(scales.get("S", {}).items(), reverse=True))}</ul>
 <h3>Likelihood O</h3><ul>{"".join(f"<li><b>{k}</b> {e(v)}</li>" for k, v in sorted(scales.get("O", {}).items(), reverse=True))}</ul></div>
 <div><h3>Detection D (how late the robot notices)</h3><ul>{"".join(f"<li><b>{k}</b> {e(v)}</li>" for k, v in sorted(scales.get("D", {}).items()))}</ul>
 <p class="note">Concept level: ratings are judgements grounded in each design's CAD, force estimates, capture range and
 reversibility audit, made against fixed anchors so the 39 designs compare fairly. They rank risks for redesign; they are
 not a qualification. Context: Earth lab with the real robot; F15 rates lunar exposure only.</p></div></div></section>"""
