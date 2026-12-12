"""HTML report for the platform layout study -> out/platform/report/ (index.html + img/).

    ../.venv/bin/python -m mobile_platform.report           # from cad/, after figures
"""
from __future__ import annotations

import html
import json
import pickle
from collections import defaultdict

import numpy as np
from PIL import Image

from . import evaluate as E, kin, layout as L
from .refine import CLASSES, ZONES, classify
from .sweep import OUT

REP = OUT / "report"
IMG_IN = OUT / "img"
e = html.escape
ZLAB = {"wall": "Lattice face, one arm", "wall_pair": "Lattice panel, two arms", "box": "Box carry, two arms",
        "table": "Table top-down", "floor": "Floor top-down"}
ZSHORT = {"wall": "Face", "wall_pair": "Panel ×2", "box": "Box ×2", "table": "Table", "floor": "Floor"}
PLAB = {"balanced": "Equal weights", "outfitting": "Lattice outfitting", "general": "General pick-and-place"}

TEXT = {
    "F": dict(tag="Both A1 axes point ahead (toed in 10°) from 0.3 m risers at the front corners, like a forklift's tines.",
              pros=["Best overall, best for table and floor picks, close second for the two-arm panel: each shoulder sits ~0.28 m ahead of the bumper at 0.74 m",
                    "About as wide as the base (0.86 m), so it goes nearly everywhere the base goes",
                    "Simple build: two riser boxes with a 90° adapter plate; cabinets stay flat at the rear as counterweight"],
              cons=["Arm bases stick out ~0.3 m past the bumper at knee height: add a guard hoop or soft covers for driving",
                    "Blind spot straight ahead of each A1 axis (the arm would have to be straight): work slightly off-axis or raise the face",
                    "Forward-heavy: needs a CG-aware motion limit (see packaging)"]),
    "B": dict(tag="Arms on front-corner pedestals, A1 tilted 67.5° forward: between upright and front-facing.",
              pros=["Within 2 points of F overall; second on the floor and second for the two-arm box",
                    "Shorter nose than F (arm bases end ~0.25 m past the bumper)",
                    "Tilted adapter is one machined wedge per arm"],
              cons=["Two-arm panel work is weaker than F or A: the tilted shoulders want the face ~0.9 m away",
                    "Forward-heavy, like F"]),
    "E": dict(tag="Arms hang from a low gantry over the front edge, A1 pointing forward and down at 45°.",
              pros=["Best two-arm box carry: the elbows stay outside the work and the arms meet it from above",
                    "Second-best table reach and third on the floor"],
              cons=["Heaviest: the gantry adds ~11 kg, and it must be stiff against both arms' reaction torque",
                    "The optimiser pulled it down to 1.1 m; a true overhead bridge (1.5 m+) scores much worse",
                    "Nose as long as F (mounts 30 mm past the deck edge) and gantry posts crowd the cabinet fronts",
                    "Weakest two-arm panel score"]),
    "D": dict(tag="Humanoid chest: shoulders on a torso at ~1.0 m, A1 pointing forward-outward (30° off straight ahead) and 15° down.",
              pros=["Best single-arm lattice-face coverage and a strong table score",
                    "Familiar dual-arm geometry for teleoperation and bimanual learning",
                    "Torso can carry a head camera or the compute box up high"],
              cons=["1.07 m wide stowed: wider than the base, so it no longer fits where the base fits",
                    "Half the floor coverage of F; tall torso raises the CG",
                    "The mast has to carry both arms' moments"]),
    "A": dict(tag="The common default: both arms upright on low risers at the front corners.",
              pros=["Best two-arm panel score: the shoulders are 0.48 m apart and face the panel together",
                    "Easiest to build, cable and calibrate; the most stable layout and the only one that survives the arms-out abuse case"],
              cons=["Barely reaches the floor in front of the 0.42 m-tall base",
                    "Weakest two-arm box carry and weakest table score"]),
    "C": dict(tag="Shoulders on top of a short torso, A1 pointing up, out and forward (a 'V').",
              pros=["Good table and lattice-face reach",
                    "Arms clear the deck, which leaves it free for equipment"],
              cons=["Cannot reach the floor at all",
                    "Wide (1.02 m) and the tallest when stowed (1.53 m); up-pointing shoulders spend the workspace above the robot"]),
}


def jpg(src, dst, width=1500, q=84):
    im = Image.open(src).convert("RGB")
    if im.width > width:
        im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
    im.save(dst, "JPEG", quality=q, optimize=True, progressive=True)


def crop_white(src, pad=12):
    im = Image.open(src).convert("RGB")
    a = np.asarray(im)
    m = (a < 246).any(-1)
    ys, xs = np.where(m)
    if len(xs):
        im = im.crop((max(0, xs.min() - pad), max(0, ys.min() - pad), min(im.width, xs.max() + pad),
                      min(im.height, ys.max() + pad)))
    return im


def strip(keys, k, dst):
    """Side | front | top orthographic views (same scale for every option) in one image."""
    ims = [Image.open(IMG_IN / f"{k}_{v}.png").convert("RGB") for v in ("side", "front", "top")]
    W = sum(i.width for i in ims)
    H = max(i.height for i in ims)
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for i in ims:
        out.paste(i, (x, 0))
        x += i.width
    out = out.crop((0, 40, W, H - 20))
    out.save(dst, "JPEG", quality=84, optimize=True)


def load():
    with open(OUT / "options.pkl", "rb") as f:
        F = pickle.load(f)
    sweep = [r for r in json.loads((OUT / "sweep.json").read_text()) if r["valid"]]
    poses = json.loads((OUT / "poses.json").read_text())
    return F, sweep, poses


def rel_table(F):
    mx = {z: max(r[z]["score"] for r in F.values()) for z in ZONES}
    rel = {k: {z: r[z]["score"] / mx[z] for z in ZONES} for k, r in F.items()}
    return mx, rel


def trends(sweep):
    mx = {z: max(r[z]["score"] for r in sweep) for z in ZONES}
    w = E.PROFILES["balanced"]
    for r in sweep:
        r["rb"] = sum(w[z] * r[z]["score"] / mx[z] for z in ZONES)
    out = {}
    spec = {"deck": ("alpha", "Deck pair: A1 tilt forward from vertical (deg)"),
            "torso": ("elev", "Torso: shoulder axis elevation (deg, + up)"),
            "inverted": ("H", "Hung pair: gantry height (m)")}
    for fam, (p, lab) in spec.items():
        best = defaultdict(float)
        for r in sweep:
            if r["family"] == fam:
                best[r["params"][p]] = max(best[r["params"][p]], r["rb"])
        xs = sorted(best)
        out[fam] = dict(label=lab, x=[float(x) for x in xs], y=[round(100 * best[x], 1) for x in xs])
    return out


def mount_rows(r):
    rows = []
    for side, m in zip(("Left", "Right"), r["mount"]):
        t, a = np.array(m["t"]), np.array(m["axis"])
        S = t + kin.D_BS * a
        tilt = np.degrees(np.arccos(np.clip(a[2], -1, 1)))
        az = np.degrees(np.arctan2(a[1], a[0])) if np.hypot(a[0], a[1]) > 1e-6 else 0.0
        rows.append((side, t * 1000, tilt, az, S * 1000))
    return rows


def option_html(k, r, rel, rank, poses, mxs):
    T = TEXT[k]
    st, ms, w = r["stow"], r["mass"], r
    mr = mount_rows(r)
    mount_tbl = "".join(
        f"<tr><td>{s}</td><td class=n>{t[0]:.0f}, {t[1]:+.0f}, {t[2]:.0f}</td><td class=n>{tl:.0f}°</td>"
        f"<td class=n>{az:+.0f}°</td><td class=n>{S[0]:.0f}, {S[1]:+.0f}, {S[2]:.0f}</td></tr>" for s, t, tl, az, S in mr)
    zrows = "".join(
        f"<tr><td>{ZLAB[z]}</td><td class=n>{100 * rel[k][z]:.0f}</td><td class=n>{r[z]['coverage'] * 100:.0f}%</td>"
        f"<td class=n>{stand(r, z)}</td></tr>" for z in ZONES)
    front = st["front"] - 0.419
    pros = "".join(f"<li>{e(p)}</li>" for p in T["pros"])
    cons = "".join(f"<li>{e(c)}</li>" for c in T["cons"])
    p = r["params"]
    return f"""
<section class="band opt" id="opt-{k.lower()}">
<div class="oh"><span class="badge">{k}</span><div><h2>{e(r['name'])}</h2><p class="lede">{e(T['tag'])}</p></div>
<div class="rank-chip">#{rank} of 6 · {100 * score(rel[k], 'balanced'):.0f} / 100</div></div>
<div class="og">
<figure class="shot big"><img src="img/{k}_hero.jpg" alt="Option {k}: both arms holding a panel on a voxel lattice face" loading="lazy" width="1500" height="1000">
<figcaption>Two-arm panel hold on a Hex Box lattice face {poses[k]['wall']['x'] - 0.419:.2f} m ahead of the bumper, panel centre at {poses[k]['wall']['z']:.2f} m.</figcaption></figure>
<div class="side">
<div class="duo"><figure class="shot"><img src="img/{k}_box.jpg" alt="Option {k} carrying a box with both arms" loading="lazy"><figcaption>Two-arm box carry</figcaption></figure>
<figure class="shot"><img src="img/{k}_floor.jpg" alt="Option {k} picking from the floor" loading="lazy"><figcaption>Floor pick, one arm</figcaption></figure></div>
<div class="kv">
<div><b>{st['length']:.2f} × {st['width']:.2f} × {st['height']:.2f} m</b><span>stowed L × W × H</span></div>
<div><b>{max(front, 0) * 1000:.0f} mm</b><span>past the front bumper</span></div>
<div><b>{ms['payload']:.0f} kg</b><span>on the base (rating 113)</span></div>
<div><b>{st['margin'] * 1000:.0f} mm</b><span>stowed tip margin</span></div>
</div></div></div>
<figure class="shot strip"><img src="img/{k}_views.jpg" alt="Option {k} stowed: side, front and top views at a common scale" loading="lazy">
<figcaption>Stowed, side · front · top, same scale for every option.</figcaption></figure>
<figure class="shot maps"><img src="img/{k}_maps.jpg" alt="Option {k} manipulability maps for the lattice face, table, floor and box tasks" loading="lazy">
<figcaption>Where the arms can work and how well: darker is more dexterous (best manipulability over the arm's elbow circle; blank = no collision-free, stable pose).</figcaption></figure>
<div class="cols2">
<div><h3>Good</h3><ul>{pros}</ul><h3>Watch</h3><ul class="w">{cons}</ul></div>
<div><h3>Task scores</h3><div class="scroll"><table><thead><tr><th>Task</th><th class=n>Score</th><th class=n>Reached</th><th class=n>Stand-off</th></tr></thead><tbody>{zrows}</tbody></table></div>
<p class="note">Score: 100 = best of the six. Reached: share of the task area with a valid pose. Stand-off: best distance of the face or table edge ahead of the bumper.</p>
<h3>Arm mounts</h3><div class="scroll"><table><thead><tr><th></th><th class=n>Mount face x, y, z (mm)</th><th class=n>A1 tilt</th><th class=n>A1 heading</th><th class=n>A2 shoulder (mm)</th></tr></thead><tbody>{mount_tbl}</tbody></table></div>
<p class="note">Floor origin under the base centre, x forward, y left. Tilt from vertical; heading from straight ahead. Parameters: {e(", ".join(f"{a}={b:g}" for a, b in p.items()))}.</p></div>
</div></section>"""


def stand(r, z):
    if z in ("wall", "wall_pair"):
        return f"{r[z]['standoff'] - 0.419:.2f} m"
    if z == "table":
        return f"{r['table']['edge'] - 0.419:.2f} m"
    return "–"


def score(relk, prof):
    w = E.PROFILES[prof]
    return sum(w[z] * relk[z] for z in ZONES)


CSS = """/* VOICE engineering design review: finding first, then evidence; calm, exact, numbers with units
   IDEA a layout review board: six robots lined up on the shop floor, scored on the same five jobs
   PICTURE the six options stowed side by side, then per option a working render + manipulability maps
   COLOUR white ground, ink, KUKA-free red accent for the pick, slate for data, sequential blue for maps
   TYPE Source Serif 4 headings, Inter text (same as the panel fastening study)
   LAYOUT finding + figures + lineup across; ranking beside the task matrix; one band per option */
:root{color-scheme:light dark;--bg:light-dark(#ffffff,#10191e);--ink:light-dark(#121212,#e9eef1);--mute:light-dark(#4b5560,#a9b6bf);
--red:#e3120b;--slate:light-dark(#2e6f8e,#6fb3d2);--panel:light-dark(#eef3f6,#17252d);--rule:light-dark(#d5dde2,#2a3b45)}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Inter,system-ui,sans-serif;overflow-x:clip}
.band{padding:clamp(24px,4vw,52px) max(5vw,16px);max-width:1340px;margin:0 auto}
h1,h2{font-family:"Source Serif 4",Georgia,serif;font-weight:600;line-height:1.08;text-wrap:balance;margin:0 0 10px;letter-spacing:-.01em}
h1{font-size:clamp(30px,4.2vw,48px)}h2{font-size:clamp(24px,2.8vw,34px)}h3{font-size:16px;margin:16px 0 6px}
p,li{max-width:74ch}.lede{font-size:18px;color:var(--mute);margin:0}
.tab{display:inline-block;background:var(--red);color:#fff;font-weight:600;font-size:14px;padding:4px 10px;margin-bottom:14px}
.hd{display:grid;grid-template-columns:minmax(0,1.7fr) minmax(0,1fr);gap:36px;align-items:end;margin-bottom:22px}
.figs{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px 14px}
@media(max-width:900px){.hd{grid-template-columns:minmax(0,1fr)}.figs{grid-template-columns:repeat(auto-fit,minmax(10em,1fr))}}
.figs div{border-top:3px solid var(--ink);padding-top:8px}.figs div.hot{border-color:var(--red)}
.figs b{display:block;font-family:"Source Serif 4",Georgia,serif;font-size:clamp(24px,2.6vw,32px);line-height:1.1}
.figs span{font-size:14px;color:var(--mute)}
.shot{margin:0;background:#fff;border:1px solid var(--rule);border-radius:6px;overflow:hidden}
.shot img{display:block;width:100%;height:auto}figcaption{font-size:13px;color:var(--mute);padding:6px 10px;background:var(--bg);border-top:1px solid var(--rule)}
nav.scroll{display:flex;gap:18px;white-space:nowrap;padding:10px max(5vw,16px);border-block:1px solid var(--rule);background:var(--bg);overflow-x:auto}
nav a{flex:none;color:var(--ink);text-decoration:none;font-weight:600;font-size:14px;min-height:28px;display:inline-flex;align-items:center}nav a:hover{color:var(--red)}
@media(min-width:900px){nav.scroll{position:sticky;top:0;z-index:5}}
html{scroll-padding-top:60px}
.two{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1.25fr);gap:32px;align-items:start}
.seg{display:flex;flex-wrap:wrap;gap:6px;margin:8px 0 14px}
.seg button{font:inherit;font-size:14px;min-height:44px;padding:6px 12px;border:1px solid var(--rule);border-radius:6px;background:var(--bg);color:var(--ink);cursor:pointer}
.seg button[aria-pressed=true]{background:var(--ink);color:var(--bg);border-color:var(--ink)}
.seg button:focus-visible{outline:2px solid var(--red);outline-offset:2px}
.rk{display:grid;grid-template-columns:1.6em minmax(0,15em) minmax(0,1fr) 2.4em;gap:10px;align-items:center;margin:8px 0;font-size:14px}
.rk .l{font-weight:700}.rk .n{white-space:nowrap;overflow:hidden;text-overflow:ellipsis}.rk .v{text-align:right;font-variant-numeric:tabular-nums;font-weight:600}
.rk .bar{height:14px;background:var(--panel);border-radius:3px}.rk i{display:block;height:100%;background:var(--slate);border-radius:3px;transition:width .35s}
.rk.top i{background:var(--red)}
@media(prefers-reduced-motion:reduce){.rk i{transition:none}}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{text-align:left;padding:7px 8px;border-bottom:1px solid var(--rule);vertical-align:top}
th{font-weight:600}td.n,th.n{text-align:right;white-space:nowrap;font-variant-numeric:tabular-nums}
.mx td.c{text-align:center;font-weight:600;font-variant-numeric:tabular-nums}
.scroll{overflow-x:auto}.note{font-size:13px;color:var(--mute);margin:6px 0 0}
.sm{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:22px;margin-top:10px}
.fig{position:relative;min-height:230px}.fig>svg{position:absolute;inset:0;width:100%;height:100%}
.fig text{font:13px Inter,system-ui,sans-serif;fill:var(--mute)}.fig .t{fill:var(--ink);font-weight:600}
.fig text.lab{paint-order:stroke;stroke:var(--bg);stroke-width:4px}
.opt{border-top:1px solid var(--rule)}
.oh{display:grid;grid-template-columns:auto minmax(0,1fr) auto;gap:16px;align-items:start;margin-bottom:16px}
.badge{display:grid;place-items:center;width:52px;height:52px;background:var(--ink);color:var(--bg);font:600 28px "Source Serif 4",Georgia,serif;border-radius:6px}
.rank-chip{font-weight:600;font-size:14px;white-space:nowrap;padding:6px 10px;border:1px solid var(--rule);border-radius:6px}
#opt-f .badge,#opt-b .badge{background:var(--red);color:#fff}
.og{display:grid;grid-template-columns:minmax(0,1.5fr) minmax(0,1fr);gap:18px;align-items:start}
.side{display:grid;gap:14px}.duo{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:10px}
.kv{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px}
.kv div{background:var(--panel);border-radius:6px;padding:10px 12px}.kv b{display:block;font-size:18px;white-space:nowrap}.kv span{font-size:13px;color:var(--mute)}
.strip,.maps{margin-top:16px}
.cols2{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1.3fr);gap:32px;margin-top:8px}
ul{padding-left:1.1em;margin:0}li{margin:3px 0}ul.w li::marker{color:var(--red)}
.grid2{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:28px}
.callout{border-left:3px solid var(--red);padding:2px 0 2px 14px;margin:14px 0}
a{color:var(--slate)}
@media(max-width:980px){.og{grid-template-columns:minmax(0,1fr)}}
@media(max-width:820px){.two,.grid2,.sm{grid-template-columns:minmax(0,1fr)}}
@media(max-width:820px){.cols2{grid-template-columns:minmax(0,1fr)}}
@media(max-width:600px){.oh{grid-template-columns:auto minmax(0,1fr)}.rank-chip{grid-column:1/-1;justify-self:start}
table{font-size:13px}th,td{padding:6px 4px}.rk{grid-template-columns:1.4em minmax(0,7em) minmax(0,1fr) 2.2em}}
"""

JS = """{
const D=window.__D;
const order=k=>Object.keys(D.rel).sort((a,b)=>D.score[k][b]-D.score[k][a]);
const rank=document.getElementById('rank');
function drawRank(p){
  const o=order(p),top=D.score[p][o[0]];
  rank.innerHTML=o.map((k,i)=>`<div class="rk${i===0?' top':''}" title="${D.names[k]}: ${D.zones.map(z=>D.zlab[z]+' '+Math.round(100*D.rel[k][z])).join(', ')}"><span class="l">${k}</span><span class="n">${D.names[k]}</span><span class="bar"><i style="width:${(100*D.score[p][k]/top).toFixed(1)}%"></i></span><span class="v">${Math.round(100*D.score[p][k])}</span></div>`).join('');
  document.querySelectorAll('.seg button').forEach(b=>b.setAttribute('aria-pressed',b.dataset.p===p));
  document.querySelectorAll('.mx td.w').forEach(td=>{td.textContent=Math.round(100*D.w[p][td.dataset.z])+'%'});
}
document.querySelectorAll('.seg button').forEach(b=>b.addEventListener('click',()=>drawRank(b.dataset.p)));
drawRank('balanced');
function line(el,t,pick){
  const s=el.querySelector('svg');
  const draw=()=>{
    const W=s.clientWidth,H=s.clientHeight,m={l:38,r:14,t:26,b:40};
    const x0=Math.min(...t.x),x1=Math.max(...t.x),y0=Math.floor((Math.min(...t.y)-5)/10)*10,y1=Math.ceil((Math.max(...t.y)+3)/10)*10;
    const X=v=>m.l+(W-m.l-m.r)*(v-x0)/(x1-x0),Y=v=>H-m.b-(H-m.t-m.b)*(v-y0)/(y1-y0);
    let g='';
    for(let v=y0;v<=y1;v+=10){g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${Y(v)}" y2="${Y(v)}" stroke="var(--rule)"/><text x="${m.l-6}" y="${Y(v)+4}" text-anchor="end">${v}</text>`}
    const step=W<420?2:1;
    t.x.forEach((v,i)=>{if(i%step===0)g+=`<text x="${X(v)}" y="${H-m.b+18}" text-anchor="middle">${v}</text>`});
    g+=`<text x="${(m.l+W-m.r)/2}" y="${H-6}" text-anchor="middle">${t.label}</text>`;
    g+=`<polyline fill="none" stroke="var(--slate)" stroke-width="2" points="${t.x.map((v,i)=>X(v)+','+Y(t.y[i])).join(' ')}"/>`;
    t.x.forEach((v,i)=>{const hot=pick.includes(v);g+=`<circle cx="${X(v)}" cy="${Y(t.y[i])}" r="${hot?6:4.5}" fill="${hot?'var(--red)':'var(--slate)'}" stroke="var(--bg)" stroke-width="2"><title>${t.label.split(':')[1].trim()} ${v}: best score ${t.y[i]}</title></circle>`});
    const im=t.y.indexOf(Math.max(...t.y));
    g+=`<text class="t lab" x="${Math.min(Math.max(X(t.x[im]),m.l+30),W-m.r-30)}" y="${Y(t.y[im])-12}" text-anchor="middle">best ${t.y[im]}</text>`;
    g+=`<text class="t" x="${m.l}" y="14">${t.title}</text>`;
    s.innerHTML=g;
  };
  const ro=new ResizeObserver(draw);ro.observe(s);
}
line(document.getElementById('tr-deck'),D.trend.deck,D.pick.deck);
line(document.getElementById('tr-torso'),D.trend.torso,D.pick.torso);
line(document.getElementById('tr-inv'),D.trend.inverted,D.pick.inverted);
}"""


def main():
    F, sweep, poses = load()
    REP.mkdir(parents=True, exist_ok=True)
    (REP / "img").mkdir(exist_ok=True)
    mx, rel = rel_table(F)
    sc = {p: {k: score(rel[k], p) for k in F} for p in E.PROFILES}
    order = sorted(F, key=lambda k: -sc["balanced"][k])
    # images
    jpg(IMG_IN / "lineup.png", REP / "img" / "lineup.jpg", width=2200)
    crop_white(IMG_IN / "lineup.png").save(REP / "img" / "lineup.jpg", "JPEG", quality=86, optimize=True)
    for k in F:
        for v in ("hero", "box", "floor"):
            jpg(IMG_IN / f"{k}_{v}.png", REP / "img" / f"{k}_{v}.jpg", width=1500 if v == "hero" else 800)
        jpg(IMG_IN / f"{k}_maps.png", REP / "img" / f"{k}_maps.jpg", width=2000, q=88)
        strip(F, k, REP / "img" / f"{k}_views.jpg")
    tr = trends(sweep)
    for fam, key in (("deck", "alpha"), ("torso", "elev"), ("inverted", "H")):
        tr[fam]["title"] = {"deck": "Deck pairs (A, B, F)", "torso": "Torso pairs (C, D)", "inverted": "Hung pairs (E)"}[fam]
    near = lambda fam, v: min(tr[fam]["x"], key=lambda x: abs(x - v))
    pick = {"deck": [near("deck", F[k]["params"]["alpha"]) for k in "ABF"],
            "torso": [near("torso", F[k]["params"]["elev"]) for k in "CD"],
            "inverted": [near("inverted", F["E"]["params"]["H"])]}
    D = dict(rel=rel, score=sc, names={k: F[k]["name"] for k in F}, zones=list(ZONES), zlab=ZSHORT,
             w=E.PROFILES, trend=tr, pick=pick)
    best, second = order[0], order[1]
    m0 = F[best]["mass"]
    stab = {k: F[k]["worst_reach"] for k in F}
    # task matrix
    mrows = "".join(
        f"<tr><th scope=row>{k} · {e(F[k]['name'])}</th>" + "".join(
            f"<td class=c style=\"background:color-mix(in srgb,#2370cd {int(10 + 80 * rel[k][z] ** 2)}%,var(--bg));"
            f"color:{'#fff' if rel[k][z] > 0.72 else 'var(--ink)'}\">{100 * rel[k][z]:.0f}</td>" for z in ZONES) + "</tr>"
        for k in order)
    mhead = "".join(f"<th class=n>{ZSHORT[z]}</th>" for z in ZONES)
    whead = "".join(f"<td class='n w' data-z='{z}'></td>" for z in ZONES)
    # mass budget
    common = [("2 × LBR iiwa 14 R820", 2 * kin.MASS), ("2 × 2F-85 + coupling + D415 + bracket", 2 * kin.M_TOOL),
              ("2 × KUKA Sunrise Cabinet", 2 * L.M_CAB), ("Marine battery, Group 31 AGM 12 V ~105 Ah", L.M_BATT),
              ("Inverter, 12 V → 120 V pure sine, 2–3 kW", L.M_INV), ("Compute, network switch, E-stop relay", L.M_CPU),
              ("Adapter deck (40 × 40 extrusion + 3 mm skin)", L.M_DECK), ("Cabling, fasteners", L.M_MISC),
              ("2 × OAK-D with mounts", 2 * L.M_OAK)]
    csum = sum(m for _, m in common)
    mass_rows = "".join(f"<tr><td>{e(n)}</td><td class=n>{m:.1f}</td></tr>" for n, m in common)
    struct_rows = "".join(f"<tr><td>{k} · {e(F[k]['name'])}</td><td class=n>{F[k]['mass']['structure'] - L.M_DECK:.0f}</td>"
                          f"<td class=n>{F[k]['mass']['payload']:.0f}</td><td class=n>{100 * (F[k]['mass']['payload'] / L.PAYLOAD_RATING - 1):+.0f}%</td>"
                          f"<td class=n>{F[k]['stow']['margin'] * 1000:.0f}</td><td class=n>{F[k]['worst_reach'] * 1000:+.0f}</td></tr>" for k in order)
    opts = "".join(option_html(k, F[k], rel, i + 1, poses, mx) for i, k in enumerate(order))
    nav = "".join(f'<a href="#opt-{k.lower()}">{k} · {e(F[k]["name"].split(",")[0])}</a>' for k in order)
    rb, rs = F[best], F[second]
    win = {p: max(F, key=lambda k: sc[p][k]) for p in E.PROFILES}
    ra = order.index("A") + 1
    if len(set(win.values())) == 1:
        rank_head = f"{best} leads under every weighting; the usual upright pair (A) ranks {ra} of 6"
    else:
        alt = ", ".join(f"{win[p]} for {PLAB[p].lower()}" for p in E.PROFILES if win[p] != best)
        rank_head = f"{best} leads with equal weights ({alt}); the usual upright pair (A) ranks {ra} of 6"
    doc = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Dual-iiwa mobile base layouts</title>
<meta name="claude:search" content="A design study comparing six ways to package two KUKA LBR iiwa 14 arms, their controllers, a battery and an inverter on a Super Mega Bot skid-steer base. Each layout is scored on five manipulation tasks with renders, manipulability maps, mass and tip-over checks. Reads like an engineering design review or trade study.">
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;600;700&family=Source+Serif+4:opsz,wght@8..60,600&display=swap" rel="stylesheet">
<style>{CSS}</style></head><body>
<header class="band" id="finding">
<span class="tab">Mobile manipulator layout study</span>
<div class="hd"><div>
<h1>Point the arms at the work: a front-facing pair ({best}) or a forward-tilted pair ({second}) gets the most dexterity out of two iiwa 14s</h1>
<p class="lede">Six ways to package 2 × LBR iiwa 14 (Robotiq 2F-85, wrist D415), two Sunrise cabinets, a marine battery, an inverter and two OAK-D cameras on a Super Mega Bot.
Each layout was optimised over its mounting parameters and scored on five tasks with exact iiwa inverse kinematics, collision and tip-over checks. The arrangement of the shoulders matters far more than the family of frame they sit on.</p></div>
<div class="figs">
<div class="hot"><b>{best} · {100 * sc['balanced'][best]:.0f}</b><span>best layout, equal task weights (100 = best of six in every task)</span></div>
<div><b>{second} · {100 * sc['balanced'][second]:.0f}</b><span>runner-up, shorter nose than {best}</span></div>
<div class="hot"><b>{min(F[k]['mass']['payload'] for k in F):.0f}–{max(F[k]['mass']['payload'] for k in F):.0f} kg</b><span>on the base vs its 113 kg (250 lb) rating, in every option</span></div>
<div><b>432 mm</b><span>wheelbase: tipping forward is the binding limit, not reach</span></div>
</div></div>
<figure class="shot"><img src="img/lineup.jpg" alt="The six layouts A to F stowed side by side on the Super Mega Bot base" width="2200" height="700">
<figcaption>All six layouts, arms stowed, left to right A–F. Cabinets (grey, stacked flat), battery (blue), inverter and compute box sit at the rear or under the torso in every option.</figcaption></figure>
</header>
<nav class="scroll" aria-label="Sections"><a href="#ranking">Ranking</a><a href="#drivers">What drives it</a>{nav}<a href="#packaging">Packaging, mass, power</a><a href="#method">Method</a></nav>

<section class="band" id="ranking">
<div class="two"><div>
<h2>{rank_head}</h2>
<p class="note">Weighted score, 0–100. Pick a weighting; hover a bar for its five task scores.</p>
<div class="seg" role="group" aria-label="Task weighting">{''.join(f'<button type="button" data-p="{p}" aria-pressed="false">{PLAB[p]}</button>' for p in E.PROFILES)}</div>
<div id="rank"></div>
</div><div>
<h3>Task scores (100 = best of six for that task)</h3>
<div class="scroll"><table class="mx"><thead><tr><th>Layout</th>{mhead}</tr></thead><tbody>{mrows}
<tr><td class=note>Weight in the selected profile</td>{whead}</tr></tbody></table></div>
<p class="note">Face: one arm, gripper square into a vertical voxel lattice face, 3 kg + 50 N push/pull. Panel ×2: a panel held by both arms 0.30 m apart (one voxel pitch) on that face. Box ×2: a 0.31 m box carried by side handles, 8 kg. Table: top-down picks on a 0.75 m table. Floor: top-down picks in front of the base. Each layout is scored at its best stand-off from the face or table.</p>
</div></div></section>

<section class="band" id="drivers">
<h2>The shoulder should sit just ahead of the bumper at work height, with A1 aimed at the work</h2>
<p>Best score reached in the {len(sweep)}-layout sweep for each value of the parameter that defines each family (all other parameters free). Red points: the sweep value nearest each chosen option (the options were then refined locally).</p>
<div class="sm"><div class="fig" id="tr-deck"><svg role="img" aria-label="Best score versus A1 tilt for deck-mounted pairs"></svg></div>
<div class="fig" id="tr-torso"><svg role="img" aria-label="Best score versus shoulder elevation for torso pairs"></svg></div>
<div class="fig" id="tr-inv"><svg role="img" aria-label="Best score versus gantry height for hung pairs"></svg></div></div>
<div class="grid2">
<div class="callout"><p><b>Why it converges.</b> The iiwa is most dexterous with the wrist 0.5–0.7 m from the shoulder (A2) and the elbow bent, in the half-space its A1 axis points into. The top four layouts (F, B, E, D) all put A2 0.15–0.3 m ahead of the bumper at 0.75–0.9 m height and aim A1 forward. Upright and V mounts (A, C) spend half the workspace above the robot, and the 0.42 m-tall base blocks the floor near it.</p></div>
<div class="callout"><p><b>Why not further forward.</b> Every gain from moving the shoulders forward costs tip-over margin: the wheelbase is only 432 mm, so the support polygon reaches just 216 mm ahead of the base centre. All scored poses keep the robot statically stable by ≥30 mm with the task load. But with both arms stretched straight out holding 10 kg each, {sum(1 for v in stab.values() if v < 0)} of 6 layouts would tip. That limit belongs in the controller.</p></div>
</div></section>
{opts}
<section class="band" id="packaging">
<h2>Shared packaging: the base is overloaded by ~60 kg whatever the layout, so mass and tip-over need attention before frame details</h2>
<div class="grid2"><div>
<h3>Mass on the base (common to all options)</h3>
<div class="scroll"><table><thead><tr><th>Item</th><th class=n>kg</th></tr></thead><tbody>{mass_rows}
<tr><th>Common subtotal</th><th class=n>{csum:.0f}</th></tr></tbody></table></div>
<h3>Per option</h3>
<div class="scroll"><table><thead><tr><th>Layout</th><th class=n>Frame kg</th><th class=n>On base kg</th><th class=n>vs 113 kg</th><th class=n>Stow margin mm</th><th class=n>Arms out, 10 kg each, mm</th></tr></thead><tbody>{struct_rows}</tbody></table></div>
<p class="note">Margins: distance of the centre of gravity inside the wheel-contact rectangle (432 × 673 mm), stowed and in the abuse case (both arms horizontal straight ahead, 10 kg in each gripper). Negative = tips.</p>
</div><div>
<h3>What to do about it</h3>
<ul>
<li><b>Confirm the rating with Inspector Bots.</b> 250 lb is for rough terrain and 35° slopes; indoors at walking speed there may be headroom. Ask about axle, bearing and tyre limits.</li>
<li><b>Swap the lead-acid marine battery for 12 V 100 Ah LiFePO₄</b> (~12 kg instead of ~28): −16 kg and roughly twice the usable energy.</li>
<li><b>Keep heavy items at the rear and low.</b> The cabinets (46 kg) and battery are the counterweight in every layout; never put them ahead of the axle line.</li>
<li><b>CG-aware limit in the controller:</b> reject any plan whose static CG leaves the wheel rectangle minus ~30 mm, and cap speed when both arms are extended.</li>
<li><b>Optional stabiliser feet</b> (two screw jacks or a spring-loaded pad at the front corners) for heavy lattice work, deployed while parked.</li>
</ul>
<h3>Power (approximate)</h3>
<ul>
<li>Sunrise cabinet: AC 110–230 V, 2 × 16 A slow fuses. Assume ~150–400 W per arm and cabinet in normal work, plus ~50–100 W compute: <b>~0.4–1.0 kW</b> from the inverter.</li>
<li>Inverter: 2 kW continuous pure-sine minimum (3 kW for start-up inrush of both cabinets). At 12 V that is 85–170 A: 2/0 AWG cable, a 250 A class-T fuse, inverter within 0.5 m of the battery.</li>
<li>Runtime on one 12 V ~105 Ah AGM (≈0.6 kWh usable at 50% depth): <b>~0.6–1.5 h</b>. LiFePO₄ 100 Ah (≈1.1 kWh usable): <b>~1–2.5 h</b>. Two batteries at 24 V would halve the current.</li>
<li>Keep the base's own drive batteries separate; tie the E-stop through both cabinets' external safety inputs and the base motor controller.</li>
</ul>
<h3>Placement rules used in every option</h3>
<ul>
<li>Cabinets stacked flat (their normal orientation), 20 mm apart for airflow, at the rear (A, B, E, F) or as the lower torso (C, D). Turn the connector faces to the arms, and leave ~100 mm free for cable bends.</li>
<li>Battery in the rear-left strip beside the cabinets, inverter on its side in the rear-right strip, compute on top of the stack.</li>
<li>OAK-D front and rear on the chassis end faces just under the deck lip (~0.33 m high, level): the stowed arms and frame block 0% of either frustum (80° × 55°, out to 3 m) in every option. During manipulation the front camera sees the arms working the floor.</li>
</ul></div></div></section>

<section class="band" id="method">
<h2>Method and assumptions</h2>
<div class="grid2"><div>
<ul>
<li><b>Kinematics:</b> iiwa 14 R820 link lengths 360 / 420 / 400 / 126 mm, axis limits ±170° (A1, A3, A5), ±120° (A2, A4, A6). TCP 150 mm past the flange (2F-85 pads). Analytic 7-DoF inverse kinematics sweeps the elbow circle (24–36 arm angles × 8 joint branches); A7 roll is left free.</li>
<li><b>Dexterity:</b> Yoshikawa manipulability √det(JJᵀ) of the 6 × 7 Jacobian, normalised by its maximum over joint space; a target's value is the best over all valid elbow positions.</li>
<li><b>Valid pose:</b> within joint limits; no collision (sphere model of the arm) with the base, deck, cabinets, battery, frame, the other arm's base, the floor and the face or table; static CG inside the wheel rectangle by ≥30 mm with the task load, a 20–50 N push/pull at the gripper and the other arm stowed. Two-arm tasks also check arm-against-arm contact and joint stability, choosing among 4 × 4 elbow-sector pairs.</li>
</ul></div><div>
<ul>
<li><b>Search:</b> {len(sweep)} valid layouts on a coarse grid (100 mm targets, three families), then local refinement of the best three per class at 50 mm. Final scores use 36 arm angles.</li>
<li><b>Base:</b> Inspector Bots Super Mega Bot, 838 × 838 × 406 mm, 432 mm wheelbase, 16 in tyres, ~673 mm track (assumed), 109 kg, 113 kg payload rating. If yours is the ETH RobotX SMB build of this chassis, the numbers carry over.</li>
<li><b>Components:</b> Sunrise cabinet 500 × 483 × 190 mm, 23 kg (KUKA data sheet); Group 31 marine battery ~330 × 173 × 240 mm, ~28 kg; 2–3 kW inverter ~420 × 220 × 110 mm, ~6 kg. Geometry is concept-level: envelopes, not vendor CAD.</li>
<li><b>Not modelled:</b> dynamics (accelerations add to tip-over), tyre compliance (the base will rock: localise against the work with the wrist D415 before inserting), cable routing, arm-arm collisions in single-arm tasks.</li>
</ul></div></div>
<p class="note">Regenerate: <code>cd cad; python -m mobile_platform.sweep; python -m mobile_platform.refine; python -m mobile_platform.figures; python -m mobile_platform.report</code></p>
</section>
<script>window.__D={json.dumps(D)};</script>
<script>{JS}</script>
</body></html>"""
    (REP / "index.html").write_text(doc)
    print("wrote", REP / "index.html", "order", order, {k: round(100 * sc['balanced'][k]) for k in order})


if __name__ == "__main__":
    main()
