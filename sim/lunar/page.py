"""Video page for the three lunar install simulations -> out/sim/page/ (index.html + vid/ + img/).

    cd sim && .venv/bin/python -m lunar.page
"""
from __future__ import annotations

import html
import json
import shutil
import subprocess

import imageio_ffmpeg
import numpy as np
from PIL import Image

from .paths import OUT

PAGE = OUT / "page"
ASSET_META = json.loads((OUT.parents[1] / "sim" / "assets" / "meta.json").read_text())
ORDER = [("panel", ASSET_META.get("panel_key", "C19")), ("box1", ASSET_META.get("box1_key", "B5")),
         ("box2", ASSET_META.get("large_key", "M2"))]
e = html.escape

CSS = """/* VOICE engineering demo reel: one line of finding, then the three videos, then how it was built
   IDEA a mission-ops video wall: three feeds from the lunar work site, each with its job card
   PICTURE the three simulation videos themselves (posters show the fastening moment)
   COLOUR black lunar sky ground in both themes, regolith greys, one signal red for the active step
   TYPE Source Serif 4 headings, Inter text (same family as the platform and hardware reports)
   LAYOUT title + facts across; three video cards stacked large with job cards beside; build notes last */
:root{color-scheme:dark;--bg:#07090b;--ink:#eef1f3;--mute:#a7b0b8;--rule:#262d33;--panel:#11161a;--red:#e3120b}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Inter,system-ui,sans-serif;overflow-x:clip}
.band{padding:clamp(24px,4vw,52px) max(5vw,16px);max-width:1320px;margin:0 auto}
h1,h2{font-family:"Source Serif 4",Georgia,serif;font-weight:600;line-height:1.08;letter-spacing:-.01em;text-wrap:balance;margin:0 0 10px}
h1{font-size:clamp(30px,4.2vw,48px)}h2{font-size:clamp(22px,2.4vw,30px)}h3{font-size:16px;margin:14px 0 6px}
p,li{max-width:74ch}.lede{color:var(--mute);font-size:18px;margin:0}
.tab{display:inline-block;background:var(--red);color:#fff;font-weight:600;font-size:14px;padding:4px 10px;margin-bottom:14px}
.facts{display:grid;grid-template-columns:repeat(auto-fit,minmax(11em,1fr));gap:14px;margin:22px 0 0}
.facts div{border-top:2px solid var(--rule);padding-top:8px}.facts b{display:block;font-size:20px}.facts span{color:var(--mute);font-size:14px}
.vid{display:grid;grid-template-columns:minmax(0,2.1fr) minmax(0,1fr);gap:22px;align-items:start;padding-block:26px;border-top:1px solid var(--rule)}
video{display:block;width:100%;height:auto;aspect-ratio:16/9;background:#000;border-radius:6px}
.job{background:var(--panel);border-radius:6px;padding:16px 18px}
.job .k{display:inline-block;font-weight:700;background:var(--ink);color:var(--bg);padding:2px 8px;border-radius:4px;margin-right:8px}
.job ol{padding-left:1.2em;margin:6px 0 0}.job li{margin:4px 0}.job .m{color:var(--mute);font-size:14px}
.kv{display:grid;grid-template-columns:auto minmax(0,1fr);gap:4px 12px;font-size:14px;margin-top:10px}
.kv dt{color:var(--mute)}.kv dd{margin:0;font-variant-numeric:tabular-nums}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{text-align:left;padding:6px 8px;border-bottom:1px solid var(--rule);vertical-align:top}td.n,th.n{text-align:right;white-space:nowrap}.scroll{overflow-x:auto}.m{color:var(--mute);font-size:14px}
.grid2{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:28px}
ul{padding-left:1.1em}code{font-size:14px;overflow-wrap:anywhere}a{color:#7cc4e8}
.axgrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(16em,1fr));gap:18px;margin-top:22px}
.axcard img,.axcard video{width:100%;border-radius:6px;display:block;margin-top:6px}
@media(max-width:860px){.vid,.grid2{grid-template-columns:minmax(0,1fr)}}
"""


def _bom():
    try:
        from . import robot as RB, tslot as TS
        return TS.bom(RB.design())
    except Exception:  # noqa: BLE001
        return None


def revision_html():
    """Layout history F -> G -> H on the 13-task CONOPS set (planner) + Newton validation of H + the T-slot build."""
    try:
        search = json.loads((OUT / "conops_search.json").read_text())
        F = next(r for r in search if r.get("ok") and r["spec"].get("key") == "F")["agg"]
        G = json.loads((OUT / "conops_G.json").read_text())["agg"]
        H = json.loads((OUT / "conops_H.json").read_text())["agg"]
        V = json.loads((OUT / "validate_H.json").read_text())
        VG = json.loads((OUT / "validate_G.json").read_text())
    except (OSError, StopIteration, KeyError):
        return ""
    mm = lambda v: f"{v * 1000:.0f} mm"
    for a, f in ((G, "platform_G.json"), (H, "platform.json")):     # ballast already on the spec + any extra sized
        bal = json.loads((OUT.parents[1] / "sim" / "assets" / f).read_text()).get("ballast", {})
        a["bf0"], a["br0"] = bal.get("front", 0.0), bal.get("rear", 0.0)
    cols = (F, G, H)
    rows = [("Install tasks the planner can do, of 13", lambda a: f"{round(a['feasible'] * 13)}"),
            ("Closest approach, arm to arm", lambda a: mm(a["c_aa_min"])),
            ("Closest approach, arm to platform", lambda a: mm(a["c_ap_min"])),
            ("Closest approach, carried payload to robot", lambda a: mm(a["c_pl_min"])),
            ("Smallest joint-limit margin", lambda a: f"{a['jm_min']:.0f}°"),
            ("Lowest manipulability during insertion", lambda a: f"{a['w_min']:.2f}"),
            ("Ballast for a 50 mm tip margin incl. the 220 N push",
             lambda a: f"{a['ballast_front'] + a.get('bf0', 0):.0f} + {a['ballast_rear'] + a.get('br0', 0):.0f} kg"),
            ("Overall width", lambda a: f"{a['width']:.2f} m")]
    tr = "".join(f"<tr><td>{e(n)}</td>" + "".join(f"<td class=n>{'<b>' if k == 2 else ''}{e(f(a))}"
                                                     f"{'</b>' if k == 2 else ''}</td>" for k, a in enumerate(cols))
                 + "</tr>" for n, f in rows)
    names = (("Panel (C24)", "panel"), ("Single box (B3)", "box1"), ("2×3 box (M1)", "box2"))
    vr = "".join(f"<tr><td>{e(k)}</td><td class=n>{V[s]['min_arm_arm_m'] * 1000:.0f} mm</td><td class=n>"
                 f"{V[s]['min_arm_platform_m'] * 1000:.0f} mm</td><td class=n>{V[s]['max_tracking_deg']:.1f}°</td>"
                 f"<td class=n>{max(p['pos_mm'] for p in V[s]['placement'].values()):.1f} mm</td>"
                 f"<td class=n>{VG[s]['min_arm_arm_m'] * 1000:.0f} / {VG[s]['min_arm_platform_m'] * 1000:.0f} mm</td></tr>"
                 for k, s in names)
    b = _bom()
    bom = ""
    if b:
        lines = "".join(f"<tr><td>{e(c['profile'])} extrusion</td><td class=n>{c['length_mm']} mm</td>"
                        f"<td class=n>{c['qty']}</td></tr>" for c in b["cuts"])
        lines += "".join(f"<tr><td>Aluminium {e(p['part'])} mm</td><td class=n></td><td class=n>{p['qty']}</td></tr>"
                         for p in b["plates"])
        lines += f"<tr><td>Corner brackets + T-nuts (approx.)</td><td class=n></td><td class=n>{b['corner_brackets']}</td></tr>"
        bom = (f"<h3>Cut list, both mounts</h3><div class=scroll><table><thead><tr><th>Part</th><th class=n>Length</th>"
               f"<th class=n>Qty</th></tr></thead><tbody>{lines}</tbody></table></div><p class=m>{b['total_length_m']:.1f} m "
               f"of 45-series extrusion, about {b['mass_kg']:.0f} kg of mount structure. All extrusion cuts are square; "
               f"the only machined parts are flat drilled plates.</p>")
    return f"""<section class="band" id="mounts"><h2>Layout H: the arm mounts rebuilt from standard T-slot extrusion</h2>
<p class="lede">Layout G placed the arms well, but its compound-angle mounts (20° tilt plus 30° toe-out) needed custom wedges. Layout H keeps the idea of arms that come at the work from the sides, using only square-cut 45-series extrusion and flat aluminium plates. I searched 504 buildable mount layouts and refined 180 of them against the same 13 install tasks.</p>
<div class="grid2"><div><img src="img/mount_a.jpg" alt="Layout H robot from the front: two T-slot towers at the front corners of the deck carry the arms on vertical plates" style="width:100%;border-radius:6px">
<img src="img/mount_b.jpg" alt="Close-up of one T-slot arm tower: four posts on a base plate and outrigger rails, the arm bolted to the vertical adapter plate" style="width:100%;border-radius:6px;margin-top:12px"></div>
<div><h3>How it is built</h3><ul>
<li>Each arm bolts to a 15 mm flat adapter plate on the front face of a four-post 45×45 tower. The arm's base axis (A1) is horizontal.</li>
<li>Each tower is turned 60° outward on the deck, so the arms point forward-and-out. The angle comes from where the tower's 10 mm base plate is bolted, not from angled parts.</li>
<li>Mount centres sit 0.38 m ahead of the base centre, ±0.32 m to the side and 0.45 m above the deck. Two 45×90 rails laid flat across the deck carry each tower where it overhangs the deck edge.</li>
<li>Same ballast bins as G: 140 kg front, 100 kg rear.</li></ul>{bom}</div></div>
<div class="grid2" style="margin-top:22px"><div><h3>Planner, 13 install tasks</h3><div class="scroll"><table><thead><tr><th></th><th class=n>F</th><th class=n>G</th><th class=n>H</th></tr></thead><tbody>{tr}</tbody></table></div>
<p class="m">F: the original front-facing pair. G: compound-angle mounts, needs special parts. H: the T-slot build shown here.</p></div>
<div><h3>Newton simulation of the three videos (layout H)</h3><div class="scroll"><table><thead><tr><th>Video</th><th class=n>Arm–arm</th><th class=n>Arm–platform</th><th class=n>Tracking</th><th class=n>Placement</th><th class=n>G, for reference</th></tr></thead><tbody>{vr}</tbody></table></div>
<p class="m">Closest approach between the iiwa's own collision spheres (Menagerie model) and the platform, including the T-slot towers, in the simulated state, every frame. The G column gives arm–arm / arm–platform. The comparison also tried flat-topped towers (A1 vertical): at best 11 of 13 installs. Rebuilding G's own angle with machined cheek plates raised it about 9 cm, and it then managed 10 of 13.</p></div></div></section>"""


AXES_ORDER = [("fwd", "Forward"), ("diag", "Diagonal, 45° out"), ("d60", "Diagonal, 60° out"), ("side", "Sideways"),
              ("up", "Upward")]


def _built_h(pr):
    try:
        from . import tslot as TS
        return max(pr["h_p"], TS.min_height(pr["alpha"], pr["beta"], pr["x_m"], pr["y_m"]))
    except Exception:  # noqa: BLE001
        return pr["h_p"]


def axes_html():
    """Arm base axis direction comparison: best T-slot layout per direction, planner + Newton + 2x3 box video."""
    AX = OUT / "axes"
    if not (AX / "spec_fwd.json").exists():
        return ""
    D = {}
    for k, lab in AXES_ORDER:
        try:
            spec = json.loads((AX / f"spec_{k}.json").read_text())
            full = json.loads((AX / f"conops_{k}.json").read_text())
            agg = full["agg"]
            V = {}
            for sc in ("panel", "box1", "box2"):
                f = AX / f"validate_{k}_{sc}.json"
                if f.exists():
                    V.update(json.loads(f.read_text()))
        except (OSError, KeyError):
            continue
        tasks = full.get("tasks", [])
        agg["park_ok_n"] = sum(1 for t in tasks if t.get("park_ok"))
        cps = [t["c_park"] for t in tasks if "c_park" in t and np.isfinite(t["c_park"])]
        agg["c_park_min"] = min(cps) if cps else None
        D[k] = dict(lab=lab, spec=spec, agg=agg, V=V)
    if not D:
        return ""
    mm = lambda v: "–" if v is None else f"{v * 1000:.0f} mm"
    best = lambda key, hi=True: (max if hi else min)(D, key=lambda k: (D[k]["agg"].get(key) or -1e9) * (1 if hi else -1))
    def row(name, f):
        return f"<tr><td>{e(name)}</td>" + "".join(f"<td class=n>{f(D[k])}</td>" for k in D) + "</tr>"
    def vmin(d, key):
        vals = [v[key] for v in d["V"].values()]
        return min(vals) if vals else None
    p = lambda d: d["spec"]["params"]
    rows = [
        row("Mount centre: ahead / to the side / above the deck",
            lambda d: f"{p(d)['x_m']:.2f} / ±{p(d)['y_m']:.2f} / {_built_h(p(d)):.2f} m"),
        row("Install tasks the planner can do, of 13", lambda d: f"<b>{round(d['agg']['feasible'] * 13)}</b>"),
        row("Planner: closest approach, arm to arm", lambda d: mm(d["agg"]["c_aa_min"])),
        row("Planner: closest approach, arm to platform", lambda d: mm(d["agg"]["c_ap_min"])),
        row("Planner: closest approach, carried payload to robot", lambda d: mm(d["agg"]["c_pl_min"])),
        row("Planner: tasks with a collision-free parking move, of 13", lambda d: f"{d['agg']['park_ok_n']}"),
        row("Planner: closest approach while parking", lambda d: mm(d["agg"]["c_park_min"])),
        row("Planner: lowest manipulability during insertion", lambda d: f"{d['agg']['w_min']:.2f}"),
        row("Planner: median manipulability during insertion", lambda d: f"{d['agg']['w_med']:.2f}"),
        row("Planner: median stand-off from the wall", lambda d: f"{d['agg']['d_med']:.2f} m"),
        row("Ballast for a 50 mm tip margin incl. the 220 N push",
            lambda d: f"{d['agg']['ballast_front'] + d['spec'].get('ballast', {}).get('front', 0) * (d['agg']['ballast_front'] == 0):.0f} + "
                      f"{d['agg']['ballast_rear'] + d['spec'].get('ballast', {}).get('rear', 0) * (d['agg']['ballast_rear'] == 0):.0f} kg"),
        row("Overall width / height", lambda d: f"{d['agg']['width']:.2f} / {d['agg']['height']:.2f} m"),
        row("Newton: closest arm to arm, 3 videos", lambda d: mm(vmin(d, "min_arm_arm_m"))),
        row("Newton: closest arm to platform, 3 videos", lambda d: mm(vmin(d, "min_arm_platform_m"))),
        row("Newton: installs simulated, of 3", lambda d: f"{len(d['V'])}"),
    ]
    rec = json.loads((OUT.parents[1] / "sim" / "assets" / "platform.json").read_text()).get("axis_key")
    head = "".join(f"<th class=n>{e(d['lab'])}{'<br><span class=tab style=\"margin:4px 0 0\">recommended</span>' if k == rec else ''}</th>"
                   for k, d in D.items())
    cards = ""
    for k, d in D.items():
        img = f"img/mount_a_{k}.jpg"
        vid = f"vid/box2_{ORDER[2][1]}_{k}.mp4"
        have_v = (PAGE / vid).exists()
        cards += (f"<div class=axcard><h3>{e(d['lab'])}</h3><img src=\"{img}\" alt=\"{e(d['lab'])} arm mounts on T-slot towers, "
                  f"robot seen from the front\" loading=lazy>"
                  + (f"<video controls muted playsinline preload=none poster=\"{img}\" src=\"{vid}\" aria-label=\"2×3 box "
                     f"install with the {e(d['lab'])} mounts\"></video>" if have_v else "<p class=m>No 2×3 box video: the planner found no feasible install at this site.</p>")
                  + "</div>")
    vf = AX / "verdict.html"
    verdict = vf.read_text() if vf.exists() else ""
    return f"""<section class="band" id="axes"><h2>Which way should the arm base axis point? Forward, diagonal, sideways or up</h2>
<p class="lede">Each direction got the same fine search: 128 T-slot layouts (mount position and height), scored on the 13 install tasks including the parking moves. The planner's arm model was corrected so that it encloses the simulated iiwa geometry. Below is the best layout for each direction, checked with the full planner and in Newton. Every one is built from square-cut 45-series extrusion and flat plates.</p>
<div class="scroll"><table><thead><tr><th></th>{head}</tr></thead><tbody>{''.join(rows)}</tbody></table></div>
<p class="m">Manipulability is normalised to the iiwa's best (1.0). Planner clearances use an arm envelope that encloses the Menagerie iiwa collision spheres (links 2–7; checked over 400 random poses). Newton figures use the Menagerie spheres in the simulated state, every frame, over the three video jobs.</p>
{verdict}
<div class="axgrid">{cards}</div></section>"""


def site_text(it, s):
    if it.get("seam"):
        return f"on the seam between rows {s['row'] + 1} and {s['row'] + 2}, column {s['col'] + 3}"
    return _site_text(it, s)


def _site_text(it, s):
    rows = sorted({s["row"] + i for i, _ in it["sites"]}) if isinstance(it.get("sites"), list) else [s["row"]]
    cols = sorted({s["col"] + j for _, j in it["sites"]}) if isinstance(it.get("sites"), list) else [s["col"]]
    r = f"row {rows[0] + 1}" if len(rows) == 1 else f"rows {rows[0] + 1}–{rows[-1] + 1}"
    c = f"column {cols[0] + 3}" if len(cols) == 1 else f"columns {cols[0] + 3}–{cols[-1] + 3}"
    return f"{r}, {c}"


def small_mp4(src, dst, crf=24):
    ff = imageio_ffmpeg.get_ffmpeg_exe()
    subprocess.run([ff, "-y", "-loglevel", "error", "-i", str(src), "-c:v", "libx264", "-preset", "slow", "-crf",
                    str(crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-an", str(dst)], check=True)


def main():
    (PAGE / "vid").mkdir(parents=True, exist_ok=True)
    (PAGE / "img").mkdir(parents=True, exist_ok=True)
    cards = []
    for scen, key in ORDER:
        meta = json.loads((OUT / f"{scen}_{key}.json").read_text())
        dst = PAGE / "vid" / f"{scen}_{key}.mp4"
        small_mp4(OUT / f"{scen}_{key}.mp4", dst)
        if dst.stat().st_size > 30 * 2 ** 20:
            small_mp4(OUT / f"{scen}_{key}.mp4", dst, crf=28)
        poster = PAGE / "img" / f"{scen}_{key}.jpg"
        Image.open(OUT / meta["poster"]).convert("RGB").resize((1280, 720)).save(poster, quality=84)
        cards.append((scen, key, meta, dst.stat().st_size))
    for k, _ in AXES_ORDER:            # axis comparison: 2x3 box videos + stills
        src = OUT / f"box2_{ORDER[2][1]}_{k}.mp4"
        if src.exists():
            small_mp4(src, PAGE / "vid" / src.name, crf=28)
        if (OUT / f"mount_a_{k}.jpg").exists():
            Image.open(OUT / f"mount_a_{k}.jpg").convert("RGB").resize((960, 600)).save(PAGE / "img" / f"mount_a_{k}.jpg", quality=82)
    for nm in ("mount_a", "mount_b"):
        if (OUT / f"{nm}.jpg").exists():
            Image.open(OUT / f"{nm}.jpg").convert("RGB").save(PAGE / "img" / f"{nm}.jpg", quality=84)
    info = ASSET_META["items"]
    large_key = ORDER[2][1]
    sites = info[large_key]["sites"]
    large_n = len(sites)
    large_label = f"{len({i for i, _ in sites})} rows × {len({j for _, j in sites})} columns"
    blocks = ""
    for scen, key, meta, size in cards:
        it = info[key]
        steps = "".join(f"<li>{e(s)}</li>" for s in it["install"])
        s = meta["site"]
        arms = {1: "one arm", 2: "both arms"}[len(s["arms"])]
        blocks += f"""
<section class="vid" id="{key.lower()}">
<video controls muted playsinline preload="metadata" poster="img/{scen}_{key}.jpg" src="vid/{scen}_{key}.mp4"
 aria-label="{e(meta['title'])}: Newton simulation of the install on the lunar voxel wall"></video>
<div class="job"><h2><span class="k">{key}</span>{e(it['title'].split('·', 1)[-1].strip())}</h2>
<p class="m">{e(it['tagline'])}</p>
<h3>Install steps (hardware study)</h3><ol>{steps}</ol>
<dl class="kv"><dt>Site</dt><dd>{site_text(it, s)} of the 5 × 5 wall face</dd>
<dt>Robot</dt><dd>{arms}, base {s['standoff']:.2f} m from the wall face</dd>
<dt>Payload</dt><dd>{it['mass_kg']:.1f} kg design mass ({it['mass_kg'] * 1.62:.0f} N on the Moon)</dd>
<dt>Video</dt><dd>{meta['duration']:.0f} s · {meta['frames']} frames · {size / 2 ** 20:.0f} MB</dd></dl></div>
</section>"""
    doc = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Lunar voxel assembly sim</title>
<meta name="claude:search" content="Three simulation videos of a dual-arm mobile robot assembling hardware onto a voxel lattice wall on lunar terrain, rendered with the Newton physics engine. Each video shows one fastening concept being installed, with its steps beside it. Reads like a mission video wall or robotics demo reel.">
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;600;700&family=Source+Serif+4:opsz,wght@8..60,600&display=swap" rel="stylesheet">
<style>{CSS}</style></head><body>
<header class="band"><span class="tab">Newton simulation · lunar surface</span>
<h1>Layout H: arms on standard T-slot towers install the top-ranked hardware on a lunar voxel wall</h1>
<p class="lede">Two KUKA LBR iiwa 14 arms with Robotiq 2F-85 grippers on a Super Mega Bot, now on T-slot towers that aim the arms forward and outward, with ballast (layout H, built from standard extrusion and flat plates),
simulated in Newton 1.8 with the MuJoCo-Warp solver at lunar gravity. Each video places one top candidate from the hardware study on an existing Hex Box wall: a {ORDER[0][1]} panel, a {ORDER[1][1]} single-voxel box and an {large_key} box spanning {large_n} voxels ({large_label}).</p>
<div class="facts"><div><b>1.62 m/s²</b><span>lunar gravity on every simulated body</span></div>
<div><b>600 Hz</b><span>physics rate (20 substeps per 30 fps frame)</span></div>
<div><b>14 + 16</b><span>iiwa joints + 2F-85 linkage joints under PD control</span></div>
<div><b>5 × 5 × 2</b><span>voxels in the existing wall, 308 mm pitch</span></div></div>
</header>
<main class="band" style="padding-top:0">{blocks}</main>
{revision_html()}
{axes_html()}
<section class="band"><div class="grid2"><div>
<h2>What is simulated</h2>
<ul><li>Both arms and grippers are articulated bodies in Newton, tracking joint targets from an analytic 7-DoF IK planner. The planner is calibrated against the Menagerie iiwa 14 model to 0.1 mm, collision-checked against the platform and the wall, and searches the base stand-off.</li>
<li>The base drives a terrain-following path as a kinematic root; the wheels spin to match. Payloads ride on the simulated gripper until fastened, then stay where the robot left them.</li>
<li>Not simulated: fastener internals and contact forces. Captions quote the hardware study's steps and force estimates.</li></ul></div><div>
<h2>Sources</h2>
<ul><li>iiwa 14 and 2F-85: MuJoCo Menagerie models (BSD). Voxel, panel and box geometry: the hardware study's STEP files. Platform: layout H, which rebuilds layout G's arm placement from T-slot extrusion; G was itself revised from layout F of the mobile-base study.</li>
<li>Terrain, boulders, starfield and Earth are procedural.</li>
<li>Regenerate: <code>cd sim; .venv/bin/python -m lunar.run panel</code> (also <code>box1</code>, <code>box2</code>), then <code>python -m lunar.page</code>.</li></ul></div></div></section>
</body></html>"""
    (PAGE / "index.html").write_text(doc)
    print("wrote", PAGE / "index.html", [(c[0], round(c[3] / 2 ** 20, 1)) for c in cards])


if __name__ == "__main__":
    main()
