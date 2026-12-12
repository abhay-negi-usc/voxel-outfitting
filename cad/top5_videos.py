"""Standalone top-5 videos: one 1080p film per design that shows the design, the grasp interface, the mechanism
close-up (bench install + removal animation), the Newton contact-dynamics checks (grasp under a corner load, rev B
vs rev C; install with contact) and the lunar mobile-manipulator demo, with title, section and results cards.

    ../.venv/bin/python top5_videos.py [keys]     ->  out/top5_videos/<rank>_<key>_<slug>.mp4
Inputs: out/<key>/*.png, out/summary/closeup_key_*.png, out/videos/<key>_assembly.mp4,
out/sim/grasp/{wrench,insert}_<key>.mp4, out/sim/top5_<key>.mp4, sim/grasp/results/{summary.json,insert_*.npz},
out/sim/validate_top5.json.
"""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import textwrap
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from top5_folder import ORIGIN, SLUG, pick

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "out"
DST = OUT / "top5_videos"
RES = ROOT / "sim" / "grasp" / "results"
W, H, FPS = 1920, 1080, 30
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
INK, ACC, MUTED = (18, 18, 18), (227, 18, 11), (75, 85, 96)
STILLS = [("hero.png", "The panel on its voxel (overview)"), ("front.png", "Front view: what the robot sees"),
          ("states.png", "Open vs locked: the fastening mechanism"), ("section.png", "Section through a bore pin: the only load path"),
          ("detail.png", "Mechanism detail"), ("exploded.png", "Exploded view"),
          ("underside.png", "Back: Soll-E-style frame, alignment petals (rev C) and bore pins")]
GRASP_STILLS = [(OUT / "summary" / "closeup_key_anatomy.png", "Grasp interface rev C: cheeks centre the fingertip, then two Ø4 pegs per tip enter reamed sockets"),
                (OUT / "summary" / "closeup_key_section.png", "Section through a peg axis: push, pull, shear, twist and tipping moment go through the pegs, not friction")]


def font(sz, bold=False):
    return ImageFont.truetype(FONT_B if bold else FONT, sz)


def card(path: Path, lines: list[tuple[str, int, bool, tuple]], top=170, gap=18, width_chars=None):
    im = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W, 14], fill=ACC)
    y = top
    for text, sz, bold, col in lines:
        f = font(sz, bold)
        wrap = width_chars or max(20, int(1700 / (0.55 * sz)))
        for ln in (textwrap.wrap(text, wrap) or [""]):
            d.text((120, y), ln, font=f, fill=col)
            y += int(sz * 1.3)
        y += gap
    im.save(path)
    return path


def still(path: Path, img: Path, caption: str, header: str):
    im = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W, 14], fill=ACC)
    d.text((60, 34), header, font=font(26, True), fill=MUTED)
    d.text((60, 74), caption, font=font(34, True), fill=INK)
    src = Image.open(img).convert("RGB")
    src.thumbnail((W - 120, H - 170))
    im.paste(src, ((W - src.width) // 2, 140 + (H - 150 - src.height) // 2))
    im.save(path)
    return path


def run(cmd):
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def img_clip(png: Path, secs: float, out: Path):
    run(["ffmpeg", "-y", "-loop", "1", "-t", str(secs), "-i", str(png), "-vf", f"fps={FPS},format=yuv420p",
         "-c:v", "libx264", "-preset", "medium", "-crf", "20", str(out)])
    return out


def vid_clip(src: Path, out: Path, header: str | None, speed: float = 1.0):
    """Scale/pad any clip into 1920x1080 with a header strip (header None: full frame, no added text)."""
    if header is None:
        vf = f"setpts=PTS/{speed},scale={W}:{H}:force_original_aspect_ratio=decrease,pad={W}:{H}:(ow-iw)/2:(oh-ih)/2:black,fps={FPS},format=yuv420p"
        run(["ffmpeg", "-y", "-i", str(src), "-an", "-vf", vf, "-c:v", "libx264", "-preset", "medium", "-crf", "20", str(out)])
        return out
    hdr = header.replace(":", r"\:").replace("'", "’")
    vf = (f"setpts=PTS/{speed},scale={W}:{H - 70}:force_original_aspect_ratio=decrease,"
          f"pad={W}:{H}:(ow-iw)/2:70+(oh-70-ih)/2:white,"
          f"drawbox=x=0:y=0:w={W}:h=10:color=0xe3120b:t=fill,"
          f"drawtext=fontfile={FONT_B}:text='{hdr}':x=40:y=22:fontsize=30:fontcolor=0x121212,"
          f"fps={FPS},format=yuv420p")
    run(["ffmpeg", "-y", "-i", str(src), "-an", "-vf", vf, "-c:v", "libx264", "-preset", "medium", "-crf", "20", str(out)])
    return out


def grasp_lines(key: str) -> list[str]:
    p = RES / "summary.json"
    if not p.exists():
        return ["Grasp-wrench results not available."]
    s = {(r["key"], r["rev"], r["grip_N"]): r for r in json.loads(p.read_text())["summary"]}
    out = []
    b = s.get((key, "B", 100.0))
    c = s.get((key, "C", 100.0))
    c20 = s.get((key, "C", 20.0))
    if b:
        out.append(f"Rev B (pads + V-rib), 100 N grip: {b['held']}/{b['cases']} load cases held; first slip at "
                   f"{b['min_F_slip_N']:.0f} N on the corner ({b['M_slip_Nm']:.1f} N·m)" if b["min_F_slip_N"] else
                   f"Rev B (pads + V-rib), 100 N grip: held all {b['cases']} cases")
        if b["min_F_lost_N"]:
            out[-1] += f"; part lost at {b['min_F_lost_N']:.0f} N"
    if c:
        out.append(f"Rev C (peg-lock), 100 N grip: {c['held']}/{c['cases']} cases held up to 150 N on the corner "
                   f"(≈{150 * c['r_grip_mm'] / 1000:.0f} N·m); peak rotation {c['max_peak_rot_deg']:.1f}° (socket play + contact compliance)")
    if c20:
        out.append(f"Rev C at the 2F-85's minimum 20 N grip: {c20['held']}/{c20['cases']} held to 150 N: the pegs, not friction, carry the load")
    return out


def insert_lines(key: str) -> list[str]:
    import numpy as np  # noqa
    sys.path.insert(0, str(ROOT / "sim"))
    from grasp.insert_report import report
    f = RES / f"insert_C_{key}.npz"
    if not f.exists():
        return ["Install results not available."]
    out = []
    for r in report(f):
        if r["seated"]:
            out.append(f"{r['case']}: seated (pins within {max(r['pin_offset_mm']):.1f} mm of the bore centres); "
                       f"grasp moved {r['slip_rot_deg']:.2f}° in the fingers")
        elif r["stalled"]:
            out.append(f"{r['case']}: stalled on the frame/neighbour at the 40 N push limit (the cell backs off and "
                       f"retries); grasp held, {r['slip_rot_deg']:.2f}° in the fingers")
        else:
            out.append(f"{r['case']}: NOT seated (feet {max(r['feet_z_mm']):.1f} mm up)")
    fb = RES / f"insert_B_{key}.npz"
    if fb.exists():
        rb = {r["case"]: r for r in report(fb)}
        lost = [c for c, r in rb.items() if r["lost"]]
        out.append("Same runs with the rev B grasp: " + ("part lost in " + ", ".join(lost) if lost else
                   "max " + f"{max(r['slip_rot_deg'] for r in rb.values()):.2f}° in the fingers"))
    return out


def lunar_line(key: str) -> str:
    p = OUT / "sim" / "validate_top5.json"
    if not p.exists():
        return ""
    v = json.loads(p.read_text()).get(key, {})
    if not v:
        return ""
    gap = v["min_arm_arm_m"] * 1e3 if v.get("min_arm_arm_m") is not None else None
    plat = v["min_arm_platform_m"] * 1e3 if v.get("min_arm_platform_m") is not None else None
    s = "Lunar demo (Newton, dual iiwa 14 on the layout H platform): "
    if gap is not None:
        s += f"{len(v.get('arms', []))} arm(s); closest arm-to-arm {gap:.0f} mm"
    if plat is not None:
        s += f", arm-to-platform {plat:.0f} mm"
    return s + " (real iiwa collision geometry)."


def make(key: str, rank: int, score: float, info: dict, title: str, tmp: Path) -> Path:
    clips = []
    n = 0

    def nxt(suffix=".mp4"):
        nonlocal n
        n += 1
        return tmp / f"{key}_{n:02d}{suffix}"

    fam = key.split("-")[0]
    clips.append(img_clip(card(nxt(".png"), [
        (f"Round 2 · rank {rank} of 8 · score {score:.2f}", 30, False, MUTED),
        (title, 64, True, INK),
        (info.get("tagline", ""), 34, False, INK),
        (f"Derived from {ORIGIN.get(fam, info.get('derived_from', ''))}", 28, False, MUTED),
        ("In this film: 1 design · 2 grasp interface · 3 mechanism close-up (install + removal) · 4 contact dynamics: "
         "grasp under a corner load · 5 contact dynamics: install · 6 lunar mobile-manipulator demo · results", 26, False, MUTED),
    ]), 6.0, nxt()))
    sec = lambda num, head, sub: img_clip(card(nxt(".png"), [(f"{num}", 40, True, ACC), (head, 58, True, INK),
                                                             (sub, 30, False, MUTED)], top=330), 4.0, nxt())
    clips.append(sec(1, "The design", info.get("principle", "")[:420] + ("…" if len(info.get("principle", "")) > 420 else "")))
    for f, cap in STILLS:
        p = OUT / key / f
        if p.exists():
            clips.append(img_clip(still(nxt(".png"), p, cap, f"{title}"), 3.5, nxt()))
    clips.append(sec(2, "Grasp interface (rev C, peg-lock)", "Every key and squeeze tab on every design now takes the "
                     "same peg-lock fingertips: the grasp is held by shape, so a load on the far corner cannot lever the "
                     "panel out of the fingers."))
    for p, cap in GRASP_STILLS:
        if p.exists():
            clips.append(img_clip(still(nxt(".png"), p, cap, "Grasp interface"), 4.0, nxt()))
    v = OUT / "videos" / f"{key}_assembly.mp4"
    if v.exists():
        clips.append(sec(3, "Mechanism close-up", "Bench animation: install and removal by the two arms, with a live "
                         "section or plan view of the fastening mechanism (red)."))
        clips.append(vid_clip(v, nxt(), f"{title}: install + removal, mechanism close-up (right)"))
    w = OUT / "sim" / "grasp" / f"wrench_{key}.mp4"
    if w.exists():
        clips.append(sec(4, "Contact dynamics: grasp under a corner load", "Newton + MuJoCo-Warp on the lab GPU PC. The "
                         "part hangs in the fingertips by contact only; load-unload cycles of 10, 20 … 150 N on its far "
                         "corner. Left: the old V-rib grasp. Right: the peg-lock grasp."))
        clips.append(vid_clip(w, nxt(), f"{title}: same corner load on the old (left) and new (right) grasp"))
    i = OUT / "sim" / "grasp" / f"insert_{key}.mp4"
    if i.exists():
        clips.append(sec(5, "Contact dynamics: install", "Carried only by fingertip contact on a compliant (impedance) "
                         "wrist from a 10/6 mm, 2° start error: the petals steer, the pins find the bores, then a 30 N "
                         "press at the centre seats the far side."))
        clips.append(vid_clip(i, nxt(), f"{title}: install with contact dynamics (rev C grasp)"))
    lv = OUT / "sim" / f"top5_{key}.mp4"
    if lv.exists():
        clips.append(sec(6, "Lunar mobile-manipulator demo", "Dual iiwa 14 + 2F-85 + D415 on the layout H platform, "
                         "lunar gravity, installing the panel on a voxel wall whose eight neighbouring sites already "
                         "carry the same panel. While the mechanism actuates, an inset shows it in an X-ray view and in section."))
        clips.append(vid_clip(lv, nxt(), None))       # the clip carries only the design name + mechanism inset
    res = [("Results", 52, True, INK), ("Grasp under a corner load (Newton contact dynamics, 10 load cases)", 30, True, ACC)]
    res += [("• " + s, 26, False, INK) for s in grasp_lines(key)]
    res += [("Install with contact dynamics (rev C grasp, compliant wrist)", 30, True, ACC)]
    res += [("• " + s, 26, False, INK) for s in insert_lines(key)]
    ll = lunar_line(key)
    if ll:
        res += [("Lunar demo", 30, True, ACC), ("• " + ll, 26, False, INK)]
    res += [("Concept-level: simplified 2F-85 and primitives for contact; fastener internals scripted, not simulated.", 22, False, MUTED)]
    clips.append(img_clip(card(nxt(".png"), res, top=60, gap=10, width_chars=120), 12.0, nxt()))
    lst = tmp / f"{key}_list.txt"
    lst.write_text("".join(f"file '{c}'\n" for c in clips))
    DST.mkdir(parents=True, exist_ok=True)
    out = DST / f"{rank}_{key}_{SLUG[key]}.mp4"
    run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", str(lst), "-c:v", "libx264", "-preset", "medium",
         "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)])
    return out


def main(keys):
    top, score = pick()
    info = {r["key"]: r for r in json.loads((OUT / "round2.json").read_text())}
    with tempfile.TemporaryDirectory() as td:
        for rank, k in enumerate(top, 1):
            if keys and k not in keys:
                continue
            p = make(k, rank, score[k], info[k]["info"], info[k]["title"], Path(td))
            dur = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(p)],
                                 capture_output=True, text=True).stdout.strip()
            print("wrote", p, f"{float(dur):.0f} s")


if __name__ == "__main__":
    main(sys.argv[1:])
