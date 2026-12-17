"""Lunar showcase videos -> out/lunar_showcase/

1_top4_panels.mp4   one rover with a lidded panel container on each side drives the shared transport leg, then
                    the frame splits 2x2 as the arm reaches into the container: each quadrant is one of the four
                    leading panel designs (own grasp, pick, carry, install, lock). Only the design names as text.
2_large_box_M1.mp4  the same rover installing the leading 2x3 box (M1) held by both arms, with the design name
                    and the labelled mechanism cutaway inset while the box is pushed home.

Inputs (sim venv):
    .venv/bin/python -m lunar.run showcase:R2-RD --clean                  # full run: the shared transport leg
    .venv/bin/python -m lunar.run showcase:<key> --clean --from 12.5      # the other three, from the split
    LUNAR_CONTAINERS=1 .venv/bin/python -m lunar.run box2 --clean --tag showcase
Then:  ../.venv/bin/python lunar_showcase.py [--panels] [--box]
"""
from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "out" / "sim"
DST = ROOT / "out" / "lunar_showcase"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
TOP4 = ["R2-RD", "R3-RD", "R1-RD", "R3"]
T_SPLIT = 12.5
ZOOM = 0.9                    # split transition: the full frame shrinks into the first quadrant [s]
GAP = 4                       # px between quadrants


def titles():
    t = {r["key"]: r["title"] for r in json.loads((ROOT / "out" / "round2.json").read_text())}
    t.update({r["key"]: r["title"] for r in json.loads((ROOT / "out" / "boxes_multi.json").read_text())})
    return t


def text_layer(size, text, px, xy):
    W, H = size
    f = ImageFont.truetype(FONT_B, px)
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.text((xy[0] + 2, xy[1] + 2), text, font=f, fill=(0, 0, 0, 210))
    im = im.filter(ImageFilter.GaussianBlur(max(2, px // 10)))
    ImageDraw.Draw(im).text(xy, text, font=f, fill=(255, 255, 255, 255))
    return im


class Clip:
    """Frames of one run's raw video by time (holds the last frame past the end)."""
    def __init__(self, key):
        self.mj = json.loads((SIM / f"showcase_{key}_mech.json").read_text())
        self.f0 = self.mj.get("frame0", 0)
        self.rd = imageio.get_reader(SIM / f"showcase_{key}_raw.mp4")
        self.it = iter(self.rd)
        self.i, self.cur, self.done = self.f0 - 1, None, False

    def at(self, t):
        want = int(round(t * 30))
        while not self.done and self.i < want:
            try:
                self.cur = next(self.it)
                self.i += 1
            except StopIteration:
                self.done = True
        return self.cur

    @property
    def end(self):
        return (self.f0 + len(self.mj["frames"])) / 30.0


def panels(bare: bool = False):
    """bare: no text at all (for slides) -> out/lunar_showcase/bare/1_top4_panels.mp4, no posters."""
    tt = titles()
    clips = {k: Clip(k) for k in TOP4}
    W, H = 1920, 1080
    qw, qh = (W - GAP) // 2, (H - GAP) // 2
    pos = [(0, 0), (qw + GAP, 0), (0, qh + GAP), (qw + GAP, qh + GAP)]
    blank = Image.new("RGBA", (qw, qh), (0, 0, 0, 0))
    labels = {k: blank if bare else text_layer((qw, qh), tt[k], 26, (22, 16)) for k in TOP4}
    head = Image.new("RGBA", (W, H), (0, 0, 0, 0)) if bare else text_layer((W, H), "Top four panel designs", 40, (40, 30))
    t_end = max(c.end for c in clips.values()) + 1.5
    out = (DST / "bare" if bare else DST) / "1_top4_panels.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    wr = imageio.get_writer(out, fps=30, codec="libx264", quality=8, macro_block_size=8, ffmpeg_params=["-preset", "medium"])
    n = int(t_end * 30)
    posters = {}
    for i in range(n):
        t = i / 30.0
        canvas = Image.new("RGB", (W, H), (12, 12, 14))
        if t < T_SPLIT:
            im = Image.fromarray(clips[TOP4[0]].at(t)).convert("RGBA")
            im.alpha_composite(head)
            canvas = im.convert("RGB")
        else:
            u = min((t - T_SPLIT) / ZOOM, 1.0)
            u = u * u * (3 - 2 * u)
            for k, (x, y) in zip(TOP4[1:], pos[1:]):
                q = Image.fromarray(clips[k].at(t)).resize((qw, qh), Image.LANCZOS).convert("RGBA")
                q.alpha_composite(labels[k])
                if u < 1:
                    q.putalpha(int(255 * u))
                canvas.paste(q, (x, y), q)
            first = Image.fromarray(clips[TOP4[0]].at(t)).convert("RGBA")
            sw, sh = int(W + (qw - W) * u), int(H + (qh - H) * u)
            f = first.resize((sw, sh), Image.LANCZOS)
            a = min(max((t - T_SPLIT - ZOOM) / 0.4, 0.0), 1.0)      # its name fades in once it sits in its quadrant
            if a > 0:
                lab = labels[TOP4[0]].copy()
                lab.putalpha(lab.getchannel("A").point(lambda v: int(v * a)))
                f.alpha_composite(lab)
            canvas.paste(f.convert("RGB"), (0, 0))
        wr.append_data(np.asarray(canvas))
        for tag, ts in (("transport", 8.0), ("pick", T_SPLIT + 6.5), ("install", 38.0)):
            if not bare and tag not in posters and t >= ts:
                posters[tag] = DST / f"1_top4_panels_{tag}.jpg"
                canvas.save(posters[tag], quality=90)
        if i % 300 == 0:
            print(f"panels frame {i}/{n}", flush=True)
    wr.close()
    print("wrote", out, f"{t_end:.1f} s")
    return out


def box():
    import lunar_mech_overlay as LO
    DST.mkdir(parents=True, exist_ok=True)
    base = "box2_M1_showcase"
    out = LO.compose("M1", titles()["M1"], base=base, out_dir=DST)
    dst = DST / "2_large_box_M1.mp4"
    out.replace(dst)
    for p in DST.glob(f"{base}_*.jpg"):
        p.replace(DST / "2_large_box_M1_poster.jpg")
    print("wrote", dst)
    return dst


def small_copies():
    d = DST / "720p"
    d.mkdir(exist_ok=True)
    for f in sorted(DST.glob("*.mp4")):
        subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", str(f), "-vf", "scale=1280:-2", "-c:v", "libx264",
                        "-crf", "23", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                        str(d / f.name)], check=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--panels", action="store_true")
    ap.add_argument("--box", action="store_true")
    a = ap.parse_args()
    both = not (a.panels or a.box)
    if a.panels or both:
        panels()
    if a.box or both:
        box()
    small_copies()
