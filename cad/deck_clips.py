"""Label-free media for the project slide deck -> out/deck/

Every clip and still here has no text in the frame: the slides carry the words.

  transport.mp4     the rover with its two panel containers driving to the wall (shared leg of the showcase)
  top4_2x2.mp4      the four leading panel designs picked, carried and installed (2x2, from the split)
  box_M1.mp4        the leading 2x3 box (M1) carried by both arms and pushed onto the wall
  mech_<key>.mp4    looping X-ray + section view of each mechanism locking and unlocking (R2-RD, R3-RD, R1-RD, M1)
  grasp_R2-RD.mp4   friction (rev B) vs peg-lock (rev C) grasp under the same corner load cycles (Newton contact sim)
  *.jpg             a poster frame per clip; still_<key>_<view>.jpg: CAD renders with their caption strip cropped off

Inputs (made earlier; see sim/README.md and cad/README.md):
    out/sim/showcase_*_raw.mp4, out/sim/box2_M1_showcase_raw.mp4      (lunar.run ... --clean)
    deck_clips.py --panels runs lunar_showcase.panels(bare=True)          -> out/lunar_showcase/bare/
    ../.venv/bin/python newton_replay.py wrench R2-RD --bare                -> out/sim/grasp/wrench_R2-RD_bare.mp4
Usage:  ../.venv/bin/python deck_clips.py [--mech] [--panels] [--web] [--stills]   (no flag: all)
Each web clip is H.264, no audio, under 19 MB (the slide deck's limit is 20 MB a clip).
"""
from __future__ import annotations

import argparse
import math
import subprocess
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "out"
SIM = OUT / "sim"
DST = OUT / "deck"
RAW = DST / "raw"
CAP = 19e6                                   # bytes a clip
FPS = 30


def smooth(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def ramp(t, a, b):
    return smooth((t - a) / (b - a))


def lock_schedule(key: str):
    """(duration, p(t)) for a looping lock -> hold -> unlock cycle in the mechanism's own state units."""
    if key == "R2-RD":                       # key A, then key B, hold, both back
        T = 7.4
        return T, lambda t: (ramp(t, 0.8, 2.5) - ramp(t, 5.6, 6.9), ramp(t, 2.5, 4.2) - ramp(t, 5.6, 6.9))
    T = 7.0
    u = lambda t: ramp(t, 0.8, 3.4) - ramp(t, 5.2, 6.5)
    if key == "M1":                          # push depth: 30 mm out -> seated
        return T, lambda t: 30.0 * (1.0 - u(t))
    return T, u


def mech(keys=("R2-RD", "R3-RD", "R1-RD", "M1"), scale=1.6, orbit_deg=10.0):
    import lunar_mech_overlay as LO
    RAW.mkdir(parents=True, exist_ok=True)
    for key in keys:
        ins = LO.Inset(key, scale=scale, bare=True)
        T, p = lock_schedule(key)
        out = RAW / f"mech_{key}.mp4"
        wr = imageio.get_writer(out, fps=FPS, codec="libx264", quality=9, macro_block_size=1,
                                ffmpeg_params=["-preset", "medium", "-pix_fmt", "yuv420p"])
        n = int(round(T * FPS))
        for i in range(n):
            t = i / FPS
            img = ins.frame(p(t), orbit_deg * math.sin(2 * math.pi * t / T))
            w, h = img.size
            wr.append_data(np.asarray(img.convert("RGB").crop((0, 0, w // 2 * 2, h // 2 * 2))))
        wr.close()
        ins.close()
        print("wrote", out, n, "frames", flush=True)


def panels():
    import lunar_showcase as LS
    LS.panels(bare=True)


def encode(src: Path, dst: Path, width: int, t0: float | None = None, t1: float | None = None, crf: int = 22):
    """H.264 web copy under CAP bytes: CRF, capped at the average bitrate the size limit allows."""
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(src)],
                               capture_output=True, text=True, check=True).stdout)
    dur = (t1 if t1 is not None else dur) - (t0 or 0.0)
    kbps = int(CAP * 8 / dur / 1000 * 0.9)
    cut = (["-ss", f"{t0}"] if t0 else []) + (["-t", f"{dur}"] if t1 is not None else [])
    subprocess.run(["ffmpeg", "-y", "-v", "error", *cut, "-i", str(src), "-an", "-vf", f"scale={width}:-2:flags=lanczos",
                    "-c:v", "libx264", "-preset", "slow", "-crf", str(crf), "-maxrate", f"{kbps}k", "-bufsize", f"{2 * kbps}k",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(dst)], check=True)
    size = dst.stat().st_size
    assert size < 20e6, (dst, size)
    print(f"wrote {dst.name}: {dur:.1f} s, {size / 1e6:.1f} MB", flush=True)
    return dst


def poster(clip: Path, t: float):
    jpg = clip.with_suffix(".jpg")
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-ss", f"{t}", "-i", str(clip), "-frames:v", "1", "-q:v", "3", str(jpg)],
                   check=True)
    return jpg


def web():
    DST.mkdir(parents=True, exist_ok=True)
    T_SPLIT = 12.5
    jobs = [  # src, name, width, t0, t1, poster time
        (SIM / "showcase_R2-RD_raw.mp4", "transport", 1600, None, T_SPLIT - 0.1, 8.0),
        (OUT / "lunar_showcase" / "bare" / "1_top4_panels.mp4", "top4_2x2", 1280, T_SPLIT - 0.5, None, 26.0),
        (SIM / "box2_M1_showcase_raw.mp4", "box_M1", 1600, None, None, 27.0),
        (SIM / "grasp" / "wrench_R2-RD_bare.mp4", "grasp_R2-RD", 1600, None, None, 5.0),
    ] + [(RAW / f"mech_{k}.mp4", f"mech_{k}", 1600, None, None, 4.6) for k in ("R2-RD", "R3-RD", "R1-RD", "M1")]
    for src, name, w, t0, t1, tp in jobs:
        if not src.exists():
            print("missing", src)
            continue
        poster(encode(src, DST / f"{name}.mp4", w, t0, t1), tp)


def stills(items=(("C4", "hero"), ("R2-RD", "hero"), ("R2-RD", "underside"), ("M1", "hero")), strip=48):
    """CAD renders with the caption strip at the top cut off."""
    DST.mkdir(parents=True, exist_ok=True)
    for key, view in items:
        im = Image.open(OUT / key / f"{view}.png").convert("RGB")
        w, h = im.size
        im = im.crop((0, strip, w, h))
        im.save(DST / f"still_{key}_{view}.jpg", quality=90)
        print("wrote", f"still_{key}_{view}.jpg")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for f in ("mech", "panels", "web", "stills"):
        ap.add_argument(f"--{f}", action="store_true")
    a = ap.parse_args()
    every = not (a.mech or a.panels or a.web or a.stills)
    if a.mech or every:
        mech()
    if a.panels or every:
        panels()
    if a.stills or every:
        stills()
    if a.web or every:
        web()
