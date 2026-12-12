"""Poster frames for the panel videos: one frame just before the install half ends (locked state).
Usage: ../.venv/bin/python posters.py [C1 ...]"""
from __future__ import annotations

import subprocess
import sys

import imageio_ffmpeg

import animate

FF = imageio_ffmpeg.get_ffmpeg_exe()


def poster(key: str) -> None:
    s = animate.SETUPS[key]()
    v = animate.OUT / f"{key}_assembly.mp4"
    out = animate.OUT / "posters" / f"{key}_poster.jpg"
    out.parent.mkdir(parents=True, exist_ok=True)
    t = max(s.duration - 0.4, 0.0)
    subprocess.run([FF, "-y", "-loglevel", "error", "-ss", f"{t:.2f}", "-i", str(v), "-frames:v", "1", "-q:v", "3",
                    str(out)], check=True)
    print(f"{key}: poster at {t:.1f} s")


if __name__ == "__main__":
    for k in [a.upper() for a in sys.argv[1:]] or [k for k in animate.SETUPS if k.startswith("C")]:
        poster(k)
