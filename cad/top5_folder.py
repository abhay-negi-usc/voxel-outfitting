"""Assemble out/top5/: the five highest-scoring Round 2 panels (which cover every family the reviewer picked),
with intuitively named images, the standalone film (design, mechanism close-up, Newton contact checks, lunar demo;
from top5_videos.py), the lunar demo alone, and 720p copies of the films in out/top5/videos/.

    ../.venv/bin/python top5_folder.py   (after build_round2.py, sim/lunar run top5:<key>, newton_replay.py, top5_videos.py)
"""
from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "out"
DST = OUT / "top5"

SLUG = {"R2-RD": "hold-and-turn-bore-cams_flat-face", "R3-RD": "squeeze-release-bore-pins_flat-face",
        "R1-RD": "hub-twist-bore-cams_flat-face", "R3": "squeeze-release-bore-pins",
        "R1": "hub-twist-bore-cams", "R2": "hold-and-turn-bore-cams"}
ORIGIN = {"R1": "C19 (reviewer's favourite: grasp point = actuation point)",
          "R2": "C6 + C19-style bore cams (reviewer: hold at centre, actuate each fastening point with arm 2)",
          "R3": "C15 (reviewer's preferred squeeze concept; C7's grasp)"}
IMAGES = [("hero.png", "1_overview"), ("front.png", "2_front-view"), ("states.png", "3_open-vs-locked"),
          ("section.png", "4_section-through-bore-pin"), ("detail.png", "5_mechanism-detail"),
          ("exploded.png", "6_exploded"), ("underside.png", "7_back-frame-and-petals")]


def pick(n=5):
    st = json.loads((OUT / "round2_study.json").read_text())
    return [r["key"] for r in st["ranking"]][:n], {r["key"]: r["score"] for r in st["ranking"]}


def main():
    keys, score = pick()
    titles = {r["key"]: r["title"] for r in json.loads((OUT / "round2.json").read_text())}
    if DST.exists():
        shutil.rmtree(DST)
    DST.mkdir(parents=True)
    lines = ["# Round 2 top 5 panel designs",
             "",
             "Ranked by the Round 2 down-select score (report tab \"Round 2 · down-select\"). The top five cover every "
             "family the reviewer picked: C19 (R1), C6 + C19 cams (R2) and C15 (R3). R2's standard version ties R1 "
             "at 4.15 and is sixth; R1 standard is kept as the reviewer's favourite.",
             "",
             "Each folder: `<key>_full-film.mp4`, a standalone film with title and section cards, CAD stills, the "
             "peg-lock grasp close-ups, the bench install + removal animation with its mechanism close-up, two Newton "
             "contact-dynamics clips (the grasp under a corner load, old vs new grasp; the install carried by fingertip "
             "contact only), the lunar mobile-manipulator demo and a results card. Also `<key>_lunar-demo.mp4` (the "
             "lunar demo alone, Newton, layout H, lunar gravity) with its poster frame, and the CAD images. "
             "`videos/` has 720p copies of the five films for sharing.",
             "",
             "Grasp (rev C, 2026-12-10): every key and squeeze tab takes peg-lock fingertips (two Ø4 pegs per tip in "
             "reamed sockets), so a push on the panel's far corner cannot lever it out of the gripper. See "
             "`0_grasp-interface_peg-lock.png` and the report's \"Grasp validation\" tab.",
             "",
             "| Rank | Design | Score | From | Folder |", "|---|---|---|---|---|"]
    for i, k in enumerate(keys, 1):
        fam = k.split("-")[0]
        name = f"{i}_{k}_{SLUG[k]}"
        d = DST / name
        d.mkdir()
        for src, tag in IMAGES:
            p = OUT / k / src
            if p.exists():
                shutil.copy2(p, d / f"{k}_{tag}.png")
        film = OUT / "top5_videos" / f"{name}.mp4"
        if film.exists():
            shutil.copy2(film, d / f"{k}_full-film.mp4")
            vd = DST / "videos"
            vd.mkdir(exist_ok=True)
            subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", str(film), "-vf", "scale=1280:-2", "-c:v", "libx264",
                            "-preset", "slow", "-crf", "26", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                            str(vd / f"{name}.mp4")], check=True)
        else:
            print("missing film for", k)
        v = OUT / "sim" / f"top5_{k}.mp4"
        if v.exists():
            shutil.copy2(v, d / f"{k}_lunar-demo.mp4")
            js = OUT / "sim" / f"top5_{k}.json"
            if js.exists():
                post = json.loads(js.read_text()).get("poster")
                if post and (OUT / "sim" / post).exists():
                    shutil.copy2(OUT / "sim" / post, d / f"{k}_lunar-demo_poster.jpg")
        else:
            print("missing lunar video for", k)
        lines.append(f"| {i} | {titles[k]} | {score[k]:.2f} | {ORIGIN.get(fam, '')} | `{name}/` |")
    fam = OUT / "summary" / "r2_family.png"
    if fam.exists():
        shutil.copy2(fam, DST / "0_all-round2-designs_overview.png")
    for src, dst in (("closeup_key_anatomy.png", "0_grasp-interface_peg-lock.png"),
                     ("closeup_key_section.png", "0_grasp-interface_peg-lock_section.png")):
        if (OUT / "summary" / src).exists():
            shutil.copy2(OUT / "summary" / src, DST / dst)
    arch = OUT / "summary" / "r2_architecture.png"
    if arch.exists():
        shutil.copy2(arch, DST / "0_shared-frame-petals-pins_architecture.png")
    (DST / "README.md").write_text("\n".join(lines) + "\n")
    for p in sorted(DST.rglob("*")):
        print(p.relative_to(DST))


if __name__ == "__main__":
    main()
