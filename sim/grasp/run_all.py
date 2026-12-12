"""Run the whole grasp-wrench sweep sequentially (one GPU process at a time, as agreed for the shared GPU):
every design, rev B at 100 N and 235 N (2F-85 maximum), rev C at 100 N and 20 N (2F-85 minimum).
Usage: python -m grasp.run_all [--batch 10]   ->  grasp/results/<rev>_<grip>_<n>.npz, then grasp.analyze."""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).parent
RUNS = [("B", 100), ("C", 100), ("C", 20), ("B", 235)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", type=int, default=10)
    a = ap.parse_args()
    cases = json.loads((HERE / "grasp_cases.json").read_text())
    groups = []
    for arms in (1, 2):
        ks = [k for k in cases if cases[k]["arms"] == arms]
        groups += [ks[i:i + a.batch] for i in range(0, len(ks), a.batch)]
    files = []
    for rev, grip in RUNS:
        for n, ks in enumerate(groups):
            out = HERE / "results" / f"{rev}_{grip}_{n:02d}.npz"
            files.append(out)
            if out.exists():
                continue
            t = time.time()
            r = subprocess.run([sys.executable, "-m", "grasp.wrench", "--rev", rev, "--grip", str(grip), "--keys", *ks,
                                "--out", str(out)], capture_output=True, text=True)
            tail = [l for l in (r.stdout + r.stderr).splitlines() if "worlds" in l or "simulated" in l or "rror" in l]
            print(f"{rev} {grip} N batch {n} ({' '.join(ks)}): rc {r.returncode}, {time.time() - t:.0f} s | {' | '.join(tail)}", flush=True)
            if r.returncode:
                print((r.stdout + r.stderr)[-3000:], flush=True)
    subprocess.run([sys.executable, "-m", "grasp.analyze", *map(str, files), "--json", str(HERE / "results" / "summary.json")])
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
