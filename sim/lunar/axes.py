"""Arm-axis direction comparison (forward / diagonal / sideways / upward, all T-slot builds).

    cd sim && PYTHONPATH=../cad .venv/bin/python -m lunar.axes pick      # best layout per direction -> specs
    python -m lunar.axes eval [keys]   # CPU: full planner check per direction
    python -m lunar.axes sim [keys]    # GPU: Newton validation, close-ups, 2x3 box video
"""
from __future__ import annotations

import json
import os
import subprocess
import sys

from .paths import OUT

AX = OUT / "axes"
LABEL = {"fwd": "Forward", "diag": "Diagonal, 45° out", "d60": "Diagonal, 60° out", "side": "Sideways", "up": "Upward"}
CAPTION = {"fwd": "Arms pointing forward (T-slot)", "diag": "Arms pointing diagonally (T-slot)", "d60": "Arms pointing 60° out (T-slot)",
           "side": "Arms pointing sideways (T-slot)", "up": "Arms pointing up (T-slot)"}


def pick():
    AX.mkdir(parents=True, exist_ok=True)
    r = json.loads((OUT / "conops_axes.json").read_text())
    out = {}
    for k in LABEL:
        ok = [x for x in r if x["ok"] and x["spec"]["key"] == k]
        best = max(ok, key=lambda x: (x["agg"]["feasible"], x["agg"]["score"]))
        a = best["agg"]
        spec = dict(best["spec"], key=k, name=LABEL[k], caption=CAPTION[k],
                    ballast=dict(front=a["ballast_front"], rear=a["ballast_rear"]), bins=True)
        (AX / f"spec_{k}.json").write_text(json.dumps(spec, indent=1))
        out[k] = dict(spec=spec, n=len(ok), agg=a)
        print(k, spec["params"], round(a["feasible"] * 13), round(a["score"], 3), spec["ballast"])
    return out


def _env(k):
    return dict(os.environ, LUNAR_SPEC=str(AX / f"spec_{k}.json"),
                PYTHONPATH=os.pathsep.join(filter(None, [os.environ.get("PYTHONPATH"), "../cad"])))


def eval_one(k):
    """CPU: full (non-FAST) planner evaluation -> out/sim/axes/conops_<k>.json"""
    code = ("import json; from lunar import conops as C, robot as RB; from lunar.paths import OUT; "
            f"r = C.eval_design(RB.load_spec()); (OUT / 'axes' / 'conops_{k}.json').write_text(json.dumps(r, default=float))")
    subprocess.run([sys.executable, "-c", code], env=_env(k), check=False)


def sim_one(k):
    """GPU: Newton validation of all three installs, close-up stills, 2x3 box video."""
    env, py = _env(k), sys.executable
    subprocess.run([py, "-m", "lunar.mount_still"], env=env, check=False)
    for scen in ("panel", "box1", "box2"):        # separately, so one infeasible site does not stop the rest
        subprocess.run([py, "-m", "lunar.validate", scen], env=env, check=False)
        f = OUT / f"validate_{k}.json"
        if f.exists():
            f.rename(AX / f"validate_{k}_{scen}.json")
    subprocess.run([py, "-m", "lunar.run", "box2"], env=env, check=False)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "pick"
    keys = sys.argv[2:] or list(LABEL)
    if cmd == "pick":
        pick()
    elif cmd == "eval":
        for k in keys:
            eval_one(k)
    elif cmd == "sim":
        for k in keys:
            sim_one(k)
