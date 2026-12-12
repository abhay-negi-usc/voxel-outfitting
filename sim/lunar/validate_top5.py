"""Newton validation (real Menagerie collision spheres) of the Round 2 top-5 lunar demos.
    .venv/bin/python -m lunar.validate_top5 [R1 ...]  -> ../out/sim/validate_top5.json (merged)"""
import json
import sys

from .paths import OUT
from .validate import validate

if __name__ == "__main__":
    f = OUT / "validate_top5.json"
    res = json.loads(f.read_text()) if f.exists() else {}
    for k in sys.argv[1:]:
        v = validate("top5:" + k)
        v.pop("series", None)
        res[k] = v
        print(f"{k}: arm-arm min {v['min_arm_arm_m'] * 1000:.0f} mm @ {v['t_arm_arm']:.1f}s, arm-platform min "
              f"{v['min_arm_platform_m'] * 1000:.0f} mm ({v['arm_platform_part']}), tracking {v['max_tracking_deg']:.2f} deg, "
              f"finite {v['finite']}", flush=True)
        f.write_text(json.dumps(res, indent=1, default=float))
