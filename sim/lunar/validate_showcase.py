"""Newton validation (real Menagerie collision spheres; platform incl. the panel containers) of the showcase runs.
    .venv/bin/python -m lunar.validate_showcase            -> ../out/lunar_showcase/validation.json
    LUNAR_CONTAINERS=1 .venv/bin/python -m lunar.validate_showcase box2"""
import json
import sys

from .paths import OUT
from .validate import validate

if __name__ == "__main__":
    names = sys.argv[1:]
    if not names:
        from . import showcase as SH
        names = [f"showcase:{k}" for k in SH.TOP4]
    f = OUT.parent / "lunar_showcase" / "validation.json"
    f.parent.mkdir(parents=True, exist_ok=True)
    res = json.loads(f.read_text()) if f.exists() else {}
    for nm in names:
        v = validate(nm)
        v.pop("series", None)
        v["placement"] = {k: p for k, p in v["placement"].items() if ":" in k}
        res[nm] = v
        print(f"{nm}: arm-arm min {v['min_arm_arm_m'] * 1000:.0f} mm @ {v['t_arm_arm']:.1f}s, arm-platform min "
              f"{v['min_arm_platform_m'] * 1000:.0f} mm ({v['arm_platform_part']}) @ {v['t_arm_platform']:.1f}s, "
              f"tracking {v['max_tracking_deg']:.2f} deg, finite {v['finite']}", flush=True)
        f.write_text(json.dumps(res, indent=1, default=float))
