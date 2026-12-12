"""Failure-mode study: merge the per-design FMEA data, group common modes into the shared
families, rank the families across all designs and pick the primary failure modes.

Usage: ../.venv/bin/python failure_study.py   -> out/failure_study.json
Inputs: failure/data/{panels_a,panels_b,boxes}.json (rev A ratings) and, when present,
        failure/data/rev_b.json (post-redesign re-ratings, same schema, only the modes that changed).
"""
from __future__ import annotations

import json
from collections import defaultdict
from pathlib import Path

from failure.modes import FAMILIES, HIGH_RPN, MED_RPN, PHASE_ORDER, SCALES, risk_class

HERE = Path(__file__).resolve().parent
DATA = HERE / "failure" / "data"
OUT = HERE.parents[0] / "out"
STUDY_OF = lambda k: "Panels" if k.startswith("C") else ("Single-voxel boxes" if k.startswith("B") else "3 × 2 boxes")
ORDER = lambda k: ({"C": 0, "B": 1, "M": 2}[k[0]], int(k[1:]))


def load(names=("panels_a", "panels_b", "boxes")) -> list[dict]:
    rows = []
    for n in names:
        p = DATA / f"{n}.json"
        if p.exists():
            rows += json.loads(p.read_text())
    for r in rows:
        for m in r["modes"]:
            assert m["family"] in FAMILIES, (r["key"], m["family"])
            for k in "SOD":
                m[k] = int(m[k])
                assert 1 <= m[k] <= 5, (r["key"], m)
            m["rpn"] = m["S"] * m["O"] * m["D"]
            m["risk"] = risk_class(m["S"], m["O"], m["D"])
        r["modes"].sort(key=lambda m: -m["rpn"])
    return sorted(rows, key=lambda r: ORDER(r["key"]))


def family_table(rows: list[dict]) -> list[dict]:
    """One row per family: where it shows up and how bad it is across the designs."""
    fam = defaultdict(list)
    for r in rows:
        best = {}
        for m in r["modes"]:                                   # worst mode of the family in this design
            if m["family"] not in best or m["rpn"] > best[m["family"]]["rpn"]:
                best[m["family"]] = m
        for f, m in best.items():
            fam[f].append(dict(key=r["key"], **m))
    out = []
    for f, meta in FAMILIES.items():
        ms = sorted(fam.get(f, []), key=lambda m: -m["rpn"])
        n = len(ms)
        hi = [m for m in ms if m["risk"] == "high"]
        out.append(dict(id=f, name=meta["name"], phase=meta["phase"], n_designs=n,
                        n_high=len(hi), n_med=sum(m["risk"] == "medium" for m in ms),
                        mean_rpn=round(sum(m["rpn"] for m in ms) / n, 1) if n else 0.0,
                        max_rpn=ms[0]["rpn"] if ms else 0, sum_rpn=sum(m["rpn"] for m in ms),
                        high_keys=[m["key"] for m in hi], keys=[m["key"] for m in ms],
                        studies=sorted({STUDY_OF(m["key"]) for m in ms}), top=ms[:4]))
    return out


def primary(fams: list[dict], n: int = 5) -> list[str]:
    """Primary failure modes: the families that are high-risk in the most designs (lab context; the
    lunar-only family F15 is reported but not chosen), ties broken by total RPN."""
    cand = [f for f in fams if f["id"] != "F15" and f["n_high"] > 0]
    cand.sort(key=lambda f: (-f["n_high"], -f["sum_rpn"]))
    return [f["id"] for f in cand[:n]]


def design_summary(r: dict) -> dict:
    ms = [m for m in r["modes"] if m["family"] != "F15"]
    return dict(key=r["key"], study=STUDY_OF(r["key"]), n_modes=len(r["modes"]),
                n_high=sum(m["risk"] == "high" for m in ms), max_rpn=max((m["rpn"] for m in ms), default=0),
                sum_rpn=sum(m["rpn"] for m in ms), worst=ms[0] if ms else None)


def apply_rev_b(rows: list[dict], rev: list[dict]) -> list[dict]:
    """Rev B rows replace the matching modes (by key + family + mode index tag) or add/remove modes."""
    by = {r["key"]: r for r in json.loads(json.dumps(rows))}
    for r in rev:
        base = by.get(r["key"])
        if base is None:
            continue
        if "modes" in r and r.get("replace_all"):
            base["modes"] = r["modes"]
        else:
            for m in r.get("modes", []):
                tgt = [x for x in base["modes"] if x["family"] == m["family"]]
                if tgt:
                    tgt[0].update(m)
                else:
                    base["modes"].append(m)
        base["redesign"] = r.get("redesign", {})
    out = list(by.values())
    for r in out:
        for m in r["modes"]:
            for k in "SOD":
                m[k] = int(m[k])
            m["rpn"] = m["S"] * m["O"] * m["D"]
            m["risk"] = risk_class(m["S"], m["O"], m["D"])
        r["modes"].sort(key=lambda m: -m["rpn"])
    return sorted(out, key=lambda r: ORDER(r["key"]))


def main():
    rows = load()
    fams = family_table(rows)
    prim = primary(fams)
    res = dict(families=fams, primary=prim, designs=rows, summary=[design_summary(r) for r in rows],
               meta=dict(FAMILIES=FAMILIES, PHASE_ORDER=PHASE_ORDER, HIGH_RPN=HIGH_RPN, MED_RPN=MED_RPN, SCALES=SCALES))
    rev = [x for p in sorted(DATA.glob("rev_b*.json")) for x in json.loads(p.read_text())]
    if rev:
        rows_b = apply_rev_b(rows, rev)
        res.update(designs_b=rows_b, families_b=family_table(rows_b), summary_b=[design_summary(r) for r in rows_b])
        sa, sb = res["summary"], res["summary_b"]
        hi = lambda S: sum(x["n_high"] for x in S)
        n_ch = sum(1 for r in rows_b if r.get("redesign"))
        res["redesign_lede"] = (
            f"{n_ch} of {len(rows)} designs were changed with one fix pattern per primary failure mode (metal carry keys "
            f"tied into the walls, metal springs instead of strained plastic, one datum pin and floating secondaries, a "
            f"robot-pullable override on every powered release, wider or extra retention elements). Every revised design was "
            f"rebuilt and re-checked (fit, engagement, open state, payload bay, lattice error) and its changed modes re-rated: "
            f"high-risk modes {hi(sa)} → {hi(sb)}, designs with any high-risk mode "
            f"{sum(x['n_high'] > 0 for x in sa)} → {sum(x['n_high'] > 0 for x in sb)}, total lab RPN "
            f"{sum(x['sum_rpn'] for x in sa)} → {sum(x['sum_rpn'] for x in sb)}. What is left is mostly inherent to an "
            f"architecture (pull-off removal, adhesive, exposed triggers) and would need a different concept, not a fix.")
    (OUT / "failure_study.json").write_text(json.dumps(res, indent=1, default=str))
    print(f"{len(rows)} designs, {sum(len(r['modes']) for r in rows)} modes")
    for f in sorted(fams, key=lambda f: (-f["n_high"], -f["sum_rpn"])):
        print(f"  {f['id']:>3} {f['name'][:46]:46} designs {f['n_designs']:2}  high {f['n_high']:2}  "
              f"mean {f['mean_rpn']:5.1f}  max {f['max_rpn']:3}  {'PRIMARY' if f['id'] in prim else ''}")
    if "families_b" in res:
        print("after redesign:")
        for f in res["families_b"]:
            if f["id"] in prim:
                a = next(x for x in fams if x["id"] == f["id"])
                print(f"  {f['id']:>3} high {a['n_high']} -> {f['n_high']}   sum RPN {a['sum_rpn']} -> {f['sum_rpn']}")


if __name__ == "__main__":
    main()
