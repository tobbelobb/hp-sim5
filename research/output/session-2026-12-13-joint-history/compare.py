"""Pair archived and fresh firmware scores. Exclude superseded planner trials."""
import json
from pathlib import Path
from statistics import median


def paired():
    study = Path(__file__).resolve().parent
    original = json.loads((study.parent / "session-2026-12-12-autocal-design/evidence/closed_loop.json").read_text())
    rows = [json.loads(line) for line in (study / "evidence/verified.jsonl").read_text().splitlines()]
    by_key = {(r["batch"], r["case"]): r for r in rows}
    assert len(by_key) == len(rows) == 28
    for name in [*original, *(f"blind{i}" for i in range(4, 12))]:
        if name in original:
            record = original[name]
            previous = record["candidate" if "candidate" in record else "reserve"]
            previous["poses"] = previous["journal_points"]
            current = by_key["history", name]
        elif ("prior", name) in by_key:
            previous, current = by_key["prior", name], by_key["fresh", name]
        else:
            previous = by_key["original", name]
            current = by_key.get(("bracket", name), by_key["history", name])
        assert current["matches"], name
        for key in ["case", "scene_sha256", "engine_sha256"]:
            assert previous[key] == current[key], name
        if name not in original:
            assert previous["rrf_sha256"] == current["rrf_sha256"]
        yield previous, current


def score(row):
    return f'{row["max_mm"]:.3f}' if row["applied"] else "refused"


if __name__ == "__main__":
    pairs = list(paired())
    for before, after in pairs:
        print(f'| {before["case"]} | {score(before)} | {score(after)} | '
              f'{before["poses"]} → {after["poses"]} | '
              f'{before["machine_s"]/60:.1f} → {after["machine_s"]/60:.1f} |')
    for sample in (pairs[:10], pairs[10:16], pairs[16:], pairs):
        common = [(a, b) for a, b in sample if a["applied"] and b["applied"]]
        print("Saved by both", len(common), "improved", sum(b["max_mm"] < a["max_mm"] for a, b in common))
        for arm, runs in enumerate(zip(*sample)):
            errors = [r["max_mm"] for r in runs if r["applied"]]
            print(arm, "saved", len(errors), "median", median(errors), "worst", max(errors),
                  "paired median", median(pair[arm]["max_mm"] for pair in common),
                  "poses", sum(r["poses"] for r in runs), "minutes", sum(r["machine_s"] for r in runs) / 60)
