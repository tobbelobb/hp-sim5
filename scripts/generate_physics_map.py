#!/usr/bin/env python3
"""Generate PHYSICS_implementation_map.md from structured physics/ data.

Single source of truth:
  - physics/map.json: phenomenon overview matrix, asymmetries (A*), and explicit exceptions (EX*)
  - physics/status.json + physics/work_packages/*.md: per-package details and milestones

Usage:
  .venv/bin/python scripts/generate_physics_map.py          # write PHYSICS_implementation_map.md
  .venv/bin/python scripts/generate_physics_map.py --check  # fail if PHYSICS_implementation_map.md is stale
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from physics_map import LAYERS, phenomena as physics_phenomena, require  # noqa: E402

MAP_JSON = "physics/map.json"
STATUS_JSON = "physics/status.json"
MAP_MD = "PHYSICS_implementation_map.md"
PHENOMENON_KEYS = ("id", "name", "evidence", *LAYERS, "tests", "links")


def _package_summary_line(root: Path, work_package: str, field: str) -> str:
    text = (root / work_package).read_text(encoding="utf-8")
    matches = re.findall(rf"^\*\*{field}:\*\* *(.+?) *$", text, re.MULTILINE)
    return matches[0].strip() if len(matches) == 1 else ""


def validate_map_data(root: Path, data: dict) -> None:
    require(set(data) == {"phenomena", "asymmetries", "exceptions"},
            f"{MAP_JSON} must contain keys phenomena, asymmetries, exceptions")
    expected_ids = physics_phenomena((root / "PHYSICS.md").read_text(encoding="utf-8"))
    rows = data["phenomena"]
    row_ids = [row["id"] for row in rows]
    require(row_ids == expected_ids,
            f"{MAP_JSON} phenomena must match PHYSICS.md order/set: "
            f"missing={sorted(set(expected_ids) - set(row_ids))}, "
            f"extra={sorted(set(row_ids) - set(expected_ids))}")
    for row in rows:
        missing = [k for k in PHENOMENON_KEYS if k not in row]
        require(not missing, f"{row.get('id')} missing fields {missing}")
    seen_asym = set()
    for item in data["asymmetries"]:
        require(set(item) == {"id", "finding", "owner", "close_when"}, f"invalid asymmetry {item.get('id')}")
        require(re.fullmatch(r"A\d+", item["id"]) and item["id"] not in seen_asym, f"bad asymmetry ID {item['id']}")
        seen_asym.add(item["id"])
    seen_ex = set()
    for item in data["exceptions"]:
        require(set(item) == {"id", "phenomena", "missing_at", "why", "status"}, f"invalid exception {item.get('id')}")
        require(re.fullmatch(r"EX\d+", item["id"]) and item["id"] not in seen_ex, f"bad exception ID {item['id']}")
        seen_ex.add(item["id"])


def render_map(root: Path) -> str:
    data = json.loads((root / MAP_JSON).read_text(encoding="utf-8"))
    validate_map_data(root, data)
    status = json.loads((root / STATUS_JSON).read_text(encoding="utf-8"))

    lines = [
        "<!-- GENERATED FILE: edit physics/map.json, physics/status.json, and physics/work_packages/*.md,",
        "     then run `.venv/bin/python scripts/generate_physics_map.py`. Do not hand-edit. -->",
        "",
        "# Physics implementation map",
        "",
        "[Live Physics Completion dashboard](https://tobbelobb.github.io/hp-sim5/physics/) · "
        "[Registry snapshot](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) · "
        "[Work packages and benchmark history](physics/README.md)",
        "",
        "This map is generated from [physics/map.json](physics/map.json) and [physics/status.json](physics/status.json). "
        "It inventories every phenomenon in [PHYSICS.md](PHYSICS.md#physical-phenomena) across all implementation layers, "
        "links each package to its detailed notes under [physics/work_packages/](physics/work_packages/), and lists all "
        "open asymmetries (`A*`) and explicit exceptions (`EX*`).",
        "",
        "Physical meanings crossing layers are defined in the [semantic registry](physics/semantic_registry.md) and enforced "
        "by fast T0 executable invariants ([Python](tests/python/test_semantic_invariants.py), "
        "[Rust](src/wasm/cable_solver/tests/semantic_invariants.rs)). Structural workarounds belong in "
        "[OSSIFICATION.md](OSSIFICATION.md); open research questions (`P1–P6`) belong in "
        "[research/topics/cdpr-physics-gaps.md](research/topics/cdpr-physics-gaps.md).",
        "",
        "## Executable hardware references",
        "",
        "The simulator's [calibrated held-out COPacabana benchmark](tests/benchmark/copacabana_calibrated.test.mjs) "
        "(`scripts/reference_data/calibrate_4614_copacabana.mjs`) is the headline ISO 9283 progress score: it fits frame "
        "scale, home offset and encoder scale on `20_Std_Load13900` PlaneA directly against the Wasm solver while keeping "
        "all scene physics untouched, then evaluates blind on the 7 unseen PlaneA runs and all 8 unseen CircPath trajectories. "
        "The uncalibrated [PlaneA replay](tests/js/hp-sim-3d/copacabanaPlaneAReplay.test.js) and "
        "[CircPath contract](tests/fixtures/reference_data/circpath/contract.json) test the moving reflector against FARO "
        "across two masses and four preload modes ([fixture guide](tests/fixtures/reference_data/circpath/README.md)).",
        "",
        "Run `npm run test:kinematics` after transform or physics changes. The "
        "[shared kinematics specifications](tests/fixtures/kinematics/README.md) connect G1/G4 routed geometry, "
        "B1 sheave transmission, L1/L3/S4 compliance separation, and S5/S6 spool history across the scene baker, Rust solver, "
        "Autocal, Flex, Forward, Klipper, and RRF (`-- --firmware`).",
        "",
        "## Levels and legend",
        "",
        "| Level | Where |",
        "| --- | --- |",
        "| **Evid.** Evidence | [ai_docs/externally_captured_reference_data](ai_docs/externally_captured_reference_data), [research/catalog.md](research/catalog.md), research reports |",
        "| **Sim** Simulator | Rust engine [engine.rs](src/wasm/cable_solver/src/engine.rs); scenes in [public/usd_scenes](public/usd_scenes); host code in [src/js/cable_joints_3d](src/js/cable_joints_3d) and [hp-sim-3d/app](hp-sim-3d/app) |",
        "| **Flex** Static force and flex transform | [hangprinter-flex-compensation](flex-compensation-dev/hangprinter-flex-compensation) |",
        "| **Fwd** Forward transform | [hangprinter-forward-transform](forward-transform-dev/hangprinter-forward-transform) |",
        "| **RRF** | [HangprinterKinematics.cpp](RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp) (`M666`, `M669`) |",
        "| **Klip.** Klipper | [winch.py](klipper/klippy/kinematics/winch.py), [kin_winch.c](klipper/klippy/chelper/kin_winch.c), [hangprinter_m569.py](klipper/klippy/extras/hangprinter_m569.py) |",
        "| **Autocal** | [autocal/](autocal) |",
        "",
        "**Marks:** `●` active by default · `◐` gated/opt-in · `◇` diagnostic · `○` missing · `≈` mitigation · "
        "`↗` interface · `⊘` approved exception (`⊘?` proposed) · `—` not applicable. "
        "**Evidence:** `M` measured · `R` fitted to real data · `S` simulation · `L` literature. "
        "**Tests:** `T0` fast invariants/unit · `T1` dataset replays · `T2` headless benchmarks · `T3` full Autocal CI.",
        "",
        "## Overview matrix",
        "",
        "Read alongside the [implemented motion transform](Kinematics_spaces_lists.md#the-implemented-motion-transform). "
        "Detailed per-package notes live in [Work packages](#work-packages).",
        "",
        "| ID | Phenomenon | Evid. | Sim | Flex | Fwd | RRF | Klip. | Autocal | Tests | Link |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]

    for row in data["phenomena"]:
        cells = [row[k] for k in PHENOMENON_KEYS]
        lines.append("| " + " | ".join(cells) + " |")

    lines += [
        "",
        'A `?` after an exception or `⊘` means it is proposed pending explicit maintainer approval. '
        '<a id="line-mechanics"></a><a id="varpro-selection-gates"></a>See '
        "[L1/L3/S3/S4](physics/work_packages/L1-L3-S3-S4.md) for line mechanics and "
        "[closure_fit.py](autocal/closure_fit.py) / [nuisance audit](research/output/session-2026-12-02-a1-nuisance-audit/report.md) "
        "for the retired VarPro selection gates.",
        "",
        "## Work packages",
        "",
        "Per-package engineering detail, test lists, and ablation rankings live in `physics/work_packages/*.md` and "
        "`physics/status.json`.",
        "",
        "| Package | Phenomena | Open gaps | Established | Remaining |",
        "| --- | --- | --- | --- | --- |",
    ]

    for pkg in status["packages"]:
        label = f"[{pkg['id']} · {pkg['name']}]({pkg['work_package']})"
        ids = ", ".join(pkg["map_ids"])
        gaps = ", ".join(f"[{g}](#{g.lower()})" for g in [*pkg["open_gaps"], *pkg["exceptions"]]) or "—"
        est = _package_summary_line(root, pkg["work_package"], "Established") or "—"
        rem = _package_summary_line(root, pkg["work_package"], "Remaining") or "—"
        lines.append(f"| {label} | {ids} | {gaps} | {est} | {rem} |")

    lines += [
        "",
        "## Asymmetries (ossification findings)",
        "",
        "Ordered by ID. *Owner* is the level expected to move first; see [Maintenance rules](#maintenance-rules).",
        "",
        "| # | Finding | Owner | Close when |",
        "| --- | --- | --- | --- |",
    ]

    for item in data["asymmetries"]:
        aid = item["id"]
        lines.append(f'| <a id="{aid.lower()}"></a>{aid} | {item["finding"]} | {item["owner"]} | {item["close_when"]} |')

    lines += [
        "",
        "## Explicit exceptions",
        "",
        "An approved row records which layers may omit a phenomenon and under what bound. Rows marked **Proposed** await "
        "explicit maintainer approval.",
        "",
        "| # | ID | Missing at | Why, with the bound it relies on | Status |",
        "| --- | --- | --- | --- | --- |",
    ]

    for item in data["exceptions"]:
        eid = item["id"]
        lines.append(
            f'| <a id="{eid.lower()}"></a>{eid} | {item["phenomena"]} | {item["missing_at"]} | '
            f'{item["why"]} | {item["status"]} |'
        )

    lines += [
        "",
        "## Maintenance rules",
        "",
        "1. Edit `physics/map.json`, `physics/status.json`, and `physics/work_packages/*.md` — never hand-edit "
        "`PHYSICS_implementation_map.md` directly. Regenerate with `.venv/bin/python scripts/generate_physics_map.py` "
        "and validate with `.venv/bin/python scripts/generate_physics_dashboard.py --check`.",
        "2. When a level adds or changes a phenomenon, fill in every layer cell in `physics/map.json`, and link every "
        "open asymmetry (`A*`) or exception (`EX*`).",
        "3. An autocal nuisance (`◇`) needs a simulator model and an approved exception, or a model at the transform and "
        "firmware levels. Record explicit maintainer approval under `EX*` per the "
        "[semantic registry](physics/semantic_registry.md#maintainer-approval).",
        "4. Injection in `imperfect_machine.py` is a robustness tool, not a production model. Optional activation is fine "
        "when every level documents the same gate (G4).",
        "",
    ]

    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="verify PHYSICS_implementation_map.md is up to date")
    parser.add_argument("--root", type=Path, default=ROOT, help="repository root")
    args = parser.parse_args(argv)

    rendered = render_map(args.root)
    target = args.root / MAP_MD
    if args.check:
        current = target.read_text(encoding="utf-8") if target.is_file() else ""
        if current != rendered:
            print(
                f"{MAP_MD} is out of date with {MAP_JSON}/{STATUS_JSON}. "
                "Run `.venv/bin/python scripts/generate_physics_map.py`.",
                file=sys.stderr,
            )
            return 1
        return 0

    target.write_text(rendered, encoding="utf-8")
    print(f"Generated {target} ({len(rendered):,} bytes)")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, KeyError, OSError) as exc:
        sys.exit(f"Physics map generator: {exc}")
