"""Write the runner manifests for the A14 traced-probe accuracy study.

    .venv/bin/python research/output/session-2026-12-09-a14-traced-probe-accuracy/make_manifest.py

`pilot.json` holds the two pilot cells as they ran (stock line, default probe; soft line, prewound,
high probe force). `full.json` holds the stock-line 2 x 2 grid (prewind x probe force) over three
seeds plus one repeat of a cell, which checks that a collection is reproducible. The soft line was
dropped after the pilot (pilot.md). Note: regenerating pilot.json embeds the current driver. `run_cell.py` is embedded in every spec
because the Colab bundle does not ship research/.
"""
import base64
import itertools
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
DRIVER = base64.b64encode((HERE / "run_cell.py").read_bytes()).decode()
LINES = ("stock",)  # soft (EA / 10) is outside Autocal's envelope: see pilot.md
PREWIND_STRAND_N = (0.0, 20.0)
PROBES = ("2,3,1", "4,8,1")
SEEDS = (1, 2, 3)


def spec(line, prewind, probe, seed, suffix="", prefix="a14tpg"):
    cell = f"{prefix}-{line}-z{int(prewind)}-p{probe.replace(',', '')}-s{seed}{suffix}"
    return {
        "kind": "command",
        "machine": "hangprinter_3",
        "experiment_id": cell,
        "command": ["{python}", "-c", f"exec(__import__('base64').b64decode('{DRIVER}'))", "{scratch}",
                    "--seed", str(seed), "--line", line, "--prewind-strand-n", str(prewind), "--probe", probe],
        "timeout_s": 5400.0,
        "tags": ["a14", "s5-s6", "traced-probes", f"line-{line}", f"prewind-{int(prewind)}", f"probe-{probe}"],
        "metadata": {"summary": f"A14 traced-probe accuracy: HP3 seed {seed}, {line} line, "
                                f"{prewind:g} N strand prewind, probe multiples {probe}{' (repeat)' if suffix else ''}"},
    }


def main():
    # The pilot as it ran (IDs a14tp-*); the grid uses a14tpg-* so no run ID is reused.
    pilot = [spec("stock", 0.0, "2,3,1", 1, prefix="a14tp"), spec("soft", 20.0, "4,8,1", 1, prefix="a14tp")]
    full = [spec(*cell) for cell in itertools.product(LINES, PREWIND_STRAND_N, PROBES, SEEDS)]
    full.append(spec("stock", 20.0, "4,8,1", 2, suffix="-repeat"))
    for name, specs in (("pilot.json", pilot), ("full.json", full)):
        (HERE / name).write_text(json.dumps({"experiments": specs}, indent=1) + "\n", encoding="utf-8")
        print(name, len(specs))


if __name__ == "__main__":
    main()
