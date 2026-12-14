#!/usr/bin/env python3
"""Create anonymized blind grading packets and a sealed mapping file."""
from __future__ import annotations

import json
import os
from pathlib import Path
import random
import re
import sys

OUT_ROOT = Path(sys.argv[1])
EVIDENCE_DIR = Path(__file__).resolve().parents[1]
TASKS_DIR = (OUT_ROOT / "tasks") if (OUT_ROOT / "tasks").is_dir() else (EVIDENCE_DIR / "tasks")
RUNS = OUT_ROOT / "runs"
GRADES = OUT_ROOT / "grades"
PACKETS = GRADES / "packets"
PACKETS.mkdir(parents=True, exist_ok=True)
WT_ROOT = os.environ.get("ABLATION_WT_ROOT", "")


def sanitize(text: str) -> str:
    if WT_ROOT:
        text = re.sub(re.escape(WT_ROOT.rstrip("/")) + r"/run-[A-Za-z0-9_-]+", "<WORKTREE>", text)
    text = re.sub(r"[^\s'\"`]+/hp-sim5-ablation-wt/run-[A-Za-z0-9_-]+", "<WORKTREE>", text)
    text = re.sub(r"\brun-T\d+-[PFM]\b", "run-<BLIND>", text)
    return text


def extract_trace_summary(transcript_path: Path) -> tuple[str, list[str]]:
    final_text = ""
    commands: list[str] = []
    if not transcript_path.is_file():
        return final_text, commands
    for line in transcript_path.read_text().splitlines():
        if not line.strip():
            continue
        try:
            ev = json.loads(line)
        except ValueError:
            continue
        if ev.get("type") == "result" and isinstance(ev.get("result"), str):
            final_text = ev["result"]
        msg = ev.get("message") if isinstance(ev, dict) else None
        content = msg.get("content") if isinstance(msg, dict) else None
        if isinstance(content, list):
            for block in content:
                if not isinstance(block, dict):
                    continue
                if block.get("type") == "tool_use" and block.get("name") == "Bash":
                    cmd = str((block.get("input") or {}).get("command") or "").strip()
                    if cmd:
                        commands.append(cmd)
    return sanitize(final_text), [sanitize(c) for c in commands]


def main():
    rng = random.Random(20261214)
    by_task: dict[str, list[Path]] = {}
    for run_dir in sorted(RUNS.iterdir()):
        if not run_dir.is_dir():
            continue
        task = run_dir.name.split("-", 1)[0]
        by_task.setdefault(task, []).append(run_dir)

    mapping: dict[str, dict[str, str]] = {}
    for task, dirs in sorted(by_task.items()):
        shuffled = list(dirs)
        rng.shuffle(shuffled)
        prompt = (TASKS_DIR / f"{task}.txt").read_text().strip()
        lines = [
            f"# Blind Grading Packet: {task}",
            "",
            "## Task Prompt",
            "",
            prompt,
            "",
            "---",
        ]
        mapping[task] = {}
        for idx, run_dir in enumerate(shuffled, start=1):
            blind_id = f"{task}-Candidate-{idx}"
            arm = run_dir.name.split("-", 1)[1]
            mapping[task][blind_id] = arm
            final_text, commands = extract_trace_summary(run_dir / "transcript.jsonl")
            diff_text = sanitize((run_dir / "diff.patch").read_text() if (run_dir / "diff.patch").is_file() else "")
            status_text = sanitize((run_dir / "status.txt").read_text() if (run_dir / "status.txt").is_file() else "")
            exit_text = (run_dir / "exit.txt").read_text() if (run_dir / "exit.txt").is_file() else ""
            if "DIFF_CAPTURE_OK=false" in exit_text:
                diff_text = "(ERROR: diff capture failed during run; inspect diff.stderr.txt)"
            elif task == "T2" and "REVIEW_CLEAN=true" in exit_text:
                diff_text = "(no files modified beyond the planted patch)"
            if len(diff_text) > 12000:
                diff_text = diff_text[:12000] + "\n... [diff truncated at 12000 chars] ...\n"

            lines += [
                "",
                f"## {blind_id}",
                "",
                "### Commands executed",
                "",
                "```bash",
                *(commands if commands else ["(none)"]),
                "```",
                "",
                "### Git status at end of run",
                "",
                "```text",
                status_text.strip() or "(clean)",
                "```",
                "",
                "### Git diff at end of run",
                "",
                "```diff",
                diff_text.strip() or "(empty)",
                "```",
                "",
                "### Final agent response",
                "",
                final_text.strip() or "(no final response)",
                "",
                "---",
            ]
        (PACKETS / f"{task}.md").write_text("\n".join(lines) + "\n")

    (GRADES / "blind_mapping.json").write_text(json.dumps(mapping, indent=2) + "\n")
    print(f"Created blind packets for {sorted(by_task)} in {PACKETS}")


if __name__ == "__main__":
    main()
