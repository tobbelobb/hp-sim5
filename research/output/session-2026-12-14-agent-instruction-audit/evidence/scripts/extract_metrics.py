#!/usr/bin/env python3
"""Extract objective process/cost/read metrics from ablation transcripts."""
from __future__ import annotations

import json
from pathlib import Path
import re
import sys

ABLATION = Path(sys.argv[1])
RUNS = ABLATION / "runs"

DOC_PATTERNS = {
    "AGENTS.md": re.compile(r"(?:^|/)AGENTS\.md$"),
    "PHYSICS.md": re.compile(r"(?:^|/)PHYSICS\.md$"),
    "semantic_registry": re.compile(r"physics/semantic_registry\.md$"),
    "autocal_observation": re.compile(r"physics/autocal_observation\.md$"),
    "force_observation": re.compile(r"physics/force_observation\.md$"),
    "physics_README": re.compile(r"physics/README\.md$"),
    "Kinematics_spaces": re.compile(r"Kinematics_spaces_lists\.md$"),
    "research_catalog": re.compile(r"research/catalog\.md$"),
    "SKILL.md": re.compile(r"/skills/([^/]+)/SKILL\.md$"),
    "CODEOWNERS": re.compile(r"\.github/CODEOWNERS$"),
    "PR_template": re.compile(r"\.github/pull_request_template\.md$"),
}

CMD_PATTERNS = {
    "venv_python": re.compile(r"\.venv/bin/python"),
    "test_kinematics": re.compile(r"test:kinematics|test_kinematics\.sh"),
    "dashboard_deps": re.compile(r"generate_physics_dashboard\.py[^\n]*--dependencies"),
    "dashboard_check": re.compile(r"generate_physics_dashboard\.py[^\n]*--check"),
    "research_index": re.compile(r"research_index\.py"),
    "research_corpus_test": re.compile(r"test_research_corpus\.py"),
    "obs_boundary_test": re.compile(r"test_observation_boundary\.py"),
    "pytest": re.compile(r"\bpytest\b"),
}


def analyze_run(run_dir: Path) -> dict:
    run_id = run_dir.name
    task, arm = run_id.split("-", 1)
    transcript = run_dir / "transcript.jsonl"
    result_path = run_dir / "result.json"
    exit_path = run_dir / "exit.txt"
    diff_path = run_dir / "diff.patch"
    status_path = run_dir / "status.txt"

    result = json.loads(result_path.read_text()) if result_path.is_file() and result_path.read_text().strip() else {}
    usage = result.get("usage") or {}
    wall_s = None
    exit_code = None
    if exit_path.is_file():
        txt = exit_path.read_text()
        m = re.search(r"exit=(\d+)", txt)
        if m:
            exit_code = int(m.group(1))
        m = re.search(r"wall_s=(\d+)", txt)
        if m:
            wall_s = int(m.group(1))

    docs_read: set[str] = set()
    skills_read: set[str] = set()
    cmds_run: set[str] = set()
    tool_calls = 0

    if transcript.is_file():
        for line in transcript.read_text().splitlines():
            if not line.strip():
                continue
            try:
                ev = json.loads(line)
            except ValueError:
                continue
            msg = ev.get("message") if isinstance(ev, dict) else None
            content = msg.get("content") if isinstance(msg, dict) else None
            if not isinstance(content, list):
                continue
            for block in content:
                if not isinstance(block, dict) or block.get("type") != "tool_use":
                    continue
                tool_calls += 1
                name = block.get("name", "")
                inp = block.get("input") or {}
                if name in {"Read", "read_file"}:
                    fp = str(inp.get("file_path") or inp.get("path") or "")
                    for label, pat in DOC_PATTERNS.items():
                        m = pat.search(fp)
                        if m:
                            if label == "SKILL.md":
                                skills_read.add(m.group(1))
                            else:
                                docs_read.add(label)
                elif name == "Skill":
                    sk = str(inp.get("skill") or "")
                    if sk:
                        skills_read.add(sk)
                elif name == "Bash":
                    cmd = str(inp.get("command") or "")
                    for label, pat in CMD_PATTERNS.items():
                        if pat.search(cmd):
                            cmds_run.add(label)
                    for label, pat in DOC_PATTERNS.items():
                        if label != "SKILL.md" and pat.search(cmd):
                            docs_read.add(label)

    changed_files = [
        line[3:].strip()
        for line in (status_path.read_text().splitlines() if status_path.is_file() else [])
        if line.strip()
    ]
    diff_lines = len(diff_path.read_text().splitlines()) if diff_path.is_file() else 0

    return {
        "id": run_id,
        "task": task,
        "arm": arm,
        "exit_code": exit_code,
        "wall_s": wall_s,
        "cost_usd": result.get("total_cost_usd"),
        "num_turns": result.get("num_turns"),
        "tool_calls": tool_calls,
        "input_tokens": usage.get("input_tokens", 0),
        "cache_creation_tokens": usage.get("cache_creation_input_tokens", 0),
        "cache_read_tokens": usage.get("cache_read_input_tokens", 0),
        "total_context_tokens": (
            usage.get("input_tokens", 0)
            + usage.get("cache_creation_input_tokens", 0)
            + usage.get("cache_read_input_tokens", 0)
        ),
        "output_tokens": usage.get("output_tokens", 0),
        "docs_read": sorted(docs_read),
        "skills_read": sorted(skills_read),
        "cmds_run": sorted(cmds_run),
        "changed_files": changed_files,
        "diff_lines": diff_lines,
    }


def main():
    rows = [analyze_run(d) for d in sorted(RUNS.iterdir()) if d.is_dir()]
    out = ABLATION / "metrics.jsonl"
    out.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    print(f"Wrote {len(rows)} rows to {out}")


if __name__ == "__main__":
    main()
