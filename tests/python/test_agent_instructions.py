"""Mechanical checks for agent-facing instructions, skills, links, and contract protection."""
from __future__ import annotations

from fnmatch import fnmatchcase
import os
from pathlib import Path
import re
import subprocess
from urllib.parse import unquote, urlsplit


ROOT = Path(__file__).resolve().parents[2]
REQUIRED_MAINTAINER = "@tobbelobb"

INSTRUCTION_DOCS = (
    "AGENTS.md",
    "CLAUDE.md",
    "PHYSICS.md",
    "Kinematics_spaces_lists.md",
    "OSSIFICATION.md",
    "physics/README.md",
    "physics/semantic_registry.md",
    "physics/autocal_observation.md",
    "physics/force_observation.md",
    "research/README.md",
    "research/architecture.md",
    "research/native-collection.md",
    "research/handoffs.md",
    "research-program/README.md",
    "research-program/platforms.md",
    "human_docs/simulation-infrastructure.md",
    "hp-sim-3d/FLIGHT_RECORDER.md",
    "tests/fixtures/kinematics/README.md",
)

PROTECTED_CONTRACTS = (
    ".github/CODEOWNERS",
    ".github/workflows/autocal-observation.yml",
    "AGENTS.md",
    "PHYSICS.md",
    "Kinematics_spaces_lists.md",
    "physics/semantic_registry.md",
    "physics/autocal_observation.md",
    "physics/force_observation.md",
    "autocal/observations.py",
)

LINK_RE = re.compile(r"\]\(\s*(?:<([^>]+)>|([^\s)]+))|^\s*\[[^\]]+\]:\s*(?:<([^>]+)>|(\S+))", re.M)
FENCED_RE = re.compile(r"```.*?```", re.S)
HEADING_RE = re.compile(r"^#{1,6}\s+(.+?)\s*#*$", re.M)
ANCHOR_RE = re.compile(r'<a\s+id="([^"]+)"', re.I)

MAX_AGENTS_MD_LINES = 35
MAX_AGENTS_MD_WORDS = 300


def _heading_slugs(text: str) -> set[str]:
    stripped = FENCED_RE.sub("", text)
    slugs = set()
    for heading in HEADING_RE.findall(stripped):
        clean = re.sub(r"\[([^\]]+)\]\([^)]*\)", r"\1", heading).replace("`", "")
        slug = re.sub(r"[^\w -]", "", clean.lower()).strip().replace(" ", "-")
        slugs.add(slug)
        # GitHub also collapses consecutive hyphens in some headings; accept raw slug too.
        slugs.add(re.sub(r"-+", "-", slug))
    for anchor in ANCHOR_RE.findall(stripped):
        slugs.add(anchor.lower())
    return slugs


def _local_links(text: str) -> list[str]:
    stripped = FENCED_RE.sub("", text)
    return [next(group for group in groups if group) for groups in LINK_RE.findall(stripped)]


def _parse_frontmatter(path: Path) -> dict[str, str]:
    text = path.read_text()
    lines = text.splitlines()
    assert lines and lines[0].strip() == "---", f"{path.relative_to(ROOT)}: missing YAML frontmatter"
    end = next((i for i in range(1, len(lines)) if lines[i].strip() == "---"), None)
    assert end is not None, f"{path.relative_to(ROOT)}: unterminated YAML frontmatter"
    fields = {}
    for line in lines[1:end]:
        if ":" in line and not line.startswith(" "):
            key, _, value = line.partition(":")
            fields[key.strip()] = value.strip()
    return fields


def test_no_broken_or_circular_symlinks_in_agent_dirs():
    errors = []
    for base in (ROOT / ".agents", ROOT / ".claude"):
        if not base.exists():
            continue
        for dirpath, dirnames, filenames in os.walk(base, followlinks=False):
            for entry in [*dirnames, *filenames]:
                full = Path(dirpath) / entry
                if not full.is_symlink():
                    continue
                rel = full.relative_to(ROOT)
                try:
                    resolved = full.resolve(strict=True)
                except OSError as exc:
                    errors.append(f"{rel}: broken or circular symlink ({exc})")
                    continue
                if full.parent.resolve() == resolved:
                    errors.append(f"{rel}: self-referential symlink loop to {resolved.relative_to(ROOT)}")
    assert not errors, "\n".join(errors)


def _tracked_skills(directory: str) -> list[Path]:
    """Skills in Git, not the ones installed on this machine or caches left behind by removed ones."""
    files = subprocess.check_output(["git", "ls-files", "-z", directory], cwd=ROOT, text=True)
    depth = len(Path(directory).parts) + 1
    return sorted({ROOT.joinpath(*Path(file).parts[:depth]) for file in files.split("\0") if file})


def test_skills_frontmatter_and_claude_symlinks():
    skills_dir = ROOT / ".agents/skills"
    skill_dirs = _tracked_skills(".agents/skills")
    assert skill_dirs, "expected at least one skill under .agents/skills"
    names = set()
    for skill_dir in skill_dirs:
        skill_md = skill_dir / "SKILL.md"
        assert skill_md.is_file(), f"{skill_dir.relative_to(ROOT)} missing SKILL.md"
        meta = _parse_frontmatter(skill_md)
        assert meta.get("name") == skill_dir.name, (
            f"{skill_md.relative_to(ROOT)}: frontmatter name {meta.get('name')!r} != {skill_dir.name!r}"
        )
        assert meta.get("description"), f"{skill_md.relative_to(ROOT)}: missing description"
        names.add(skill_dir.name)

    claude_names = set()
    for entry in _tracked_skills(".claude/skills"):
        assert entry.is_symlink(), f"{entry.relative_to(ROOT)} should symlink to .agents/skills/{entry.name}"
        target = entry.resolve(strict=True)
        expected = (skills_dir / entry.name).resolve(strict=True)
        assert target == expected, f"{entry.relative_to(ROOT)} points to {target}, expected {expected}"
        claude_names.add(entry.name)
    assert claude_names == names, (
        f".claude/skills and .agents/skills disagree: "
        f"only in .agents={sorted(names - claude_names)}, only in .claude={sorted(claude_names - names)}"
    )


def test_instruction_markdown_links_and_anchors_exist():
    docs = [ROOT / rel for rel in INSTRUCTION_DOCS]
    docs += sorted((ROOT / "physics/work_packages").glob("*.md"))
    docs += sorted((ROOT / ".agents/skills").glob("*/SKILL.md"))
    slug_cache: dict[Path, set[str]] = {}
    errors = []
    for doc in docs:
        assert doc.is_file(), f"missing instruction doc {doc.relative_to(ROOT)}"
        for link in _local_links(doc.read_text()):
            url = urlsplit(link)
            if url.scheme or url.netloc:
                continue
            target = (doc.parent / unquote(url.path)).resolve() if url.path else doc.resolve()
            if not target.exists():
                errors.append(f"{doc.relative_to(ROOT)}: broken link {link}")
                continue
            if url.fragment and target.is_file() and target.suffix.lower() == ".md":
                if target not in slug_cache:
                    slug_cache[target] = _heading_slugs(target.read_text())
                frag = unquote(url.fragment).lower()
                if frag not in slug_cache[target]:
                    errors.append(f"{doc.relative_to(ROOT)}: broken anchor {link}")
    assert not errors, "\n".join(errors)


def _codeowners_match(pattern: str, rel_path: str) -> bool:
    """Match a CODEOWNERS pattern against a repo-relative POSIX path."""
    anchored = pattern.startswith("/")
    norm = pattern.lstrip("/")
    if norm.endswith("/"):
        prefix = norm.rstrip("/")
        if anchored:
            return rel_path.startswith(prefix + "/")
        return f"/{prefix}/" in f"/{rel_path}"
    if "/" in norm:
        return fnmatchcase(rel_path, norm)
    return fnmatchcase(Path(rel_path).name, norm) if not anchored else fnmatchcase(rel_path, norm)


def test_protected_physics_contracts_covered_by_codeowners():
    codeowners = ROOT / ".github/CODEOWNERS"
    assert codeowners.is_file()
    rules: list[tuple[str, list[str]]] = []
    missing_targets = []
    invalid_owners = []
    for lineno, raw in enumerate(codeowners.read_text().splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        pattern, owners = parts[0], parts[1:]
        rules.append((pattern, owners))
        stripped = pattern.lstrip("/")
        if not any(ch in stripped for ch in "*?[") and not (ROOT / stripped).exists():
            missing_targets.append(stripped)
        if not owners or any(not (o.startswith("@") or "@" in o) for o in owners):
            invalid_owners.append(f"line {lineno}: {line!r}")
    assert not missing_targets, f"CODEOWNERS lists missing paths: {missing_targets}"
    assert not invalid_owners, f"CODEOWNERS rules must declare valid owners: {invalid_owners}"

    # GitHub CODEOWNERS uses last-match-wins semantics: verify each protected contract's
    # effective owner list includes the maintainer.
    unowned = []
    for contract in PROTECTED_CONTRACTS:
        effective_owners: list[str] = []
        for pattern, owners in rules:
            if _codeowners_match(pattern, contract):
                effective_owners = owners
        if REQUIRED_MAINTAINER not in effective_owners:
            unowned.append(f"{contract} (effective owners: {effective_owners})")
    assert not unowned, f"Protected contracts missing maintainer {REQUIRED_MAINTAINER} in .github/CODEOWNERS: {unowned}"


def test_research_program_docs_match_cli_flags():
    cli_help = subprocess.check_output(
        [str(ROOT / ".venv/bin/python"), str(ROOT / "research-program/cli.py"), "--help"],
        cwd=ROOT,
        text=True,
    )
    supported_flags = set(re.findall(r"--[a-z0-9-]+", cli_help))
    readme = (ROOT / "research-program/README.md").read_text()
    documented = set(re.findall(r"(?<!\w)(--[a-z][a-z0-9-]+)", readme))
    unsupported = sorted(documented - supported_flags)
    assert not unsupported, (
        f"research-program/README.md documents CLI flags absent from cli.py --help: {unsupported}"
    )


def test_research_program_roles_are_referenced_in_code():
    roles_dir = ROOT / "research-program/roles"
    role_files = sorted(roles_dir.glob("*.md"))
    assert role_files
    code_sources = "\n".join(
        (ROOT / rel).read_text()
        for rel in (
            "research-program/cli.py",
            "research-program/evidence.py",
            "src/python/hp_sim5_research/workspace.py",
            "scripts/research_agent.py",
        )
    )
    for role_file in role_files:
        assert role_file.read_text().strip(), f"{role_file.relative_to(ROOT)} is empty"
        assert f"'{role_file.stem}'" in code_sources or f'"{role_file.stem}"' in code_sources, (
            f"Unreferenced role prompt: {role_file.relative_to(ROOT)}"
        )


def test_agents_md_stays_concise():
    text = (ROOT / "AGENTS.md").read_text()
    lines = text.splitlines()
    words = text.split()
    assert len(lines) <= MAX_AGENTS_MD_LINES, f"AGENTS.md has {len(lines)} lines (cap {MAX_AGENTS_MD_LINES})"
    assert len(words) <= MAX_AGENTS_MD_WORDS, f"AGENTS.md has {len(words)} words (cap {MAX_AGENTS_MD_WORDS})"
    assert (ROOT / "CLAUDE.md").read_text().strip() == "@AGENTS.md"
