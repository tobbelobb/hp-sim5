#!/usr/bin/env python3
"""Run the Jest and pytest files that can reach the changes since a base revision.

This is a quick first check. It follows imports and literal file names, so it
misses effects that pass through compiled physics, scenes or data. The complete
suites still decide.
"""
import argparse
import ast
from collections import defaultdict
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
TEST_ROOTS = ('autocal/tests/', 'tests/python/', 'research-program/tests/')
ENGINE = ('src/wasm/', 'src/js/cable_joints_3d/', 'public/usd_scenes/', 'hp-sim-3d/app/headlessWorld.js')
NATIVE = ROOT / 'src/wasm/cable_solver/target/native/physics.node'
FILE_NAME = re.compile(r'[\w./-]*[\w-]+\.(?:py|mjs|js|sh)\b')


def git(*args):
    return subprocess.run(['git', *args], cwd=ROOT, check=True, capture_output=True, text=True).stdout


def changed_files(base):
    """Committed, staged, unstaged and new files relative to the merge base."""
    merge_base = git('merge-base', base, 'HEAD').strip()
    names = git('diff', '--name-only', '-z', merge_base) + git('ls-files', '-z', '--others', '--exclude-standard')
    return sorted(set(filter(None, names.split('\0'))))


def references(source):
    """Dotted imports and file names mentioned in Python source."""
    tree = ast.parse(source)
    modules, files = set(), set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            modules.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            prefix = f'{node.module}.' if node.module else ''
            modules.update([node.module] if node.module else [])
            modules.update(prefix + alias.name for alias in node.names)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            files.update(Path(name).name for name in FILE_NAME.findall(node.value))
    return modules, files


def affected(changed, sources):
    """Every Python file in `sources` that depends on a changed path."""
    by_module, by_name = defaultdict(set), defaultdict(set)
    for path in sources:
        parts = Path(path).with_suffix('').parts
        if parts[-1] == '__init__':
            parts = parts[:-1]
        # Tests extend sys.path, so a module is importable by any suffix of its path.
        for start in range(len(parts)):
            by_module['.'.join(parts[start:])].add(path)
        by_name[Path(path).name].add(path)
    dependents = defaultdict(set)
    changed_names = {Path(path).name: path for path in changed}
    for path, source in sources.items():
        modules, files = references(source)
        for target in set().union(*(by_module.get(module, ()) for module in modules),
                                  *(by_name.get(name, ()) for name in files)):
            dependents[target].add(path)
        for name in files & changed_names.keys():
            dependents[changed_names[name]].add(path)
    for path in list(sources):
        if Path(path).name == 'conftest.py':
            folder = path.rpartition('/')[0] + '/'
            dependents[path].update(other for other in sources if other.startswith(folder))
    seen, pending = set(), list(changed)
    while pending:
        path = pending.pop()
        if path not in seen:
            seen.add(path)
            pending.extend(dependents[path])
    return seen


def python_tests(changed):
    names = git('ls-files', '-z', '--cached', '--others', '--exclude-standard', '--', '*.py',
                ':!research/output/**', ':!research/archive/**', ':!ai_docs/**').split('\0')
    sources = {name: (ROOT / name).read_text() for name in names if name and (ROOT / name).is_file()}
    return sorted(path for path in affected(changed, sources) & sources.keys()
                  if path.startswith(TEST_ROOTS) and Path(path).name.startswith('test_'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', default='origin/main')
    parser.add_argument('--list', action='store_true', help='show the selection without running it')
    args = parser.parse_args()
    changed = changed_files(args.base)
    scripts = [path for path in changed if path.endswith(('.js', '.mjs', '.cjs')) and (ROOT / path).is_file()]
    tests = python_tests(changed)
    print(f'{len(changed)} changed files select {len(tests)} Python test files and '
          f'the Jest tests related to {len(scripts)} JavaScript files.', flush=True)
    status = 0
    # Never test against a missing engine or one older than the edited source.
    if not args.list and (scripts or tests) and (
            not NATIVE.is_file() or any(path.startswith('src/wasm/') for path in changed)):
        subprocess.run([sys.executable, 'scripts/build_test_artifacts.py', 'native'], cwd=ROOT, check=True)
    if scripts:
        jest = ['node_modules/.bin/jest', '--passWithNoTests', *(['--listTests'] if args.list else []),
                '--findRelatedTests', *scripts]
        status |= subprocess.run(jest, cwd=ROOT).returncode
    if args.list:
        print('\n'.join(tests))
    elif tests:
        code = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-n', 'auto', '--dist', 'loadfile', *tests],
                              cwd=ROOT).returncode
        status |= 0 if code == 5 else code  # A file can hold only slow tests.
    if any(path.startswith(ENGINE) for path in changed):
        print('Engine or scene inputs changed. Also run npm run test:kinematics and npm run test:physics.')
    return 1 if status else 0


if __name__ == '__main__':
    sys.exit(main())
