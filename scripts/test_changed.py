#!/usr/bin/env python3
"""Select Jest and pytest files by dependency and boundary suites by input path."""
import argparse
import ast
from collections import defaultdict
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
TEST_ROOTS = ('autocal/tests/', 'tests/python/', 'research-program/tests/')
ENGINE = ('src/wasm/', 'src/js/cable_joints_3d/', 'public/wasm/cable_solver.wasm',
          'public/usd_scenes/', 'hp-sim-3d/app/headlessWorld.js')
INVARIANTS = ENGINE + ('autocal/closure_fit.py', 'autocal/range_model.py', 'autocal/flex.py',
                       'tests/python/test_semantic_invariants.py')
JOURNEY = ENGINE + ('tests/print_journey.test.mjs', 'machines/', 'integrations/', 'hp-sim-3d/app/',
                    'public/klipper/', 'RRF/', 'klipper', 'scripts/compile_gcode.py', 'scripts/klipper_file.py')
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
    selected = affected(changed, sources)
    # CFFI loads a shared object. Python imports cannot see its C dependencies.
    if any(path.startswith(('hp_kinematics/bindings/', 'hp_kinematics/include/hangprinter_homing.h',
                            'hp_kinematics/include/spool_history.h', 'hp_kinematics/Makefile')) for path in changed):
        selected.update(('tests/python/test_kinematics_bindings.py', 'tests/python/test_homing_core.py'))
    if any(path.startswith(('hp_kinematics/bindings/', 'hp_kinematics/calibration/', 'hp_kinematics/Makefile',
                            'autocal/control/behaviors/force_tuning.mjs',
                            'autocal/control/behaviors/spool_reserve.mjs')) for path in changed):
        selected.add('tests/python/test_calibration_controllers.py')
    return sorted(path for path in selected & sources.keys()
                  if path.startswith(TEST_ROOTS) and Path(path).name.startswith('test_'))


def boundary_suites(changed):
    # Imports cannot trace a solver change through compiled engines, firmware
    # packets or scene data. Run these checks even on a Rust-only diff.
    return [suite for suite, inputs in [('test:portable', ('hp_kinematics/',)),
                                       ('test:invariants', INVARIANTS), ('test:journey', JOURNEY)]
            if any(path.startswith(inputs) for path in changed)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', default='origin/main')
    parser.add_argument('--list', action='store_true', help='show the selection without running it')
    args = parser.parse_args()
    changed = changed_files(args.base)
    scripts = [path for path in changed if path.endswith(('.js', '.mjs', '.cjs')) and (ROOT / path).is_file()]
    suites = boundary_suites(changed)
    tests = python_tests(changed)
    if 'test:invariants' in suites:
        tests = [path for path in tests if path != 'tests/python/test_semantic_invariants.py']
    print(f'{len(changed)} changed files select {len(tests)} Python test files and '
          f'the Jest tests related to {len(scripts)} JavaScript files.', flush=True)
    status = 0
    for suite in suites:
        print(f'npm run {suite}', flush=True)
        if not args.list:
            status |= subprocess.run(['npm', 'run', suite], cwd=ROOT).returncode
    # Never test against a missing engine or one built for another branch. Quick when it is current.
    if not args.list and (scripts or tests):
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
        print('Engine or scene inputs changed. Also run npm run test:kinematics and npm test.')
    return 1 if status else 0


if __name__ == '__main__':
    sys.exit(main())
