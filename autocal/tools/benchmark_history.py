"""Benchmark inputs, measurements, and history for local runs and CI."""

import ast
from datetime import datetime, timezone
from functools import lru_cache
import hashlib
from importlib import metadata
import json
import math
import os
import platform
from pathlib import Path
import re
import signal
from statistics import median
import subprocess
import sys
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[2]
SLIDEPRINTER_FIXTURE = 'public/usd_scenes/calibration/slideprinter.usda'
BENCHMARK_SCENARIOS = {
    'hangprinter_3_hyst_stickslip': dict(
        base_machine='hangprinter_3',
        seed=1,
        stiffness_scale=0.9,
        hysteresis_fraction=0.35,
        hysteresis_recovery_s=90.0,
        friction_scale=4.0,
        stiction_speed=0.25,
    ),
    'hangprinter_5_pulley_reduced_hyst_stickslip': dict(
        base_machine='hangprinter_5_pulley_reduced',
        seed=1,
        stiffness_scale=0.9,
        hysteresis_fraction=0.35,
        hysteresis_recovery_s=90.0,
        friction_scale=4.0,
        stiction_speed=0.25,
        bearing_friction=0.002,
    ),
    'slideprinter': dict(base_machine='slideprinter', planar_scene=SLIDEPRINTER_FIXTURE),
}
MACHINES = (
    'hangprinter_3', 'hangprinter_4', 'hangprinter_5', 'hangprinter_5_pulley_reduced',
    *BENCHMARK_SCENARIOS,
)
MAX_PHYSICS_STEPS = 4_500_000
PATIENCE = 8
METRICS = ('accuracy_mm', 'precision_mm', 'convergence_sim_s', 'total_sim_s')
# Regression ceilings for *unapplied* fits, measured independently of Autocal.
# See FIRST_PRINT.md and the 2026-12-29 finite-servo replays.
REJECTION_LIMITS_MM = {
    'hangprinter_3_hyst_stickslip': dict(uncertainty=1.09, prediction=.061, coordinate_error=.67),
    'hangprinter_5_pulley_reduced_hyst_stickslip': dict(uncertainty=1.70, prediction=.089, coordinate_error=.92),
}
BACKFILL_DIR = ROOT / 'output/autocal-benchmark-backfill'
HISTORY_REF = 'refs/heads/benchmark-history'
FINGERPRINT_VERSION = 2
SCORER_ENTRY = 'autocal/tools/autocal_benchmark.py'
EXECUTION_INPUTS = ('autocal/tests/test_autocal_benchmark.py', 'scripts/build_test_artifacts.py', 'package.json', '.github/workflows/nodejs.yml',
                    'scripts/autocal_benchmark_ci.py', 'autocal/tools/benchmark_history.py')
CATALOG = 'machines/catalog.json'
STRESS_SPOOL_FIXTURE = 'tests/fixtures/kinematics/autocal-stress-spools.json'
LEGACY_TRANSFORM = 'autocal/auto-calibration-simulation-for-hangprinter'
DEPENDENCY_INPUTS = ('package-lock.json', 'requirements.txt', 'autocal/requirements-jax-cpu.txt')


def git(*args, cwd=None):
    return subprocess.run(['git', *args], cwd=cwd or ROOT, check=True,
                          capture_output=True, text=True).stdout.strip()


SCENES = {'slideprinter': 'slideprinter', 'hangprinter_3': 'hp3', 'hangprinter_4': 'hp4', 'hangprinter_5': 'hp5',
          'hangprinter_5_pulley_reduced': 'hp5_pulley_reduced'}
ENTRY_POINTS = ('autocal/autocal.py', 'scripts/autocal_headless.mjs', 'autocal/control/cli/collect_sweep_data.mjs')
# Inputs read as directories rather than through imports. Firmware is its whole
# tree (including submodule commits) minus tests, docs and other machines' configs.
DATA_PREFIXES = ('src/wasm/cable_solver/', 'scripts/build_native_physics.mjs', 'autocal/schemas/',
                 'public/usd_scenes/cable_joint_typed_schema/', 'RRF/')
DATA_EXCLUDED = re.compile(r'(^|/)(tests?|benches|ai_docs|logs|gcodes|firmware)/|\.md$|^RRF/run/vsd/sys/'
                           r'|^RRF/(RepRapFirmware\.wiki|DuetWebControl|DuetSoftwareFramework)$')
PY_IMPORT = re.compile(r'^\s*(?:from\s+(\.*[\w.]*)\s+import\s+([\w\s,()*]+)|import\s+([\w.,\s]+))', re.M)
JS_IMPORT = re.compile(r"""(?:\bfrom\s*|\bimport\s*\(?\s*|require\(\s*|new URL\(\s*)['"](\.{1,2}/[^'"]+)['"]""")
JS_PATH_IN_PY = re.compile(r"""['"]([\w./-]+\.(?:m?js|json|g|usda))['"]""")


def python_imports(path, text, exists):
    """Find local modules and package initializers imported by Python source."""
    package = path.split('/')[:-1]
    pending = [ast.parse(text, filename=path)]
    while pending:
        node = pending.pop()
        # Imports are statements. Expressions cannot contain them, even inside
        # lambdas and comprehensions. Keep walking all other nodes (handlers,
        # match cases, nested definitions, etc.).
        pending.extend(child for child in ast.iter_child_nodes(node) if not isinstance(child, ast.expr))
        if isinstance(node, ast.ImportFrom):
            prefix = package[:len(package) - node.level + 1] if node.level else []
            module = prefix + (node.module.split('.') if node.module else [])
            imports = [module, *(module + [alias.name] for alias in node.names)]
        elif isinstance(node, ast.Import):
            imports = [alias.name.split('.') for alias in node.names]
        else:
            continue
        for parts in imports:
            if not parts:
                continue
            for depth in range(1, len(parts) + 1):
                initializer = '/'.join(parts[:depth]) + '/__init__.py'
                if exists(initializer):
                    yield initializer
            module_file = '/'.join(parts) + '.py'
            if exists(module_file):
                yield module_file


@lru_cache(maxsize=2048)
def import_candidates(path, blob):
    """Parse immutable source once, resolving paths against each revision separately.

    An unchanged import can start resolving when a module or package initializer
    appears in a later tree. Relative imports also depend on the importing path.
    """
    text = blob_text(blob)
    if path.endswith('.py'):
        return (*python_imports(path, text, lambda _: True), *JS_PATH_IN_PY.findall(text))
    return tuple(os.path.normpath(os.path.join(os.path.dirname(path), spec.split('?')[0]))
                 for spec in JS_IMPORT.findall(text))


@lru_cache(maxsize=16)
def runtime_files(commit, version):
    """Repository files the headless run can load at this commit: the Python and
    JavaScript import closures from the entry points, plus DATA_PREFIXES."""
    blobs = {}
    for line in git('ls-tree', '-r', commit).splitlines():
        entry, path = line.split('\t', 1)
        blobs[path] = entry.rsplit(' ', 1)[1]
    seen, todo = set(), [p for p in ENTRY_POINTS if p in blobs]
    while todo:
        path = todo.pop()
        if path in seen:
            continue
        seen.add(path)
        if path.endswith(('.js', '.mjs')) or (path.endswith('.py') and version == 2):
            todo.extend(p for p in import_candidates(path, blobs[path]) if p in blobs)
        elif path.endswith('.py'):
            text = blob_text(blobs[path])
            here = path.rsplit('/', 1)[0]
            for base, names, plain in PY_IMPORT.findall(text):
                modules = [m.strip() for m in plain.split(',')] if plain else [base]
                if base:
                    names = [n.strip().split(' as ')[0] for n in names.strip('()').split(',')]
                    modules += [f'{base}.{n}' if base.strip('.') else base + n for n in names if n]
                for module in modules:
                    dots = len(module) - len(module.lstrip('.'))
                    stem = module.lstrip('.').replace('.', '/')
                    roots = ['/'.join(here.split('/')[:len(here.split('/')) - dots + 1])] if dots else ['', 'autocal', here]
                    for root in roots:
                        for candidate in (f'{root}/{stem}.py', f'{root}/{stem}/__init__.py'):
                            candidate = candidate.lstrip('/')
                            if candidate in blobs:
                                todo.append(candidate)
            todo += [p for p in JS_PATH_IN_PY.findall(text) if p in blobs]
    data = {p for p in blobs if p.startswith(DATA_PREFIXES) and not DATA_EXCLUDED.search(p)}
    return {p: blobs[p] for p in seen | data}, blobs


@lru_cache(maxsize=None)
def blob_text(blob):
    return subprocess.run(['git', 'cat-file', 'blob', blob], cwd=ROOT, capture_output=True,
                          text=True, errors='replace', check=True).stdout


def catalog_inputs(blobs, machine):
    files = {CATALOG, LEGACY_TRANSFORM, 'scripts/build_cable_wasm.mjs', *DEPENDENCY_INPUTS}
    files.update(p for p in blobs if p.startswith('RRF/run/vsd/sys/') and not Path(p).name.startswith('config'))
    if CATALOG in blobs:
        catalog = json.loads(blob_text(blobs[CATALOG]))
        entries = catalog['machines']
        matches = [entry for entry in entries
                   if machine in (entry['name'].lower(), *(alias.lower() for alias in entry['nicknames']))]
        scenes = {entry['scene'] for entry in matches}
        files.update(entry['rrf_config'] for entry in entries if entry['scene'] in scenes and entry.get('rrf_config'))
        pending = [*scenes, *(entry['autocal_scene'] for entry in matches if entry.get('autocal_scene'))]
        while pending:
            scene = pending.pop()
            if scene not in blobs or scene in files:
                continue
            files.add(scene)
            pending.extend(os.path.normpath(os.path.join(os.path.dirname(scene), ref))
                           for ref in re.findall(r'@([^@\n]+)@', blob_text(blobs[scene])))
    return files


def base_machine(machine):
    scenario = BENCHMARK_SCENARIOS.get(machine)
    return scenario['base_machine'] if scenario else machine


def prepare_benchmark_scene(machine, directory, repo=ROOT):
    """Prepare a scenario scene and its truth anchors, or use the catalog defaults."""
    scenario = BENCHMARK_SCENARIOS.get(machine)
    if scenario is None:
        return machine, None, None
    base = scenario['base_machine']
    if planar_scene := scenario.get('planar_scene'):
        scene = Path(repo) / planar_scene
        anchors = re.findall(r'def Xform "Anchor([A-Z])"[^}]*?xformOp:translate = \(([^)]+)\)', scene.read_text())
        truth = {label: [float(value) * 1000 for value in position.split(',')[:2]]
                 for label, position in anchors}
        return base, scene, truth
    # Lazy import so stdlib-only CI checks (scripts/autocal_benchmark_ci.py) never require numpy.
    import numpy as np
    from autocal._autocal_common import catalogued_machine
    from autocal.tools.imperfect_machine import (
        draw, nominal_anchors, perturbed_scene, scaled_cogging, scaled_motor_friction,
        with_cable_hysteresis, with_wheel_bearing_friction,
    )

    imperfection = draw(base, scenario['seed'], stiffness_scale=scenario.get('stiffness_scale'))
    source = Path(repo) / catalogued_machine(base)['scene']
    scene, _ = perturbed_scene(source.read_text(), imperfection['shifts_mm'], imperfection['stiffness_scale'])
    if scenario.get('cogging_scale') is not None or scenario.get('cogging_freq') is not None:
        scene = scaled_cogging(scene, scenario.get('cogging_scale', 1.0), scenario.get('cogging_freq'))
    if scenario.get('friction_scale') is not None or scenario.get('stiction_speed') is not None:
        scene = scaled_motor_friction(scene, scenario.get('friction_scale', 1.0), scenario.get('stiction_speed'))
    if scenario.get('hysteresis_fraction'):
        scene = with_cable_hysteresis(scene, scenario['hysteresis_fraction'], scenario.get('hysteresis_recovery_s', 0.0))
    if scenario.get('bearing_friction'):
        scene = with_wheel_bearing_friction(scene, scenario['bearing_friction'])
    spool_fixture = Path(repo) / STRESS_SPOOL_FIXTURE
    if spool_fixture.is_file():
        # Keep the existing plant inputs on these two fixed-radius stress rigs.
        # Backfills from revisions preceding the fixture use their own defaults.
        slope = json.loads(spool_fixture.read_text())[machine]
        scene = re.sub(
            r'(?m)^([ \t]*)(custom double cablePath:stiffnessPerUnitLength = [^\n]+)$',
            lambda m: f'{m[0]}\n{m[1]}custom double cablePath:spoolRadialFlattening = {slope:.17g}',
            scene,
        )
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    scene_path = directory / 'input-scene.usda'
    scene_path.write_text(scene)
    truth = {name: (np.add(anchor, imperfection['shifts_mm'][name])).round(6).tolist()
             for name, anchor in nominal_anchors(base).items()}
    return base, scene_path, truth


def fingerprint(commit, machine, version=FINGERPRINT_VERSION):
    """Hash tracked runtime inputs. Version 1 is retained for backfill imports."""
    if version not in (1, 2):
        raise ValueError(f'Unsupported benchmark fingerprint version {version}')
    files, blobs = runtime_files(commit, version)
    base = base_machine(machine)
    scene = SCENES[base]
    paths = {f'public/usd_scenes/{scene}.usda', f'RRF/run/vsd/sys/config_{scene}.g'}
    if planar_scene := BENCHMARK_SCENARIOS.get(machine, {}).get('planar_scene'):
        paths.add(planar_scene)
    if version == 2:
        paths.update(catalog_inputs(blobs, base))
    files = {**files, **{p: blobs[p] for p in paths if p in blobs}}
    items = sorted(files.items())
    if machine in BENCHMARK_SCENARIOS:
        if 'autocal/tools/imperfect_machine.py' in blobs:
            items.append(('autocal/tools/imperfect_machine.py', blobs['autocal/tools/imperfect_machine.py']))
        if version == 2 and not BENCHMARK_SCENARIOS[machine].get('planar_scene') and STRESS_SPOOL_FIXTURE in blobs:
            items.append((STRESS_SPOOL_FIXTURE, blobs[STRESS_SPOOL_FIXTURE]))
        items.append(('__scenario__', json.dumps(BENCHMARK_SCENARIOS[machine], sort_keys=True)))
    return hashlib.sha256(json.dumps(items).encode()).hexdigest()[:20]


def execution_fingerprint(commit):
    """Hash the CI benchmark harness separately from simulated runtime inputs."""
    _, blobs = runtime_files(commit, FINGERPRINT_VERSION)
    inputs = [(path, blobs.get(path)) for path in EXECUTION_INPUTS]
    action = '.github/actions/autocal-benchmark/action.yml'
    # Keep execution hashes for commits before the composite action was introduced.
    if action in blobs:
        inputs.append((action, blobs[action]))
    if 'scripts/first_print.mjs' in blobs:
        inputs.extend((path, blobs.get(path)) for path in (
            'scripts/first_print.mjs', 'autocal/tools/first_print.py', 'autocal/tools/print_artifact.py',
            'integrations/shared/driveLink.mjs'))
    if 'scripts/bed_plane.mjs' in blobs:
        inputs.append(('scripts/bed_plane.mjs', blobs['scripts/bed_plane.mjs']))
    return hashlib.sha256(json.dumps(inputs).encode()).hexdigest()


def scorer_fingerprint(root):
    """Hash the running scorer and its transitive local Python imports."""
    files, pending = {}, [SCORER_ENTRY]
    while pending:
        path = pending.pop()
        if path in files:
            continue
        source = (root / path).read_bytes()
        files[path] = hashlib.sha256(source).hexdigest()
        pending.extend(python_imports(path, source, lambda p: (root / p).is_file()))
    return 'sha256:' + hashlib.sha256(json.dumps(sorted(files.items())).encode()).hexdigest()


def installed_node_packages(modules):
    packages = {}
    for path in sorted(modules.glob('*')):
        if path.name.startswith('.'):
            continue
        candidates = sorted(path.glob('*')) if path.name.startswith('@') else [path]
        for package in candidates:
            manifest = package / 'package.json'
            if manifest.is_file():
                info = json.loads(manifest.read_text())
                name = str(package.relative_to(modules))
                packages[name] = info.get('version')
                for child, version in installed_node_packages(package / 'node_modules').items():
                    packages[f'{name}/node_modules/{child}'] = version
    return packages


@lru_cache(maxsize=8)
def dependency_environment(modules):
    return dict(python=platform.python_version(),
                system=platform.system(), architecture=platform.machine(),
                openblas_coretype=os.environ.get('OPENBLAS_CORETYPE'),
                python_packages=sorted([d.metadata['Name'].lower(), d.version] for d in metadata.distributions()),
                node=subprocess.check_output(['node', '--version'], text=True).strip(),
                node_packages=installed_node_packages(modules))


@lru_cache(maxsize=None)
def revision_observation_protocol(commit):
    """Chart and review provenance for existing results, without editing history rows."""
    if not re.fullmatch(r"[a-f0-9]{7,40}", commit):
        return "unknown"
    if subprocess.run(["git", "cat-file", "-e", f"{commit}:autocal/observations.py"], cwd=ROOT,
                      capture_output=True).returncode == 0:
        return "hardware-v1"
    for ancestor, protocol_name in (("6463814c", "command-filtered"),
                                    ("57922e20", "simulator-force"),
                                    ("4e85c2f6", "firmware-anchor")):
        result = subprocess.run(["git", "merge-base", "--is-ancestor", ancestor, commit],
                                cwd=ROOT, capture_output=True)
        if result.returncode == 0:
            return protocol_name
        if result.returncode != 1:
            return "unknown"
    return "earlier"


def observation_protocol(row):
    return row.get("observation_protocol") or revision_observation_protocol(row.get("commit", ""))


def settings(max_steps=MAX_PHYSICS_STEPS):
    result = dict(max_physics_steps=max_steps, patience=PATIENCE, recording_mode='none',
                  omp_threads=1, blas_threads=1, xla_cpu_multi_thread_eigen=False)
    if core := os.environ.get('OPENBLAS_CORETYPE'):
        result['openblas_coretype'] = core
    return result


def run_autocal(machine, dataset, repo, log, timeout_s, max_steps=MAX_PHYSICS_STEPS, scene=None, extra_args=(), *,
                prebuilt=False, save_print_start=False):
    env = {key: os.environ[key] for key in ('PATH', 'HOME', 'LANG', 'LD_LIBRARY_PATH', 'OPENBLAS_CORETYPE') if key in os.environ}
    if prebuilt:
        env['HP_SIM5_RRF_BINARY'] = str(repo / 'RRF/build/rrf_simulator')
        env['HP_SIM5_NATIVE_ENGINE'] = str(repo / 'src/wasm/cable_solver/target/native/physics.node')
    if scene is not None:
        env['HP_SIM5_AUTOCAL_SCENE'] = str(scene)
    if save_print_start:
        env['HP_SIM5_SAVE_PRINT_START'] = '1'
        # The portable runner supplies the native addon on VMs without Rust.
        for key in ('HP_SIM5_NATIVE_ENGINE', 'HP_SIM5_RRF_BINARY', 'HP_SIM5_BATCH_BUILD_DIR'):
            if key in os.environ:
                env.setdefault(key, os.environ[key])
    env.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1',
               XLA_FLAGS='--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1',
               HP_SIM5_AUTOCAL_JOB='1', HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS=str(max_steps))
    command = [sys.executable, 'autocal/autocal.py', '--headless-sim', '--machine-type', machine,
               '--dataset', str(dataset), '--recording-mode', 'none', '--patience', str(PATIENCE), *extra_args]
    with log.open('w') as output, subprocess.Popen(
            command, cwd=repo, env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True) as process:
        try:
            return process.wait(timeout=timeout_s)
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def measurement(commit, machine, *, repeat=1, max_steps=MAX_PHYSICS_STEPS, ci=False):
    run_id = os.environ.get('GITHUB_RUN_ID') if ci else None
    attempt = os.environ.get('GITHUB_RUN_ATTEMPT') if ci else None
    return dict(commit=commit, machine=machine, observation_protocol=revision_observation_protocol(commit), fingerprint=fingerprint(commit, machine),
                fingerprint_version=FINGERPRINT_VERSION,
                date=git('show', '-s', '--format=%cI', commit), subject=git('show', '-s', '--format=%s', commit),
                measurement_id=f'ci:{run_id}:{attempt}:{machine}' if run_id else uuid4().hex,
                recorded_at=datetime.now(timezone.utc).isoformat(), repeat=repeat, settings=settings(max_steps),
                scorer_revision=git('rev-parse', 'HEAD'),
                scorer=scorer_fingerprint(ROOT),
                execution_fingerprint=execution_fingerprint(commit) if ci else None,
                github_run_id=run_id, github_run_attempt=attempt,
                runner_arch=os.environ.get('RUNNER_ARCH') if ci else None)


def regressions(previous, current):
    """Metrics with a review-worthy degradation, keyed by metric."""
    findings = {}
    for key in METRICS:
        old, new = previous.get(key), current.get(key)
        if old is None:
            continue
        if new is None:
            findings[key] = f'{key} is unavailable (previously {old:.3g})'
            continue
        accuracy_crossing = key == 'accuracy_mm' and old <= 1 < new
        margin = old * 0.05 if key.endswith('_s') else max(0.2, old * 0.1)
        if accuracy_crossing or new > old + margin:
            target = ' (crossed the 1 mm target)' if accuracy_crossing else ''
            findings[key] = f'{key} increased from {old:.3f} to {new:.3f}{target}'
    return findings


def read_results(path):
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


# Per-parameter scores added to earlier rows by scripts/backfill_autocal_parameters.py.
ENRICHMENT_KEYS = ('anchor_errors_mm', 'line_stiffness')


def _without_enrichment(row):
    return {key: value for key, value in row.items() if key not in ENRICHMENT_KEYS}


def measurement_identity(row):
    if row.get('measurement_id'):
        return row['measurement_id']
    original = json.dumps(_without_enrichment(row), sort_keys=True)
    return 'legacy:' + hashlib.sha256(original.encode()).hexdigest()


def merge_results(*sources):
    """Deduplicate transfers of the same observation while preserving repeated runs.

    Copies that differ only by per-parameter scores are the same observation. Each
    score is merged on its own; two different values for one score are a conflict."""
    rows = {}
    for source in sources:
        for row in source:
            identity = measurement_identity(row)
            existing = rows.setdefault(identity, row)
            if existing == row:
                continue
            if _without_enrichment(existing) != _without_enrichment(row):
                raise ValueError(f'Conflicting rows for measurement {identity}')
            merged = dict(existing)
            for key in ENRICHMENT_KEYS:
                if key in row:
                    if key in merged and merged[key] != row[key]:
                        raise ValueError(f'Conflicting {key} for measurement {identity}')
                    merged[key] = row[key]
            rows[identity] = merged
    return sorted(rows.values(), key=lambda r: (datetime.fromisoformat(r['date']), r['commit'],
                                               r['machine'], r.get('recorded_at') or '',
                                               r.get('measurement_id') or ''))


def results_text(rows):
    return ''.join(json.dumps(row, allow_nan=False) + '\n' for row in rows)


def write_results(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f'.{path.name}.{uuid4().hex}')
    temporary.write_text(results_text(rows))
    temporary.replace(path)


def verified_results(rows, *, defer_missing=False):
    """Resolve legacy short SHAs and check each submission against its recorded commit."""
    for row in rows:
        machine = row['machine']
        if machine not in MACHINES or not re.fullmatch(r'[0-9a-f]{7,40}', row['commit']):
            raise ValueError(f'Invalid benchmark machine or commit: {machine} {row["commit"]}')
        try:
            commit = git('rev-parse', '--verify', '--quiet', row['commit'] + '^{commit}')
        except subprocess.CalledProcessError as error:
            if not defer_missing or error.returncode != 1:
                raise
            print(f"::warning::Deferring backfill for unavailable commit {row['commit']} ({machine})")
            continue
        if row['fingerprint'] != fingerprint(commit, machine, row.get('fingerprint_version', 1)):
            raise ValueError(f'Fingerprint mismatch for {machine} at {commit}')
        yield dict(row, commit=commit)


def protocol(row):
    return (observation_protocol(row), json.dumps(row.get('settings'), sort_keys=True), row.get('scorer'),
            json.dumps(row.get('environment', row.get('dependency_inputs')), sort_keys=True))


def metric_medians(rows):
    result = {}
    for key in METRICS:
        values = [row[key] for row in rows if row.get(key) is not None]
        # Convergence requires a majority of runs to report a convergence time.
        minimum = len(rows) // 2 + 1 if key == 'convergence_sim_s' else 1
        result[key] = median(values) if len(values) >= minimum else None
    return result


def verified_rejection(row):
    """Only the benchmark verifier emits these rows. Recheck bounds at the CI boundary."""
    limits = REJECTION_LIMITS_MM.get(row.get('machine'))
    metrics = row.get('rejected_fit_mm')
    return (row.get('status') == 'rejected' and limits is not None
            and row.get('stop_reason') == 'joint-budget-exhausted' and row.get('attempts') == 8
            and row.get('failed_checks') == ['geometry uncertainty']
            and isinstance(metrics, dict)
            and all(type(metrics.get(k)) in (int, float) and math.isfinite(metrics[k])
                    and 0 <= metrics[k] <= limit for k, limit in limits.items())
            and metrics['uncertainty'] > 1)


def markdown_summary(rows, *, by_fingerprint=False):
    group_name = 'runtime fingerprint' if by_fingerprint else 'tested commit'
    review_note = '' if by_fingerprint else (
        '▲ marks a review threshold crossed since the preceding successful input under the same protocol. ')
    lines = ['# Autocal benchmark history', '',
             'Accuracy is maximum applied anchor coordinate error in mm. Precision is the largest '
             'split-fit anchor coordinate difference in mm. Convergence is simulated seconds to '
             'within 2 mm of truth. Total is simulated seconds for the whole run.', '',
             f'Rows group measurements by {group_name} and scoring protocol. Values are medians '
             'of successful runs. Convergence requires a majority to report a time. '
             + review_note + 'Individual results, wall times, and failures are in `results.jsonl`.', '']
    for machine in MACHINES:
        lines += [f'## {machine}', '',
                  '| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |',
                  '|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|']
        groups = {}
        for row in rows:
            if row['machine'] == machine:
                identity = (row.get('fingerprint_version', 1), row['fingerprint']) if by_fingerprint else row['commit']
                groups.setdefault((identity, protocol(row)), []).append(row)
        table, previous = [], {}
        for (_, config), group in groups.items():
            first = group[0]
            successes = [row for row in group if row['status'] == 'ok']
            m = metric_medians(successes)
            findings = regressions(previous.get(config, {}), m) if successes and not by_fingerprint else {}
            cells = []
            for key, value in m.items():
                if value is None:
                    cell = 'unavailable' if successes else '–'
                else:
                    cell = f'{value:.2f}' if key.endswith('_mm') else f'{value:.0f}'
                cells.append(f'**{cell} ▲**' if key in findings else cell)
            if successes:
                previous[config] = m
            sweeps = [row['sweeps'] for row in successes if row.get('sweeps') is not None]
            sweeps = f'{median(sweeps):g}' if sweeps else '–'
            stops = ', '.join(sorted({row['stop_reason'] for row in group if row.get('stop_reason')}))
            status = ', '.join(sorted({row['status'] for row in group}))
            for row in group:
                if verified_rejection(row):
                    fit = row['rejected_fit_mm']
                    status += (f" (unapplied fit in mm, uncertainty {fit['uncertainty']:.4f}, "
                               f"prediction {fit['prediction']:.4f}, coordinate error {fit['coordinate_error']:.4f})")
            if first.get('settings') is None:
                status += ' (legacy)'
            subject = first['subject'][:80].replace('|', '&#124;')
            fp = f'v{first.get("fingerprint_version", 1)} {first["fingerprint"]}'
            table.append(f'| {first["commit"][:10]} | {fp} | {first["date"][:16]} | {len(successes)}/{len(group)} '
                         f'| {" | ".join(cells)} | {sweeps} | {stops} | {status} | {subject} |')
        lines += table[::-1] + ['']
    return '\n'.join(lines)
