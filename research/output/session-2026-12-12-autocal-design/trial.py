"""Fresh headless RRF calibration. Only the scorer reads scene coordinates."""
import hashlib
import json
import os
from pathlib import Path
import resource
import subprocess
import sys
import time

import numpy as np
from autocal._autocal_common import catalogued_machine
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, MACHINES, prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame, nominal_anchors, perturbed_scene

# Unpublished seeds. Vary planform as well as vertical offsets, independently of firmware.
for index, machine in enumerate(MACHINES[:4]):
    BENCHMARK_SCENARIOS[f"blind{index}"] = dict(
        base_machine=machine, seed=8231 + index, friction_scale=[2.6, 3.2, 1.8, 2.2][index],
        cogging_scale=[1.25, 1.5, 1.1, 1.25][index], stiction_speed=0.17,
        hysteresis_fraction=[0.25, 0.19, 0.16, 0.23][index], hysteresis_recovery_s=53.,
        bearing_friction=0.001 if index in (1, 3) else 0.0)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def trial(folder, case, *args):
    repo = Path.cwd()
    folder = Path(folder).resolve() / case
    folder.mkdir(parents=True, exist_ok=False)
    machine, scene, truth = prepare_benchmark_scene(case, folder, repo)
    truth = truth or nominal_anchors(machine)
    scene = scene or repo / catalogued_machine(machine)["scene"]
    if case.startswith("blind"):
        rng = np.random.default_rng(591 + int(case[-1]))
        shifts = {key: [*rng.uniform(-180, 180, 2).tolist(), 0.] for key in list(truth)[:-1]}
        shifts[list(truth)[-1]] = [0., 0., float(rng.uniform(-220, 220))]
        scene.write_text(perturbed_scene(scene.read_text(), shifts, 1.)[0])
        truth = {key: np.add(val, shifts[key]).tolist() for key, val in truth.items()}
    (folder / "truth.json").write_text(json.dumps(truth))
    dataset = folder / "sweeps.json"
    rrf = repo / "RRF/build/rrf_simulator"
    engine = repo / "src/wasm/cable_solver/target/native/physics.node"
    env = dict(os.environ, HP_SIM5_NATIVE_ENGINE=str(engine), HP_SIM5_RRF_BINARY=str(rrf),
               HP_SIM5_AUTOCAL_SCENE=str(scene), HP_SIM5_AUTOCAL_JOB='1', HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS='4500000',
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
    code = """import time, runpy, sys, pathlib
start = time.process_time()
try:
    runpy.run_path('autocal/autocal.py', run_name='__main__')
finally:
    pathlib.Path(sys.argv[sys.argv.index('--dataset')+1]).with_suffix('.cpu').write_text(str(time.process_time()-start))
"""
    command = [sys.executable, "-c", code, "--headless-sim", "--machine-type", machine,
               "--dataset", str(dataset), "--recording-mode", "none", "--patience", "8", *args]
    start = time.monotonic()
    with (folder / 'run.log').open('w') as log:
        proc = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=3600)
    elapsed = time.monotonic() - start
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    def read(name):
        p = folder / name
        return json.loads(p.read_text()) if p.is_file() else {}
    manifest = read("sweeps.headless/manifest.json")
    final = (manifest.get("firmware_final") or {}).get("M669")
    applied = bool(manifest.get("saved_parameters_permanent") and final
                   and any(cmd.startswith("M669 ") for cmd in manifest.get("applied_parameters", [])))
    row = dict(case=case, args=args, code=proc.returncode, applied=applied,
               stop=manifest.get('stop_reason'), machine_s=manifest.get("simulated_s"),
               controller_cpu_s=read('sweeps.cpu'), tree_cpu_s=usage.ru_utime + usage.ru_stime, wall_s=elapsed,
               scene_sha256=sha(scene), rrf_sha256=sha(rrf), engine_sha256=sha(engine))
    for label, path in [('rough', 'sweeps.rough_bootstrap.json'), ('fit', 'sweeps.json')]:
        data = read(path)
        row[label + '_points'] = sum(len(s['data_points']) for s in data.get('sweeps', []))
        row[label + '_sweeps'] = len(data.get("sweeps", []))
    if applied:
        coords = parse_anchor_coordinates(final)
        assert coords.keys() == truth.keys()
        errors = convention_frame([coords[k] for k in truth])[0] - convention_frame(list(truth.values()))[0]
        row.update(anchor_errors_mm=errors.tolist(), max_mm=float(np.abs(errors).max()),
                   applied_commands=manifest.get('applied_parameters'))
    (folder / 'result.json').write_text(json.dumps(row, indent=2) + '\n')
    print(case, proc.returncode, row.get('max_mm'), row.get('machine_s'), flush=True)


if __name__ == '__main__':
    trial(*sys.argv[1:])
