"""Summarize the original benchmark artifacts around the unified cable solver.

Pass the directory containing the unpacked GitHub Actions artifacts in
2f337256/, a6d10e83/ and d60e4cdb/ subdirectories.
"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))

from autocal._autocal_common import catalogued_machine
from autocal.tools.benchmark_history import base_machine, prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame, nominal_anchors


REVISIONS = ("2f337256", "a6d10e83", "d60e4cdb")
HP3_STRESS = "hangprinter_3_hyst_stickslip"
MACHINES = ("hangprinter_3", HP3_STRESS, "hangprinter_5_pulley_reduced_hyst_stickslip")
FIT_ITERATION = re.compile(r"== iteration (\d+)/")
FIT_RIPPLE = re.compile(r"full-auto run (\S+): stretch_varpro .*? ripple=(\S+)")
FIT_POINTS = re.compile(r"point_fit: .*? points=(\d+) rejected=(\d+)")
GOOD_FITS = re.compile(r"stable_stop .*? good_fits=(\d+/\d+)")
NEXT_SWEEP = re.compile(r"next_sweep score=\S+ fixed=(\[.*?\]) targets=(\[.*?\]) pair=(\[.*?\])")
# The HP3 scene has direct drive, 30 mm drums, no layering and 50 cogging periods per turn.
DRUM_RADIUS_M = 0.030
COGGING_PERIODS = 50


def load_json(path):
    return json.loads(path.read_text())


def load_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def comparison(root):
    for revision in REVISIONS:
        for machine in MACHINES:
            if revision == "d60e4cdb" and machine != HP3_STRESS:
                continue
            artifact = root / revision / f"benchmark-{machine}-1"
            benchmark, = load_jsonl(artifact / f"{machine}.jsonl")
            diagnostics, = (artifact / "diagnostics").iterdir()
            yield revision, machine, benchmark, diagnostics


def reference_anchors(revision, machine, diagnostics):
    base = base_machine(machine)
    if base == machine:
        return np.array(list(nominal_anchors(base).values()))
    scene_name = catalogued_machine(base)["scene"]
    with TemporaryDirectory() as directory:
        source = Path(directory) / scene_name
        source.parent.mkdir(parents=True)
        source.write_bytes(subprocess.check_output(["git", "show", f"{revision}:{scene_name}"], cwd=ROOT))
        _, scene, truth = prepare_benchmark_scene(machine, directory, repo=directory)
        manifest = load_json(diagnostics / "manifest.json")
        if hashlib.sha256(scene.read_bytes()).hexdigest() != manifest["scene_sha256"]:
            raise ValueError(f"{revision} {machine} scene does not match the CI manifest")
        return convention_frame(np.array(list(truth.values())))[0]


def print_trajectory(revision, machine, diagnostics):
    text_log = (diagnostics / "sweeps.full_auto.log").read_text()
    fits = load_jsonl(diagnostics / "sweeps.full_auto_log.jsonl")
    iteration_text = iter(FIT_ITERATION.split(text_log)[1:])
    sections = {int(number): section for number, section in zip(iteration_text, iteration_text)}
    truth = reference_anchors(revision, machine, diagnostics)
    print("Sweeps  Points  Sim (s)  Range RMS  Max error  Anchor B x  Anchor D z  Max step  Stable  Good fits  Ripple")
    for fit in fits:
        if "iteration" not in fit:
            continue
        run = next(run for run in fit["runs"] if run["id"] == fit["selected_run"])
        metrics = run["metrics"]
        anchors = np.array(metrics["pose_fit_anchors"])
        fitted = convention_frame(anchors)[0] if machine != base_machine(machine) else anchors
        max_error = np.max(np.abs(fitted - truth))
        section = sections[fit["iteration"]]
        points = FIT_POINTS.search(section)[1]
        good_fits = GOOD_FITS.search(section)[1]
        ripple = dict(FIT_RIPPLE.findall(section)).get(run["id"], "None")
        step = fit["anchor_step_mm"]
        step_value = "n/a" if step is None else f"{step:.4f}"
        print(f"{fit['num_sweeps']:>6}  {points:>6}  {fit['sim_s']:>7.1f}  "
              f"{metrics['pose_fit_rms_mm']:>9.4f}  {max_error:>9.4f}  {anchors[1, 0]:>10.3f}  {anchors[3, 2]:>10.3f}  "
              f"{step_value:>8}  {fit['stable_streak']:>6}  {good_fits:>9}  {ripple}")


def torque_harmonics(dataset):
    """Use recorded motor and drum forces for an independent phase comparison."""
    samples = {}
    for sweep in dataset["sweeps"]:
        for point in sweep["data_points"]:
            for motor in point["force_observation"]["motors"]:
                if motor["commanded_torque_nm"] is None:
                    continue
                axis = motor["axis"]
                angles = point.get("mu", point["raw_angles_deg"])
                phase = np.deg2rad(angles["ABCD".index(axis)]) * COGGING_PERIODS
                tension = sum(strand["tension_n"] for strand in motor["strands"] if strand["proximal"])
                balance = motor["realized_motor_torque_nm"] + DRUM_RADIUS_M * tension
                samples.setdefault(axis, []).append((phase, balance))
    for axis, points in sorted(samples.items()):
        phase, balance = np.array(points).T
        design = np.column_stack((np.ones(len(phase)), np.sin(phase), np.cos(phase)))
        bias, sine, cosine = np.linalg.lstsq(design, balance, rcond=None)[0]
        residual = balance - design @ np.array((bias, sine, cosine))
        yield axis, len(phase), 1000 * np.hypot(sine, cosine), 1 - np.var(residual) / np.var(balance)


def print_bootstrap_pullout(diagnostics):
    print("Bootstrap pullout before the profile limits and measurement grid")
    for number in (3, 4):
        data = load_json(diagnostics / f"sweeps.equal_strain_{number}.json")
        sweep, = data["sweeps"]
        trace, = data["spool_trace"]
        metadata = sweep["metadata"]
        forces = np.asarray(trace["forces_n"], dtype=float)
        angles = np.asarray(trace["angles_deg"])
        times = np.asarray(trace["time_ms"])
        idle = round(data["config"]["force_tuning"]["force_low_n"], 3)
        for roles, reserve in zip(metadata["direction_forces"], metadata["spool_reserves"]):
            drive, sensor = roles["drive_anchor"], roles["sensor_anchor"]
            payout_mm = reserve["sensor_payout_mm"]
            payout_deg = payout_mm / data["config"]["mm_per_degree"][sensor]
            command = np.isclose(forces[drive], round(roles["pullout_force_n"], 3)) & np.isclose(forces[sensor], idle)
            # The trace can coalesce adjacent nearly identical encoder reads.
            records = np.flatnonzero(command & (np.abs(angles[sensor] - payout_deg) <= 0.1))
            if not records.size:
                raise ValueError(f"No retained pullout sample for sweep {number}, drive {'ABCD'[drive]}")
            read = records[-1]
            previous_commands = np.flatnonzero(~command[:read])
            first = previous_commands[-1] + 1 if previous_commands.size else 0
            lower, upper = sorted(reserve["raw_measured_drive_interval_mm"])
            print(f"  Sweep {number} drive {'ABCD'[drive]} sensor {'ABCD'[sensor]}  "
                  f"interval {lower:.3f} to {upper:.3f} mm  payout {payout_mm:.3f} mm  "
                  f"drive/sensor {angles[drive, read]:.2f}/{angles[sensor, read]:.2f}° at retained capture  "
                  f"{(times[read] - times[first]) / 1000:.1f} s since recorded pullout")


def print_hp3_acquisition(diagnostics):
    log = (diagnostics / "sweeps.full_auto.log").read_text()
    for line in log.splitlines():
        if "auto-tune edge-ramp 1/" in line or "size-tune max travel" in line:
            print(line.strip())
    targets = NEXT_SWEEP.findall(log)[:2]
    print(f"First two selected active sweeps (fixed axes, targets, moving axes): {targets}")
    early_points = load_jsonl(diagnostics / "sweeps.json.partial-points.jsonl")
    first = early_points[0]["point"]
    print(f"First rough point: time {first['timestamp_ms'] / 1000:.3f}s, "
          f"target {first['drive_setpoint_mm']:.5f} mm, encoders {first['raw_angles_deg']}, "
          f"drive {first['l_drive']:.5f} mm, sensor {first['l_sensor']:.5f} mm")
    active_points = load_jsonl(diagnostics / "sweeps.new_001.json.partial-points.jsonl")
    print(f"First active sweep collected {len(active_points)} points.")
    first_active = log.split("Collected sweep nr 5", 1)[0].split("== iteration 1/", 1)[-1]
    for line in first_active.splitlines():
        if "compliance probe" in line and "aborted" in line:
            print(line.strip())

    print_bootstrap_pullout(diagnostics)
    for name in ("sweeps.refining_bootstrap.json", "sweeps.json"):
        print(f"Recorded shaft torque balance by motor phase, {name}")
        for axis, count, amplitude, r2 in torque_harmonics(load_json(diagnostics / name)):
            print(f"  {axis}: {count:3} points, {amplitude:.2f} mN·m amplitude, R² {r2:.3f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact_root", type=Path)
    args = parser.parse_args()
    cases = list(comparison(args.artifact_root))
    print("Commit    Machine                                              Accuracy   Precision  Sweeps     Sim (s)    Wall (s)  Stop")
    for revision, machine, row, _ in cases:
        print(f"{revision}  {machine:<50}  {row['accuracy_mm']:>8.3f}   {row['precision_mm']:>9.3f}  "
              f"{row['sweeps']:>6}  {row['total_sim_s']:>10.3f}  {row['wall_s']:>10.3f}  {row['stop_reason']}")

    for revision, machine, _, diagnostics in cases:
        print(f"\n{revision} {machine}")
        print_trajectory(revision, machine, diagnostics)
        if machine == HP3_STRESS:
            print_hp3_acquisition(diagnostics)


if __name__ == "__main__":
    main()
