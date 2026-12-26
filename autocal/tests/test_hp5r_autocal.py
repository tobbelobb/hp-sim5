"""HP5r calibration checks at the fit and live firmware boundaries."""
from argparse import Namespace
import hashlib
import json
import os
import shutil
import subprocess

import numpy as np
import pytest

from autocal.active_learning import dataset_sweep_configs
from autocal.headless_sim import HeadlessSimulation
from autocal.observations import load_observations
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, fit_pose_least_squares
from autocal.rough_bootstrap import assess_rough_geometry, next_rough_sweep
from autocal.tests.test_autocal_benchmark import verify_extra_sensor_dataset
from autocal.tools.benchmark_history import ROOT, prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame
from scripts.build_test_artifacts import RRF_BINARY, build

IMPAIRED_HP5R = 'hangprinter_5_pulley_reduced_hyst_stickslip'
REFERENCE = ROOT / 'autocal/data/references/benchmark_923c2baa_hangprinter_5_pulley_reduced.json'


def test_hp5r_fit_on_recorded_sweeps():
    data = json.loads(REFERENCE.read_text())
    verify_extra_sensor_dataset(data)
    # This nominal simulation recorded the true geometry in M669. Start from
    # perturbed heights so a fitter which returns its initial guess fails.
    truth = np.array([data['config']['m669'][axis] for axis in 'ABCDI'], dtype=float)
    seed = truth.copy()
    seed[:, 2] += [4., -4., 2., -3., 5.]
    fit = fit_pose_least_squares(data, seed, fit_home_offsets=True,
                                 home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM)
    assert fit['success']
    assert fit['rms_mm'] < 0.05
    error = convention_frame(fit['anchors'])[0] - convention_frame(truth)[0]
    assert np.max(np.abs(error)) < 2.0
    assert abs(error[-1, 2]) < 1.15


@pytest.mark.slow
def test_hp5r_stickslip_force_and_encoder_round_trip(tmp_path, monkeypatch):
    build('rrf')
    archived_rrf = tmp_path / 'archived-rrf'
    shutil.copy2(RRF_BINARY, archived_rrf)
    monkeypatch.setenv('HP_SIM5_RRF_BINARY', str(archived_rrf))
    machine, scene, _ = prepare_benchmark_scene(IMPAIRED_HP5R, tmp_path)
    monkeypatch.setenv('HP_SIM5_AUTOCAL_SCENE', str(scene))
    monkeypatch.setenv('HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS', '5000')
    args = Namespace(machine_type=machine, find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     buildup_factor=0, keep_sim_alive=False)

    with HeadlessSimulation(args, []) as service:
        # Perfect servos: this round trip checks the encoders and torque
        # commands, not the drives' tracking (autocal's default is the ODrive).
        service.request('payload', payload={'type': 'simulation_settings',
                                          'closedLoopMotorsEnabled': True,
                                          'closedLoopServoSpeedup': 'perfect'})

        def send(line):
            return service.request('gcode', line=line)['result']['reply']

        def encoders():
            reply = send('M569.3 P40.0:41.0:42.0:43.0:44.0')
            # RRF prints an encoder list with a trailing comma.
            return [float(field) for field in reply.strip().strip('[]').split(',') if field.strip()]

        initial = encoders()
        send('G91')
        send('G1 H2 U-10 F600')
        send('M400')
        moved = encoders()

        # RRF M569.4 takes line force in N. With 2:1 reeving and a 30 mm
        # drum, a 5 N change gives 0.075 Nm, enough to reverse even against
        # the stress fixture's 0.020 Nm dry friction and 0.010 Nm cogging.
        # Hold A/B/I in position and C at 5 N throughout D's load cycle.
        windows = []
        for force_n in (10, 15, 20, 10):
            reply = send(f'M569.4 P40.0:41.0:42.0:43.0:44.0 T0:0:5:{force_n}:0')
            assert f'-0.075000 Nm, {-0.015 * force_n:.6f} Nm' in reply, reply
            # Allow the initial transient, then sample the last second of each hold.
            service.request('advance', seconds=0.5)
            samples = []
            for _ in range(20):
                service.request('advance', seconds=0.05)
                samples.append(encoders())
            windows.append(samples)
        reply = send('M569.4 P40.0:41.0:42.0:43.0:44.0 T0')
        assert reply.count('pos_mode') == 5
        (service.directory / 'encoder-samples.json').write_text(json.dumps({
            'initial_deg': initial, 'after_move_deg': moved,
            'force_cycle_samples_deg': windows, 'sample_interval_s': 0.05,
        }))

    assert service.manifest['rrf_binary'] == str(archived_rrf)
    assert service.manifest['rrf_sha256'] == hashlib.sha256(archived_rrf.read_bytes()).hexdigest()
    # RRF commands 10 mm of line as 38.25° of D's spool, which a perfect servo
    # turns. (The servo modelled on the holding torque stalled near 21°
    # against the other lines; the ODrive drive reaches 35.4°.)
    assert -39 < moved[3] - initial[3] < -37.5
    angles = np.asarray(windows)
    assert angles.shape == (4, 20, 5) and np.isfinite(angles).all()
    base, first, continued, restored = angles[:, :, 3].mean(axis=1)
    # Each increase must move D by at least four encoder counts on average.
    assert first < base - 0.04 and continued < first - 0.04, angles[:, :, 3]
    assert restored > continued + 0.04 and abs(restored - base) < 0.30, angles[:, :, 3]
    assert np.ptp(angles[:, :, [0, 1, 4]], axis=(0, 1)).max() < 1.0, angles
    for process in service.manifest['owned_services']:
        with pytest.raises(ProcessLookupError):
            os.kill(process['pid'], 0)

@pytest.mark.slow
def test_hp5r_impaired_sweep_probes_fits_and_plans_refinement(tmp_path, monkeypatch):
    machine, scene, _ = prepare_benchmark_scene(IMPAIRED_HP5R, tmp_path)
    monkeypatch.setenv('HP_SIM5_AUTOCAL_SCENE', str(scene))
    monkeypatch.setenv('HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS', '120000')
    # Resume at a representative post-bootstrap acquisition from the seed-1
    # impaired benchmark. Freeze its held lines and manual pullout envelope
    # so the test budget goes to acquisition, probing, and the subsequent fit.
    # Use archived encoder sweeps to supply the checked estimate Autocal would pass.
    bootstrap_fit, bootstrap_quality = assess_rough_geometry(load_observations(REFERENCE))
    assert bootstrap_quality["ready"], bootstrap_quality
    config = tmp_path / 'sweep.cfg'
    config.write_text('0,4 1 3 fixed=-523.5778,0\n')
    args = Namespace(machine_type=machine, find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     buildup_factor=0, keep_sim_alive=False)
    collector = []
    with HeadlessSimulation(args, collector) as service:
        command = [
            'node', 'autocal/control/cli/collect_sweep_data.mjs', '--sim',
            '--machineType', machine, '--sweep-config-file', str(config),
            '--sweepPoints', '10', '--completed-sweeps', '3',
            '--force-low', '0.0396857387', '--force-mid', '0.7937147733',
            '--force-max', '11.7135557595', '--sensor-collection-force', '3.9685738663',
            '--compliance-probe', '2,3,1', '--compliance-probe-placement', 'sweep-end',
            '--probe-estimated-anchors', json.dumps(bootstrap_fit['anchors'].tolist()),
            '--no-trace', '--output-file', str(args.dataset), *collector,
        ]
        collector_log = service.directory / 'collector.log'
        with collector_log.open('w') as log:
            subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                           check=True, timeout=225)

    data = json.loads(args.dataset.read_text())
    points, accepted = verify_extra_sensor_dataset(data)
    assert points == 20
    assert accepted >= 10
    sweep, = data['sweeps']
    probes = sweep['metadata'].get('compliance_probes', [])
    assert probes, collector_log.read_text()
    assert all(probe['sensor_anchor'] == 1 for probe in probes)
    for probe in probes:
        base, first, continued, restored = [level['force_n'] for level in probe['levels']]
        assert base < first < continued
        assert restored == pytest.approx(base)

    fit, quality = assess_rough_geometry(data)
    assert quality['converged'] and quality['rms_mm'] < 0.15, quality
    assert not quality['ready'], quality
    observed, = dataset_sweep_configs(data)
    planned = next_rough_sweep(data, fit)
    assert planned.normalized_key(tol_mm=1.) != observed.normalized_key(tol_mm=1.)
