"""From repo root: .venv/bin/python path/to/analyze.py"""
import gzip
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = next(parent for parent in HERE.parents if (parent / "autocal/pose_fit.py").exists())
sys.path.insert(0, str(ROOT))
from autocal.pose_fit import trace_spool_tensions, sheave_loss_counts

REF = ROOT / "autocal/data/references/benchmark_923c2baa_hangprinter_5_pulley_reduced.json"
ref = json.loads(REF.read_text())
config = ref["config"]
anchors = np.array([config["m669"][axis] for axis in "ABCDI"])
scale = np.array(config["mm_per_degree"])
counts = sheave_loss_counts(ref)
weight = 9.81 * config["m666_before_data_collection"]["W"]


def predict(points, delta):
    """Inputs contain only observed angles, force commands, roles, and approach."""
    previous = None
    outputs = []
    for c, p in points:
        current = np.array(p["angles"]) * scale
        identity = (p["session"], c["driveAnchor"], c["sensorAnchor"])
        if identity != previous:
            prior = None
            prior_distal = None
            memory = np.zeros(5)
        approach = p["approach"]
        before = np.array(approach) * scale if approach is not None else prior
        motion = np.zeros(5) if before is None else current - before
        sign = np.where(abs(motion) > 0.5, -np.sign(motion), 0)
        cmd = np.full(5, np.nan)
        cmd[c["sensorAnchor"]] = p["force"]
        for a, force in p["extras"]:
            cmd[a] = force
        def balance(length, force):
            return trace_spool_tensions(length[None], force[None], anchors, None, weight)[0]
        baseline = balance(current, cmd)
        distal = balance(current, np.maximum(0, cmd - delta * counts * sign))
        signed = sign.copy()
        if before is not None:
            # At the approach pose the previous contact state is unknown.
            # Compare ideal equilibrium loads at both ends at the recorded force setting.
            load_change = baseline - balance(before, cmd)
            for axis in c["fixedAnchors"]:
                if sign[axis] == 0:
                    signed[axis] = -np.sign(load_change[axis]) if abs(load_change[axis]) > 0.1 else 0
        held_gap = delta * counts * sign
        if prior_distal is not None:
            for axis in c["fixedAnchors"]:
                # An immobile drum initially holds its proximal load as distal load changes.
                bound = delta * counts[axis]
                held_gap[axis] = np.clip(memory[axis] + prior_distal[axis] - distal[axis],
                                         -bound, bound)
        memory = held_gap.copy()
        prior_distal = distal.copy()
        predictions = {}
        for name, state in [('identity', np.zeros(5)), ('motion', sign), ('held_load', signed)]:
            gap = delta * counts * state
            spool = baseline if name == 'identity' else np.where(
                np.isfinite(cmd), cmd, np.maximum(0, distal + gap))
            predictions[name] = (gap, spool)
        predictions['held_memory'] = (held_gap, np.where(np.isfinite(cmd), cmd,
                                                    np.maximum(0, distal + held_gap)))
        outputs.append(predictions)
        prior, previous = current, identity
    return outputs


def evaluate(rows, predictions):
    groups = {}
    for row, preds in zip(rows, predictions):
        c = row['config']
        for axis, motor in enumerate(row['point']['force_observation']['motors']):
            assert motor['axis'] == "ABCDI"[axis]
            strands = motor['strands']
            platform = sum(s['tension_n'] for s in strands if s['distal'])
            proximal = config['m666_before_data_collection']['U'][axis] * sum(
                s['tension_n'] for s in strands if s['proximal'])
            group = motor['axis'] if axis in c['fixedAnchors'] else (
                'drive' if axis == c['driveAnchor'] else 'torque')
            for name, (gap, spool) in preds.items():
                key = (c['driveAnchor'], group, name)
                groups.setdefault(key, []).append([abs(gap[axis] - (proximal-platform)),
                                                    abs(spool[axis] - proximal)])
    for key, values in groups.items():
        print(*key, len(values), *np.round(np.mean(values,axis=0),3))


if __name__ == '__main__':
    with gzip.open(HERE / 'evidence/partial.jsonl.gz','rt') as f:
        rows = [json.loads(line) for line in f]
    points = []
    for row in rows:
        p = row['point']
        points.append((row['config'], dict(angles=p['raw_angles_deg'], approach=p.get('approach_angles_deg'),
                     session=p['spool_trace_session'], force=p['sensor_force_n'],
                     extras=[(e['anchor'],e['force_n']) for e in p['extra_sensor_ranges']])))
    for delta in [0.1, 0.2, 0.3]:
        print('delta_N', delta, 'drive_index group model n gap_MAE_N proximal_MAE_N')
        evaluate(rows, predict(points, delta))
