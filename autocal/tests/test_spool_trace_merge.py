"""Collector trace snapshots through the dataset merge (spool_trace.mjs -> _merge_sweep_datasets).

One collector session saves its trace four times: before any simulator snapshot, after a
delayed and incomplete observation, after a complete one, and after a scene-generation change. Each later
save extends the earlier ones, so the merge keeps the latest; counterexamples rewrite history.
"""
import copy
import json
import shutil
import subprocess
from pathlib import Path

import pytest

from autocal._autocal_common import _merge_sweep_datasets
from autocal.spool_trace_readings import check_archive_readings_extend
from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

ROOT = Path(__file__).resolve().parents[2]

COLLECTOR = """
import { createSpoolTrace } from %s;
const snapshot = (generation, step, motors) => ({
  version: 1, source: 'simulator', clock: 'native.fixedStep', generation, step, time_ms: step * 2,
  encoder_channels: [{ driver: '40.0', axis: 'A' }, { driver: '41.0', axis: 'B' }],
  motors: motors.map(([axis, entity, tensions]) => ({ axis, entity, strands: tensions.map((tension_n, i) => (
    { path: 10 * entity + i, segment: 100 * entity + i, proximal: true, distal: false, tension_n })) })),
});
const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'simulation', replyStamped: true });
const saves = [];
const save = () => saves.push(JSON.parse(JSON.stringify({ ...trace, force_readings: forceReadings })));
record('M569.3 P40.0:41.0', '[0.00, 0.00]', 0);
record('M569.3 P40.0:41.0', '[-10.00, 0.00]', 10);
save();
// Delayed first observation: B's motor is absent and one A strand has no tension yet.
record('M569.3 P40.0:41.0', '[-20.00, -5.00]', 20, snapshot(1, 10, [['A', 1, [19, null]]]));
save();
record('M569.3 P40.0:41.0', '[-30.00, -10.00]', 30, snapshot(1, 15, [['A', 1, [19, 21]], ['B', 2, [8]]]));
save();
// The scene was rebuilt: a new generation starts a new stream.
record('M569.3 P40.0:41.0', '[-40.00, -15.00]', 40, snapshot(2, 4, [['A', 1, [23, 25]], ['B', 2, [9]]]));
save();
console.log(JSON.stringify(saves));
"""


@pytest.fixture(scope="module")
def saves():
    if not shutil.which("node"):
        pytest.skip("node is required for the collector trace")
    module = json.dumps((ROOT / "autocal/control/primitives/spool_trace.mjs").as_uri())
    out = subprocess.run(["node", "--input-type=module", "-e", COLLECTOR % module],
                         cwd=ROOT, capture_output=True, text=True, check=True)
    return json.loads(out.stdout)


def _dataset(trace):
    segment = {**copy.deepcopy(trace), "mm_per_degree": [1.0, 1.0]}
    return {"machine_type": "hangprinter_3", "num_anchors": 2, "dimensions": 3,
            "config": {"mm_per_degree": [1.0, 1.0],
                       "m666_before_data_collection": {"S": 1000.0, "U": [1, 1], "N": [2, 1], "R": [50, 50], "V": 1}},
            "sweeps": [{"data_points": [{"spool_trace_session": trace["session_id"],
                                         "spool_trace_reads": trace["read_count"]}]}],
            "spool_trace": [segment]}


def _merge(*traces):
    merged = _dataset(traces[0])
    for trace in traces[1:]:
        merged = _merge_sweep_datasets(merged, _dataset(trace), check_archive_readings=check_archive_readings_extend)
    return merged


def test_collector_snapshots_merge_append_only_and_replay(saves):
    *_, last = saves
    assert [len(save["force_readings"]) for save in saves] == [0, 1, 1, 2]
    # A's membership is known before its tensions are; B's location becomes known one save later.
    assert saves[1]["force_readings"][0]["locations"][0] and saves[1]["force_readings"][0]["locations"][1] is None
    assert saves[2]["force_readings"][0]["locations"][1]
    for order in (saves, saves[::-1], (saves[1], saves[0], saves[3], saves[2])):
        assert _merge(*order)["spool_trace"] == [{**last, "mm_per_degree": [1.0, 1.0]}]
    summary = dataset_spool_force_summary(_merge(*saves))
    assert [(r["cells"], r["timing"]) for r in summary["readings"]] == [(2, "aligned"), (2, "aligned")]
    # Row 2 had an incomplete A strand set and no B motor; row 3 reads A at the 20 N mean.
    assert last["force_readings"][0]["values_n"] == [[None, None, None, 20, None], [None, None, None, 8, None]]
    assert last["force_readings"][1]["values_n"] == [[None] * 4 + [24], [None] * 4 + [9]]


def _edit(trace, change):
    edited = copy.deepcopy(trace)
    change(edited)
    return edited


@pytest.mark.parametrize("change, message", [
    (lambda t: t["force_readings"][0]["values_n"][0].__setitem__(3, 21), r"force_readings\[0\] values_n diverges"),
    (lambda t: t["force_readings"][0]["strand_values_n"][0].__setitem__(3, [18, 22]),
     r"force_readings\[0\] strand_values_n diverges"),
    (lambda t: t["force_readings"][1]["values_n"][0].__setitem__(3, 24),
     r"force_readings\[1\] appears with values_n in rows"),
    (lambda t: t["force_readings"][0]["locations"][0]["strands"].reverse(), "location on axis 0 differs"),
    (lambda t: t["force_readings"].pop(0), "metadata differs"),
    (lambda t: t["force_readings"].clear(), "force_readings disappear"),
], ids=["rewritten-value", "rewritten-strand", "backdated-generation", "relocated", "reordered", "disappearing"])
def test_merge_rejects_a_later_snapshot_that_rewrites_history(saves, change, message):
    with pytest.raises(ValueError, match=message):
        _merge(saves[2], _edit(saves[3], change))
