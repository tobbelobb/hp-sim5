"""Focused regression tests for the Cartesian F1 motion-transport verifier."""
from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

_RUN_EXP_PATH = (
    Path(__file__).resolve().parents[2]
    / "research/output/session-2026-12-01-timeseries-compliance-sysid/run_experiment.py"
)
_SPEC = importlib.util.spec_from_file_location("ts_run_experiment", _RUN_EXP_PATH)
assert _SPEC is not None and _SPEC.loader is not None
run_exp = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(run_exp)


class _FakeSim:
    """Minimal headless sim stub exercising M114 counts, CAN motion frames, and effector positions."""

    def __init__(
        self,
        *,
        num_axes: int = 5,
        m114_missing_on_call: int | None = None,
        drop_steps_on_gcode: str | None = None,
        extra_motor_id: int | None = None,
        position_offset_mm: np.ndarray | None = None,
    ):
        self.num_axes = num_axes
        self.m114_missing_on_call = m114_missing_on_call
        self.drop_steps_on_gcode = drop_steps_on_gcode
        self.extra_motor_id = extra_motor_id
        self.position_offset_mm = (
            np.zeros(3, dtype=float) if position_offset_mm is None else np.asarray(position_offset_mm, dtype=float)
        )
        self.counts = [0] * num_axes
        self.m114_calls = 0
        self.applied = []
        self.pos_mm = np.zeros(3, dtype=float)

    def __enter__(self):
        return self

    def __exit__(self, *_a):
        return False

    def apply_parameters(self, commands):
        self.applied.extend(commands)

    def request(self, op: str, **kwargs):
        if op == "payload":
            return {"ok": True}
        if op == "advance":
            return {"queue_length": 0, "dt_s": 0.002}
        if op == "effector":
            return {"result": [{"position": (self.pos_mm / 1000.0).tolist()}]}
        if op == "gcode":
            line = kwargs["line"]
            if line == "M114":
                self.m114_calls += 1
                if self.m114_missing_on_call is not None and self.m114_calls >= self.m114_missing_on_call:
                    return {"result": {"reply": "ok (no counts)", "motion": []}}
                cnt_str = " ".join(str(c) for c in self.counts)
                return {"result": {"reply": f"X:0 Y:0 Z:0 Count {cnt_str} Machine 0 0 0", "motion": []}}
            if line.startswith("G1 "):
                # Update simulated effector target (plus optional calibration bias)
                import re
                for idx, axis in enumerate(("X", "Y", "Z")):
                    m = re.search(rf"\b{axis}([-\d.]+)", line)
                    if m:
                        self.pos_mm[idx] = float(m.group(1)) + self.position_offset_mm[idx]
                deltas = [10, -20, 0, 15, -5][: self.num_axes]
                self.counts = [c + d for c, d in zip(self.counts, deltas)]
                motion = []
                for idx, d in enumerate(deltas):
                    if d == 0:
                        continue
                    sent = d
                    if self.drop_steps_on_gcode and self.drop_steps_on_gcode in line and idx == 0:
                        sent = d - 8
                    motion.append({"type": "Motion", "motorId": 40 + idx, "steps": sent})
                if self.extra_motor_id is not None:
                    motion.append({"type": "Motion", "motorId": self.extra_motor_id, "steps": 5})
                return {"result": {"reply": "", "motion": motion}}
            return {"result": {"reply": "", "motion": []}}
        raise ValueError(f"Unknown op: {op}")


def test_motion_step_sums_maps_subset_of_motors_by_id():
    """Moving only motor 42 must land on axis index 2, never collapsed onto axis 0."""
    resp = {
        "result": {
            "motion": [
                {"type": "Motion", "motorId": 42, "steps": 35},
                {"type": "Motion", "motorId": 42, "steps": 15},
                {"type": "TorqueMode", "motorId": 40, "torqueNm": 0.1},
            ]
        }
    }
    sums, unknown = run_exp._motion_step_sums(resp, num_axes=5)
    assert unknown == []
    assert sums == [0.0, 0.0, 50.0, 0.0, 0.0]


def test_motion_step_sums_flags_unexpected_motor_ids():
    resp = {"result": {"motion": [{"type": "Motion", "motorId": 99, "steps": 12}]}}
    sums, unknown = run_exp._motion_step_sums(resp, num_axes=4)
    assert unknown == [99]
    assert sums == [0.0, 0.0, 0.0, 0.0]


def test_send_verified_move_fails_on_missing_m114_counts():
    sim_before = _FakeSim(num_axes=5, m114_missing_on_call=1)
    _, _, err = run_exp._send_verified_move(sim_before, "G1 Z1 F3000\nM400", 5, "tension Z1")
    assert err is not None and "Missing or unparseable M114" in err

    sim_after = _FakeSim(num_axes=5, m114_missing_on_call=2)
    _, _, err2 = run_exp._send_verified_move(sim_after, "G1 Z1 F3000\nM400", 5, "tension Z1")
    assert err2 is not None and "Missing or unparseable M114" in err2


def test_build_m666_f1_command_preserves_line_command_parameters():
    cmd = run_exp._build_m666_f1_command(
        17541.8, "M666 R30.5:30.5:30.5:30.5:30.5 Q0.0020 S20000.0 F0"
    )
    assert cmd == "M666 R30.5:30.5:30.5:30.5:30.5 Q0.0020 S17541.800 F1"


def test_evaluate_f1_catches_initial_tension_drop_and_missing_m114(monkeypatch, tmp_path):
    truth = {
        "A": [0.0, -1900.0, -280.0],
        "B": [1900.0, 0.0, -280.0],
        "C": [0.0, 1900.0, -280.0],
        "D": [-1900.0, 0.0, -280.0],
        "I": [0.0, 0.0, 1900.0],
    }
    m669 = "M669 A0:-1900:-280 B1900:0:-280 C0:1900:-280 D-1900:0:-280 I0:0:1900"

    # 1. Dropped motion on initial tension move G1 Z1 must fail verification (never verified=True).
    monkeypatch.setattr(
        run_exp, "HeadlessSimulation",
        lambda *_a, **_kw: _FakeSim(num_axes=5, drop_steps_on_gcode="G1 Z1"),
    )
    res_drop = run_exp._evaluate_f1(
        tmp_path / "f1_drop.json", "hangprinter_5_pulley_reduced", truth, m669, 18000.0,
        "M666 R30.2:30.2:30.2:30.2:30.2 S18000.0", max_attempts=2,
    )
    assert res_drop["motion_transport_verified"] is False
    assert "initial tension Z1" in res_drop["transport_error"]
    assert res_drop["m666_command_applied"] == "M666 R30.2:30.2:30.2:30.2:30.2 S18000.000 F1"

    # 2. Missing M114 counts must fail verification (never silently return motion_transport_verified=True).
    monkeypatch.setattr(
        run_exp, "HeadlessSimulation",
        lambda *_a, **_kw: _FakeSim(num_axes=5, m114_missing_on_call=1),
    )
    res_m114 = run_exp._evaluate_f1(
        tmp_path / "f1_m114.json", "hangprinter_5_pulley_reduced", truth, m669, 18000.0,
        max_attempts=1,
    )
    assert res_m114["motion_transport_verified"] is False
    assert "M114" in res_m114["transport_error"]

    # 3. Intact transport with a large 50 mm positioning bias MUST preserve the failure with verified=True!
    monkeypatch.setattr(
        run_exp, "HeadlessSimulation",
        lambda *_a, **_kw: _FakeSim(num_axes=5, position_offset_mm=np.array([50.0, 0.0, 0.0])),
    )
    res_bad_pos = run_exp._evaluate_f1(
        tmp_path / "f1_bad_pos.json", "hangprinter_5_pulley_reduced", truth, m669, 18000.0,
        max_attempts=2,
    )
    assert res_bad_pos["motion_transport_verified"] is True
    assert res_bad_pos["attempts"] == 1
    assert res_bad_pos["max_transport_step_mismatch"] == 0.0
    assert res_bad_pos["rms_mm"] > 40.0
