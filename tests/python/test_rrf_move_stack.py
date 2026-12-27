"""Small GCC graph fixture. The services job checks the real ARM objects."""
import pytest

from hp_kinematics.tools.rrf_move_stack import move_stack, RESERVE


def graph(tmp_path, *, callback=True, usage="40 bytes (static)"):
    raw = "HangprinterKinematics::PlanRawMotorMove"
    mapped = "HangprinterKinematics::PlanMove"
    forward = "HangprinterKinematics::SolveForward"
    force = "HangprinterKinematics::SolveForces"
    evaluate = "hp_forward_evaluate_validated.part.0"
    correct = forward + "()::<lambda>::_FUN"
    local = "WithLocalWorkspace"
    graph = {
        "MoveStart": ["Move::MoveLoop"],
        "Move::MoveLoop": ["DDARing::AddStandardMove", "DDARing::AddHoldJog"],
        "DDARing::AddHoldJog": ["DDARing::InsertBeforeBarrier"],
        "DDARing::InsertBeforeBarrier": ["DDARing::AddStandardMove"],
        "DDARing::AddStandardMove": ["DDA::InitStandardMove"],
        "DDA::InitStandardMove": ["Move::PlanRawMotorMove", "Move::PlanMove"],
        "Move::PlanRawMotorMove": ["__indirect_call"],
        "Move::PlanMove": ["__indirect_call"],
        raw: [forward, force, local, "xTaskGetCurrentTaskHandle"],
        local: [forward],
        forward: [evaluate],
        evaluate: ["__indirect_call"] if callback else [],
        correct: [force],
        mapped: [force],
        force: ["hp_swivel_length"],
        "hp_swivel_length": ["cos"],
    }
    path = tmp_path / "move.ci"
    with path.open("w") as out:
        for name, calls in graph.items():
            frame = {force: usage, local: "4096 bytes (static)"}.get(name, "8 bytes (static)")
            print(f'node: {{ title: "{name}" label: "auto {name}()\\nfile.cpp:1:1\\n{frame}" }}', file=out)
            for child in calls:
                print(f'edge: {{ sourcename: "{name}" targetname: "{child}" }}', file=out)
    return [path]


def test_counts_callback_and_hold_but_excludes_local_fallback_and_sequential_calls(tmp_path):
    files = graph(tmp_path)
    paths = move_stack(files, RESERVE + 136)["paths"]
    assert paths["PlanRawMotorMove"]["bytes"] == 120
    assert paths["PlanMove"]["bytes"] == 96
    assert paths["PlanRawMotorMove while held"]["headroom"] == RESERVE
    with pytest.raises(RuntimeError, match="while held uses 136"):
        move_stack(files, RESERVE + 135)


def test_missing_callback_or_dynamic_frame_needs_review(tmp_path):
    with pytest.raises(RuntimeError, match="callback"):
        move_stack(graph(tmp_path, callback=False), 4096)
    with pytest.raises(RuntimeError, match="Non-static"):
        move_stack(graph(tmp_path, usage="40 bytes (dynamic)"), 4096)
