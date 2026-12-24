import pytest

import autocal.autocal as ac
from autocal._autocal_common import (
    _suggested_collect_command,
    build_semi_auto_parser,
)
from autocal.active_learning import SweepConfig


def _parse_args(*extra_args):
    parser = build_semi_auto_parser()
    args = parser.parse_args(["--dataset", "dummy.json", "--machine-type", "slideprinter", *extra_args])
    return parser, args


def test_planned_collection_cannot_be_redirected_by_forwarded_aliases(tmp_path):
    cfg = SweepConfig((0,), (12.0,), 1, 2)
    command = _suggested_collect_command(
        tmp_path / "planned.txt", cfg, machine_type="slideprinter",
        output_file=tmp_path / "new.json",
        completed_sweeps=3,
        extra_args=["--out", "training.json", "--output=training.json",
                    "--machine-type", "hp4", "--sweepFile=wrong.txt",
                    "--fixedTargets", "90", "--hp-sim-reset", "--completed-sweeps", "90",
                    "--server", "http://example.invalid", "--force-mode", "constant"],
    )
    assert command == [
        "node", "autocal/control/cli/collect_sweep_data.mjs",
        "--machineType", "slideprinter", "--sweep-config-file", str(tmp_path / "planned.txt"),
        "--fixed-targets", "12.0", "--output-file", str(tmp_path / "new.json"),
        "--completed-sweeps", "3",
        "--server", "http://example.invalid", "--force-mode", "constant",
    ]


def test_autocal_main_normalizes_hangprinter_alias(monkeypatch, tmp_path):
    captured = {}

    def fake_full_auto_loop(**kwargs):
        captured["machine_type"] = kwargs["machine_type"]
        captured["verbose"] = kwargs["verbose"]
        return 0

    monkeypatch.setattr(ac, "full_auto_loop", fake_full_auto_loop)

    rc = ac.main(
        [
            "--machine-type",
            "hp3",
            "--verbose",
            "--dataset",
            str(tmp_path / "dummy.json"),
        ]
    )

    assert rc == 0
    assert captured["machine_type"] == "hangprinter_3"
    assert captured["verbose"] is True


@pytest.mark.parametrize("flag, value", [("--speedup", "40"), ("--physics-substeps", "4"),
                                         ("--servo-speedup", "perfect"), ("--servo-speedup", "31.6")])
def test_autocal_main_forwards_top_level_simulation_settings_to_collector_args(monkeypatch, tmp_path, flag, value):
    captured = {}

    def fake_full_auto_loop(**kwargs):
        captured["collector_args"] = kwargs["collector_args"]
        return 0

    monkeypatch.setattr(ac, "full_auto_loop", fake_full_auto_loop)

    rc = ac.main(
        [
            "--machine-type",
            "slideprinter",
            "--dataset",
            str(tmp_path / "dummy.json"),
            flag,
            value,
        ]
    )

    assert rc == 0
    assert captured["collector_args"] == [flag, value]


def test_autocal_main_keeps_explicit_collector_speedup_untouched(monkeypatch, tmp_path):
    captured = {}

    def fake_full_auto_loop(**kwargs):
        captured["collector_args"] = kwargs["collector_args"]
        return 0

    monkeypatch.setattr(ac, "full_auto_loop", fake_full_auto_loop)

    rc = ac.main(
        [
            "--machine-type",
            "slideprinter",
            "--dataset",
            str(tmp_path / "dummy.json"),
            "--collector-args",
            "--speedup",
            "40",
        ]
    )

    assert rc == 0
    assert captured["collector_args"] == ["--speedup", "40"]


@pytest.mark.parametrize("value", ["fast", "0.5", "inf", ""])
def test_servo_speedup_option_rejects_impossible_servos(value):
    with pytest.raises(SystemExit):
        _parse_args("--servo-speedup", value)


def test_servo_speedup_defaults_to_the_collectors_choice():
    # The collector then sends the collection default, the scenes' ODrive drives.
    _, defaults = _parse_args()
    assert defaults.servo_speedup is None
    assert _parse_args("--servo-speedup", "ODrive")[1].servo_speedup == "odrive"


def test_open_loop_motors_option():
    _, args = _parse_args("--open-loop-motors")
    assert args.open_loop_motors is True
    _, defaults = _parse_args()
    assert defaults.open_loop_motors is False


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf"])
def test_planning_ridge_requires_a_finite_positive_value(value):
    with pytest.raises(SystemExit):
        _parse_args("--regularization", value)


@pytest.mark.parametrize("args, expected", [
    ([], 1.0),
    (["--precision", "low"], 5.0),
    (["--precision", "medium"], 1.0),
    (["--precision", "high"], 0.5),
    (["--precision", "2.5"], 2.5),
])
def test_stable_step_reaches_the_loop(monkeypatch, tmp_path, args, expected):
    captured = {}
    monkeypatch.setattr(ac, "full_auto_loop", lambda **kwargs: captured.update(kwargs) or 0)
    assert ac.main(["--machine-type", "hp3", "--dataset", str(tmp_path / "d.json"), *args]) == 0
    assert captured["stable_step_mm"] == expected


@pytest.mark.parametrize("args", [
    ["--thoroughness", "low"],
    ["--precision", "nan"],
    ["--precision", "inf"],
    ["--precision", "bogus"],
    ["--precision", "0"],
    ["--precision", "-1"],
    ["--precision", "low", "--stable-step-mm", "0.5"],
])
def test_stable_step_must_be_a_finite_positive_distance(tmp_path, args):
    with pytest.raises(SystemExit):
        ac.main(["--machine-type", "hp3", "--dataset", str(tmp_path / "d.json"), *args])


def test_log_entries_put_wall_and_sim_time_before_the_message():
    line = ac._format_log_entry("; full-auto: stopping", wall_s=1.5, sim_s=None)
    assert line == "     1.50s           -  | ; full-auto: stopping"
    assert ac._format_log_entry("x", wall_s=12.0, sim_s=3.25).startswith("    12.00s       3.25s  | x")


def test_redirected_output_is_logged_one_complete_line_at_a_time():
    lines = []
    sink = ac._LineSink(lines.append)
    sink.write("a\nb")
    sink.write("c\n")
    sink.write("tail")
    assert lines == ["a", "bc"]
    sink.close()
    assert lines == ["a", "bc", "tail"]


def test_no_collect_refuses_a_missing_dataset_without_collecting(tmp_path, monkeypatch, capsys):
    def collection_started(*args, **kwargs):
        raise AssertionError("collection started")

    monkeypatch.setattr(ac.subprocess, "Popen", collection_started)
    monkeypatch.setattr(ac.subprocess, "run", collection_started)
    dataset = tmp_path / "new" / "data.json"
    with pytest.raises(SystemExit) as refused:
        ac.main(["--machine-type", "hangprinter_5", "--dataset", str(dataset), "--no-collect"])
    assert refused.value.code == 2
    assert "--no-collect needs an existing dataset" in capsys.readouterr().err
    assert not dataset.parent.exists()


def test_collector_prompt_without_newline_is_yielded_while_waiting():
    import subprocess
    import sys

    child = subprocess.Popen(
        [sys.executable, "-c",
         "import sys, time; sys.stdout.write('Enter to send'); sys.stdout.flush(); "
         "time.sleep(2); print('done')"],
        stdout=subprocess.PIPE,
    )
    try:
        lines = ac._collector_output_lines(child.stdout)
        assert next(lines) == "Enter to send"
        assert child.poll() is None  # the prompt arrived while the collector was still waiting
        assert list(lines) == ["done"]
    finally:
        child.wait()


def test_collector_output_reader_works_for_high_descriptor_numbers():
    import os
    import subprocess
    import sys

    child = subprocess.Popen(
        [sys.executable, "-c", "print('first'); print('second')"], stdout=subprocess.PIPE,
    )
    high_fd = 2000  # select.select() rejects descriptors of 1024 and above on Linux
    os.dup2(child.stdout.fileno(), high_fd)

    class HighDescriptor:
        def fileno(self):
            return high_fd

    try:
        assert list(ac._collector_output_lines(HighDescriptor())) == ["first", "second"]
    finally:
        os.close(high_fd)
        child.wait()
        child.stdout.close()
