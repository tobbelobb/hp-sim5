import pytest

from autocal.firmware_apply import apply_calibration


@pytest.mark.parametrize("failure", ["write", "readback", "save"])
def test_failed_configuration_restores_live_mode_and_retains_history_uncertainty(failure):
    anchors = "A0:1:2"
    storage = "V0 F0"
    uncertainty = False
    writes = []
    candidate = "M666 V1 F1"
    report = {}

    def send(command):
        nonlocal anchors, storage, uncertainty
        if command == "M669":
            return f"M669 {anchors}"
        if command == "M666":
            return "M666 Q0 K0 S20000 " + (
                "V0 F1" if storage == "V1 F1" and failure == "readback" else storage
            )
        writes.append(command)
        if command.startswith("M669 "):
            anchors = command.split(maxsplit=1)[1]
        elif command.startswith("M666 "):
            assert " D" not in command
            storage = command.split(maxsplit=1)[1]
            uncertainty = True
            if command == candidate and failure == "write":
                raise OSError("the write reply was lost")
        elif command == "M500":
            assert failure == "save"
            return "Error: cannot save the override"
        return ""

    with pytest.raises((OSError, RuntimeError)):
        apply_calibration(send, ["M669 A5:6:7", candidate], report)
    assert anchors == "A0:1:2"
    assert storage == "V0 F0"
    assert uncertainty
    assert report["configuration_restored"]
    assert not report["saved_parameters_permanent"]
    assert not report.get("applied_parameters")
    assert ("M500" in writes) == (failure == "save")


def test_headless_save_records_missing_m501_silently(capsys):
    from autocal.headless_sim import HeadlessSimulation

    service = HeadlessSimulation.__new__(HeadlessSimulation)
    service.manifest = {}
    replies = {"M669": "M669 A0:1:2", "M666": "M666 S16000", "M500": "No M501 command was executed in config.g"}
    service.request = lambda kind, line: {"result": {"reply": replies.get(line, "")}}
    service.apply_parameters(["M669 A0:1:2"])
    assert service.manifest["saved_parameters_permanent"]
    assert service.manifest["m501_missing"]
    assert "M501" not in capsys.readouterr().out
