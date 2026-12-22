"""Apply a selected calibration and restore the live settings if it fails."""

import re

from autocal._autocal_common import (
    _M669_CMD_ANCHOR_RE, _M669_REPLY_ANCHOR_RE, _gcode_reply_error,
    _verify_applied_firmware_parameters,
)


def _restore_command(command, reply):
    name = command.split()[0]
    if name == "M669":
        anchors = _M669_REPLY_ANCHOR_RE.findall(reply) or _M669_CMD_ANCHOR_RE.findall(reply)
        old = {axis: ":".join(xyz) for axis, *xyz in anchors}
        axes = [axis for axis, *_ in _M669_CMD_ANCHOR_RE.findall(command)]
        if any(axis not in old for axis in axes):
            raise RuntimeError("Cannot snapshot the current anchors from M669")
        fields = [axis + old[axis] for axis in axes]
    else:
        fields = []
        for field in command.split()[1:]:
            letter = field[0]
            match = re.search(rf"\b{letter}([-+\d.eE:]+)(?=\s|$)", reply)
            if match:
                fields.append(letter + match[1])
            elif name == "M666" and field in ("K0", "V0"):
                # Older firmware lacks these fields and ignores the zero writes.
                continue
            else:
                raise RuntimeError(f"Cannot snapshot {letter} from {name}")
    return " ".join([name, *fields]) if fields else None


def _verify(commands, replies):
    _verify_applied_firmware_parameters(commands, m669_reply=replies.get("M669"),
                                        m666_reply=replies.get("M666"), m666_1_reply=replies.get("M666.1"))


def apply_calibration(send, commands, report, *, extra_readback=(), check_saved=None):
    """Snapshot only settings to be written. Persist after all writes verify.

    Rollback resends configuration values, never a saved spool state or a
    history reset. The firmware retains any uncertainty learned during motion
    or a storage-law change.
    """
    commands = [command for command in commands if command]
    if not commands:
        return

    def checked(command, action):
        reply = send(command).strip()
        if error := _gcode_reply_error(reply):
            raise RuntimeError(f"{action} {command}: {error}")
        return reply

    names = [command.split()[0] for command in commands]
    report.pop("applied_parameters", None)
    report.pop("m501_missing", None)
    report["saved_parameters_permanent"] = False
    before = {name: checked(name, "Firmware rejected") for name in dict.fromkeys(names)}
    restore = [_restore_command(command, before[name]) for name, command in zip(names, commands)]
    attempted = []
    replies = report["apply_parameter_replies"] = {}
    saving = False
    try:
        for index, command in enumerate(commands):
            attempted.append(index)  # A lost reply can follow an accepted write.
            replies[command] = checked(command, "Firmware rejected")
        readbacks = {name: checked(name, "Firmware rejected")
                     for name in dict.fromkeys([*names, *extra_readback])}
        _verify(commands, readbacks)
        saving = True
        report["save_parameters_reply"] = checked("M500", "Firmware failed to persist parameters with")
        if check_saved is not None:
            check_saved()
    except BaseException as error:
        restored = []
        problems = []
        for index in reversed(attempted):
            if command := restore[index]:
                try:
                    checked(command, "Firmware rejected restore")
                    restored.append(command)
                except Exception as exc:
                    problems.append(str(exc))
        if restored:
            try:
                restored_readbacks = {
                    name: checked(name, "Could not read restored")
                    for name in dict.fromkeys(command.split()[0] for command in restored)
                }
                _verify(restored, restored_readbacks)
            except Exception as exc:
                problems.append(str(exc))
        report["configuration_restored"] = not problems
        if problems:
            error.add_note("Configuration rollback could not be verified: " + "; ".join(problems))
        if saving:
            error.add_note("The attempted save could have changed the firmware's persistent override file.")
        raise
    report["applied_parameters"] = commands
    report["firmware_final"] = readbacks
    report["saved_parameters_permanent"] = True
    report["m501_missing"] = "no m501 command was executed in config.g" in report["save_parameters_reply"].lower()
