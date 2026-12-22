"""Run Klippy in batch mode, recording gaps too large for queue_step."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'klipper/klippy'))
import gcode  # noqa: E402
import klippy  # noqa: E402
from extras.motion_queuing import PrinterMotionQueuing  # noqa: E402


def main():
    timing_path = Path(sys.argv.pop(1))
    initialize = PrinterMotionQueuing.__init__
    progress = {}
    default_handler = gcode.GCodeDispatch.cmd_default
    warned = set()

    def handle_unregistered(dispatch, command):
        # Klippy routes only unregistered commands here. Let its default
        # handler decide which compatibility commands to silently accept.
        name = command.get_command()
        if name in ('G2', 'G3', 'G02', 'G03'):
            raise command.error(f'Klipper rejected {name}: arc motion is unavailable. '
                                'Turn off arc fitting in your slicer or enable [gcode_arcs].')
        respond = command.respond_info

        def warn_if_unknown(message, *args, **kwargs):
            if message == f'Unknown command:"{name}"' and name not in warned:
                print(f'Warning: Klipper skipped unknown command {name}', file=sys.stderr)
                warned.add(name)
            respond(message, *args, **kwargs)

        command.respond_info = warn_if_unknown
        default_handler(dispatch, command)

    def initialize_capture(queue, *args, **kwargs):
        initialize(queue, *args, **kwargs)
        generate = queue.steppersyncmgr_gen_steps
        previous_clear = 0.

        def generate_and_capture(manager, flush_time, step_time, clear_time):
            # A large jump in print time can expire steps in the very call
            # that creates them. Delay history expiry by one batch.
            nonlocal previous_clear
            result = generate(manager, flush_time, step_time, previous_clear)
            previous_clear = clear_time
            if not result:
                capture(queue)
            return result

        queue.steppersyncmgr_gen_steps = generate_and_capture

    def capture(queue):
        # Read each newly compressed command before Klippy expires its history.
        # Commands can interleave across motors, but retain order within an oid.
        for dump in queue.printer.lookup_object('motion_report').steppers.values():
            oid = dump.mcu_stepper.get_oid()
            clock, index = progress.get(oid, (0, 0))
            steps, _buffers = dump.get_step_queue(clock, (1 << 64) - 1)
            for step in steps:
                if not step.step_count:  # Position marker, no queue_step
                    continue
                index += 1
                gap = step.first_clock - clock
                if gap >= 2**32:
                    if abs(step.step_count) != 1 or gap % 2**32 != step.interval % 2**32:
                        raise ValueError(f'Inconsistent Klipper step history for motor {oid}')
                    timing.write(f'HPWRAP {oid} {index} {gap}\n')
                clock = step.last_clock
            progress[oid] = clock, index

    with timing_path.open('w', encoding='ascii') as timing:
        PrinterMotionQueuing.__init__ = initialize_capture
        gcode.GCodeDispatch.cmd_default = handle_unregistered
        klippy.main()


if __name__ == '__main__':
    main()
