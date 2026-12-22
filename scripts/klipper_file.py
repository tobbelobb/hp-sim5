"""Run Klippy in batch mode, recording gaps too large for queue_step."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'klipper/klippy'))
import klippy  # noqa: E402
from extras.motion_queuing import PrinterMotionQueuing  # noqa: E402


def main():
    timing_path = Path(sys.argv.pop(1))
    initialize = PrinterMotionQueuing.__init__
    progress = {}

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
        klippy.main()


if __name__ == '__main__':
    main()
