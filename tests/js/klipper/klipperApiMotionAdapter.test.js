describe('KlipperApiMotionAdapter', () => {
  let KlipperApiMotionAdapter;

  const STEP_ANGLE_RAD = (2 * Math.PI) / (200 * 16);

  beforeEach(async () => {
    jest.resetModules();
    ({ KlipperApiMotionAdapter } = await import('../../../integrations/klipper/klipperApiMotionAdapter.js'));
  });

  test('converts dump_stepper batches into the same bucketed Move sequence as raw uploads', () => {
    const adapter = new KlipperApiMotionAdapter({
      now: () => 1000,
    });

    adapter.updateClock({ clock_hz: 50_000_000, mcu_clock: 250000 }, 1000);
    adapter.consumeStepperBatch({
      name: 'stepper_a',
      first_clock: 0,
      start_mcu_position: 0,
      data: [[60000, 2, 0]],
    });

    const commands = adapter.drainReadyCommands();
    const moves = commands.filter((command) => command?.type === 'Move');

    expect(moves).toHaveLength(2);
    expect(moves[0].A / STEP_ANGLE_RAD).toBeCloseTo(5 / 3, 6);
    expect(moves[1].A / STEP_ANGLE_RAD).toBeCloseTo(2, 6);
  });

  test('seeds batch motion from the MCU start position without a reference jump', () => {
    const adapter = new KlipperApiMotionAdapter({
      now: () => 1000,
    });

    adapter.updateClock({ clock_hz: 50_000_000, mcu_clock: 250000 }, 1000);
    adapter.consumeStepperBatch({
      name: 'stepper_a',
      first_clock: 0,
      start_mcu_position: 2,
      data: [[60000, 2, 0]],
    });

    const commands = adapter.drainReadyCommands();

    const moves = commands.filter((command) => command?.type === 'Move');
    expect(commands.filter((command) => command?.type === 'Add to reference')).toHaveLength(0);
    expect(moves).toHaveLength(2);
    expect(moves[0].A / STEP_ANGLE_RAD).toBeCloseTo(2 + (5 / 3), 6);
    expect(moves[1].A / STEP_ANGLE_RAD).toBeCloseTo(4, 6);
  });

  test('combines simultaneous dump_stepper batches into shared Move payloads', () => {
    const adapter = new KlipperApiMotionAdapter({
      now: () => 1000,
    });

    adapter.updateClock({ clock_hz: 50_000_000, mcu_clock: 250000 }, 1000);
    adapter.consumeStepperBatch({
      name: 'stepper_a',
      first_clock: 0,
      start_mcu_position: 0,
      data: [[60000, 2, 0]],
    });
    adapter.consumeStepperBatch({
      name: 'stepper_b',
      first_clock: 0,
      start_mcu_position: 0,
      data: [[60000, 2, 0]],
    });

    const commands = adapter.drainReadyCommands();
    const moves = commands.filter((command) => command?.type === 'Move');

    expect(moves).toHaveLength(2);
    expect(moves[0].A / STEP_ANGLE_RAD).toBeCloseTo(5 / 3, 6);
    expect(moves[0].B / STEP_ANGLE_RAD).toBeCloseTo(5 / 3, 6);
    expect(moves[1].A / STEP_ANGLE_RAD).toBeCloseTo(2, 6);
    expect(moves[1].B / STEP_ANGLE_RAD).toBeCloseTo(2, 6);
  });

  test('does not inject add-to-reference corrections at later dump_stepper batch boundaries', () => {
    const adapter = new KlipperApiMotionAdapter({
      now: () => 1000,
    });

    adapter.updateClock({ clock_hz: 50_000_000, mcu_clock: 10_000_000 }, 1000);
    adapter.consumeStepperBatch({
      name: 'stepper_a',
      first_clock: 0,
      start_mcu_position: 0,
      data: [[60_000, 2, 0]],
    });
    adapter.consumeStepperBatch({
      name: 'stepper_a',
      first_clock: 120_000,
      start_mcu_position: 2,
      data: [[60_000, 2, 0]],
    });

    const commands = adapter.drainReadyCommands({ force: true });

    expect(commands.filter((command) => command?.type === 'Add to reference')).toHaveLength(0);
    const moves = commands.filter((command) => command?.type === 'Move');
    expect(moves.at(-1).A / STEP_ANGLE_RAD).toBeCloseTo(4, 6);
  });

  test('anchors 5-8 (stepper_e..stepper_h) drive spools I J L O and never the extruder', async () => {
    const { mapStepperNameToAxis } = await import('../../../integrations/klipper/klipperMotionCore.js');
    expect(['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'].map((l) => mapStepperNameToAxis(`stepper_${l}`)))
      .toEqual(['A', 'B', 'C', 'D', 'I', 'J', 'L', 'O']);
    expect(mapStepperNameToAxis('extruder')).toBe('E');
    expect(mapStepperNameToAxis('stepper_i')).toBeNull();

    const adapter = new KlipperApiMotionAdapter({ now: () => 1000 });
    adapter.updateClock({ clock_hz: 50_000_000, mcu_clock: 250000 }, 1000);
    ['e', 'f', 'g', 'h'].forEach((letter, i) => {
      adapter.consumeStepperBatch({
        name: `stepper_${letter}`,
        first_clock: 0,
        start_mcu_position: 0,
        data: [[60000, -(i + 1), 0]],
      });
    });
    const moves = adapter.drainReadyCommands({ force: true }).filter((command) => command?.type === 'Move');
    const last = Object.assign({}, ...moves);
    expect(last.E ?? 0).toBe(0);
    expect(last.I / STEP_ANGLE_RAD).toBeCloseTo(-1, 6);
    expect(last.J / STEP_ANGLE_RAD).toBeCloseTo(-2, 6);
    expect(last.L / STEP_ANGLE_RAD).toBeCloseTo(-3, 6);
    expect(last.O / STEP_ANGLE_RAD).toBeCloseTo(-4, 6);
  });
});
