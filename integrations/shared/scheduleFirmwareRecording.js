// Runs a firmware recording through the production player outside a worker (native
// replays, benchmarks and reference validation). The player writes to its own sink,
// so concurrent decodes cannot interfere.
import { isKlipperFormat, isRrfFormat } from './fileFormatUtils.js';
import { commandSteps, scheduledPrefix } from './scheduledCommands.js';

// Plays the recording ASAP into `sink` ({ command(entry), idle(steps) }, see playbackPacer.js).
export async function playFirmwareRecording(stream, format, sink, {
  dt, driverToAxis, driverDirections, preserveTiming = false,
} = {}) {
  let player;
  if (isRrfFormat(format)) {
    const { RrfCanPlayer } = await import('../rrf/rrfCanPlayer.js');
    player = new RrfCanPlayer({ sink });
  } else if (isKlipperFormat(format)) {
    const { KlipperMcuCommandPlayer } = await import('../klipper/klipperMcuCommandPlayer.js');
    player = new KlipperMcuCommandPlayer({ sink });
  } else {
    throw new Error(`Unsupported command format: ${format}`);
  }
  player.setDt(dt);
  player.pacer.setAsapMode(true);
  if (driverToAxis) player.setDriverToAxis?.(driverToAxis);
  // RRF captures carry logical steps; reversed drivers (M569 S0) turn the other way.
  if (driverDirections) player.setDriverDirections?.(driverDirections);
  await player.run(stream, format, { preserveTiming });
}

// The recording's schedule (see scheduledCommands.js), keeping at most `maxSteps` physics steps.
export async function scheduleFirmwareRecording(stream, format, { maxSteps = Infinity, ...options } = {}) {
  const commands = [];
  let steps = 0;
  const keep = (command) => {
    if (steps >= maxSteps) return;
    const [kept] = scheduledPrefix([command], maxSteps - steps);
    commands.push(kept);
    steps += commandSteps(kept);
  };
  await playFirmwareRecording(stream, format, {
    command: keep,
    idle: (count) => keep({ type: 'Idle', steps: count }),
  }, options);
  return commands;
}
