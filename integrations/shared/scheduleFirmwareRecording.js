// Runs a firmware recording through the production player outside a worker
// (native replays and benchmarks), using the shared scheduled-command contract.
import { isKlipperFormat, isRrfFormat } from './fileFormatUtils.js';
import { commandSteps, scheduledCommandFromMessage, scheduledPrefix } from './scheduledCommands.js';

// Keeps at most `maxSteps` physics steps of the schedule.
export async function scheduleFirmwareRecording(stream, format, { dt, driverToAxis, maxSteps = Infinity } = {}) {
  const commands = [];
  let steps = 0;
  globalThis.self ??= { addEventListener() {} };
  const previousPostMessage = globalThis.postMessage;
  globalThis.postMessage = (message) => {
    if (message?.type === 'error') throw new Error(message.message);
    const command = scheduledCommandFromMessage(message);
    if (!command || steps >= maxSteps) return;
    const [kept] = scheduledPrefix([command], maxSteps - steps);
    commands.push(kept);
    steps += commandSteps(kept);
  };
  try {
    let player;
    if (isRrfFormat(format)) {
      const { RrfCanPlayer } = await import('../rrf/rrfCanPlayer.js');
      player = new RrfCanPlayer();
    } else if (isKlipperFormat(format)) {
      const { KlipperMcuCommandPlayer } = await import('../klipper/klipperMcuCommandPlayer.js');
      player = new KlipperMcuCommandPlayer();
    } else {
      throw new Error(`Unsupported command format: ${format}`);
    }
    player.setDt(dt);
    player.setAsapMode(true);
    if (driverToAxis) player.setDriverToAxis?.(driverToAxis);
    await player.run(stream, format);
  } finally {
    globalThis.postMessage = previousPostMessage;
  }
  return commands;
}
