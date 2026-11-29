// Scheduled physics inputs shared by browser workers, native replays and benchmarks.
// Each entry occupies one physics step, except { type: 'Idle', steps }, which holds
// the preceding targets for that many steps. A Frame applies its ordered commands
// on one step.

// Translates a firmware player's worker message into its scheduled entry.
export function scheduledCommandFromMessage(message) {
  if (message?.action === 'gcode') return message.command ?? null;
  if (message?.action === 'idle') return { type: 'Idle', steps: message.steps };
  return null;
}

export function commandSteps(command) {
  if (command?.type !== 'Idle') return 1;
  const steps = Math.floor(Number(command.steps));
  return Number.isFinite(steps) && steps > 0 ? steps : 0;
}

export function scheduledStepCount(commands) {
  return commands.reduce((sum, command) => sum + commandSteps(command), 0);
}

// The entries for the first `steps` physics steps; an Idle run crossing the cutoff is shortened.
export function scheduledPrefix(commands, steps) {
  const prefix = [];
  let total = 0;
  for (const command of commands) {
    if (total >= steps) break;
    const count = commandSteps(command);
    if (total + count > steps) {
      prefix.push({ type: 'Idle', steps: steps - total });
      break;
    }
    prefix.push(command);
    total += count;
  }
  return prefix;
}
