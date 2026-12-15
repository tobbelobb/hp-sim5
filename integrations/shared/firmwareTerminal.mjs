import readline from 'node:readline';

export const PROMPT_READY = 'gcode> ';
export const PROMPT_DISCONNECTED = '\x1b[90mdisconnected>\x1b[0m ';
// The terminal handles this locally and waits for a new simulator motion session.
export const RESET_COMMAND = 'HPSIM_RESET';

export function takeOptionValue(argv, index, optionName) {
  const value = argv[index + 1];
  if (!value) throw new Error(`${optionName} requires an argument`);
  return value;
}

export function createSerialQueue(onError = (err) => console.error(`Unexpected terminal error: ${err.message}`)) {
  const items = [];
  let running = false;
  const drain = async () => {
    if (running) return;
    running = true;
    try {
      while (items.length > 0) await items.shift()();
    } finally {
      running = false;
    }
  };
  return (fn) => {
    items.push(fn);
    drain().catch(onError);
  };
}

export function createInteractiveReadline({ onLine, onClose }) {
  const rl = readline.createInterface({
    input: process.stdin,
    output: process.stdout,
    terminal: process.stdin.isTTY,
  });
  rl.on('line', onLine);
  rl.on('close', onClose);
  return rl;
}

export function renderPrompt(rl, nextPrompt, state, { forcePrompt = false, preserveCursor = true } = {}) {
  if (rl.getPrompt() !== nextPrompt) rl.setPrompt(nextPrompt);
  if (forcePrompt || !state.promptEverRendered) {
    state.promptEverRendered = true;
    rl.prompt();
    return;
  }
  rl.prompt(preserveCursor);
}

export function registerTerminalSignals(onShutdown) {
  process.on('SIGINT', () => onShutdown(130));
  process.on('SIGTERM', () => onShutdown(143));
  process.on('SIGHUP', () => onShutdown(129));
}

export function stopDetachedProcess(child) {
  if (!child || typeof child.pid !== 'number' || child.pid <= 0) return false;
  try {
    process.kill(-child.pid, 'SIGTERM');
    return true;
  } catch {
    try {
      child.kill('SIGTERM');
      return true;
    } catch {
      return false;
    }
  }
}
