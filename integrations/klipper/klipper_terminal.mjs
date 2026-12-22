#!/usr/bin/env node
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import readline from 'node:readline';
import { fileURLToPath } from 'node:url';
import { splitTerminalLines } from '../shared/firmwareBridgeUtils.js';
import {
  PROMPT_DISCONNECTED,
  PROMPT_READY,
  RESET_COMMAND,
  createInteractiveReadline,
  createSerialQueue,
  registerTerminalSignals,
  renderPrompt,
} from '../shared/firmwareTerminal.mjs';
import { KlippyApiClient } from './klippyApiClient.js';
import { buildKlippyBridgeWsHint, createKlipperTerminalBridge } from './klipperTerminalBridge.js';
import { parseArgs } from './klipperTerminalArgs.js';
import {
  buildFakeGpioChipSetupCommand,
  configNeedsGpioChipSetup,
  isMissingFakeGpioChipStateMessage,
  shouldDeferFakeGpioSetupPromptUntilInteractiveReadline,
} from './klipperTerminalRecovery.js';
import { KlippyRuntimeState } from './klippyRuntimeState.js';
import {
  DEFAULT_KLIPPY_API_START_SCRIPT,
  DEFAULT_KLIPPY_LOG_PATH,
  DEFAULT_KLIPPY_SOCKET_PATH,
  ensureKlippyApiServer,
  stopKlippyApiServer,
  terminateKlippyApiProcess,
  waitForKlippySocket,
} from './klippy_api_cli_config.mjs';

export { parseArgs } from './klipperTerminalArgs.js';

const CLIENT_INFO = { program: 'klipper_terminal', version: 'step4' };
const DEFAULT_DEBUG_LOG_FILENAME = 'klipper_terminal_debug.log';
const LOST_MCU_STATE_RE = /Lost communication with MCU/i;

function runFakeGpioChipSetup(commandSpec) {
  return new Promise((resolve, reject) => {
    const child = spawn(commandSpec.command, commandSpec.args, { stdio: 'inherit' });
    child.once('error', reject);
    child.once('exit', (code, signal) => {
      if (signal) reject(new Error(`fake gpio chip setup exited on signal ${signal}`));
      else if (code === 0) resolve();
      else reject(new Error(`fake gpio chip setup exited with code ${code}`));
    });
  });
}

function buildStatePrompt({ connected, printerState }) {
  if (!connected) return PROMPT_DISCONNECTED;
  if (printerState === 'ready') return PROMPT_READY;
  const color = printerState === 'shutdown' || printerState === 'error' ? '\x1b[31m' : '\x1b[33m';
  return `${color}${printerState || 'connected'}>\x1b[0m `;
}

function printHelp() {
  console.log(`Usage: node integrations/klipper/klipper_terminal.mjs [options]

Send G-code to a Klippy API socket, subscribe to motion_report stepper batches,
and fan simulator commands out over WebSocket for hp-sim to visualize.

Options:
  --socket <path>          Klippy API socket path (default: ${DEFAULT_KLIPPY_SOCKET_PATH})
  -c, --config <CONFIG>    Klippy config path or RRF config selector for autostart
                           (config_name.g or sys/config_name.g)
  -m, --machineType <TYPE> Machine type for autostart when --config is omitted
                           Supported: hp3, hp4, hp5, slideprinter, skycam, cubecorners
  --buildup, --line-layers Use printer-<machine>-linux-mcu-with-buildup.cfg
  --no-buildup, --no_buildup, no_buildup, --no-line-layers
                           Use printer-<machine>-linux-mcu.cfg
  --log-path <path>        Klippy log path for autostart (default: ${DEFAULT_KLIPPY_LOG_PATH})
  --start-script <path>    Launcher script for autostart
                           (default: ${DEFAULT_KLIPPY_API_START_SCRIPT})
  --ws-port <port>         Port for the hp-sim WebSocket fan-out (default: 8790)
  --no-ws                  Disable WebSocket fan-out entirely
  --cmd <GCODE>            Send G-code and exit
  --quiet, -q              Only print command results
  --debug                  Write API ingress logs to ${DEFAULT_DEBUG_LOG_FILENAME}
  --keep-alive             Do not stop a terminal-managed klippy on exit
  --help, -h               Show this help`);
}

function createTerminalDebugLogger({ enabled = false, logPath = DEFAULT_DEBUG_LOG_FILENAME, cliArgv = [] } = {}) {
  const resolvedPath = path.resolve(process.cwd(), logPath);
  if (enabled) fs.writeFileSync(resolvedPath, '', 'utf8');
  const serializeError = (e) => (e instanceof Error
    ? { name: e.name, message: e.message, code: e.code ?? null, stack: e.stack ?? null, cause: e.cause ? serializeError(e.cause) : null }
    : e);
  const replacer = (_k, v) => (v instanceof Error ? serializeError(v) : (typeof v === 'bigint' ? v.toString() : v));
  const append = (event, payload = {}) => {
    if (enabled) fs.appendFileSync(resolvedPath, `${JSON.stringify({ ts: new Date().toISOString(), event, ...payload }, replacer)}\n`, 'utf8');
  };
  append('debug-session-start', { pid: process.pid, cwd: process.cwd(), cliArgv });
  return { enabled, path: resolvedPath, log: append, close: () => append('debug-session-end') };
}

function buildRuntime(args, { cliArgv = process.argv.slice(2) } = {}) {
  const debugLogger = createTerminalDebugLogger({ enabled: args.debug, cliArgv });
  const client = new KlippyApiClient({ socketPath: args.socketPath });
  const klippyState = new KlippyRuntimeState({ client, clientInfo: CLIENT_INFO, debugLog: debugLogger.log });

  let rl = null;
  const promptState = { promptEverRendered: false };
  let managedKlippyProcess = null;
  let autoStartInFlight = null;
  let shuttingDown = false;
  let primePromise = null;
  let lastReportedPrinterState = null;
  let lastReportedMotionKey = null;
  let fakeGpioPromptInFlight = false;
  let fakeGpioPromptShown = false;
  let pendingFakeGpioPromptSnapshot = null;
  let confirmationPromptInFlight = false;
  let terminalHandoffInFlight = false;
  const deferredRuntimeLines = [];
  const enqueue = createSerialQueue();

  const bridgeContext = createKlipperTerminalBridge({
    client, klippyState, configPath: args.configPath,
    wsPort: args.noWs ? 0 : args.wsPort, quiet: args.quiet,
    debugLog: debugLogger.log, debugTrapq: args.debug,
    onClientChange: () => updatePromptForRuntimeState(),
  });

  const interactivePromptEnabled = () => rl && process.stdin.isTTY && !args.quiet;

  const updatePromptForRuntimeState = ({ forcePrompt = false } = {}) => {
    if (terminalHandoffInFlight || confirmationPromptInFlight || !interactivePromptEnabled()) return;
    renderPrompt(rl, buildStatePrompt(klippyState.getSnapshot()), promptState, { forcePrompt });
  };

  const promptIfInteractive = () => {
    if (!confirmationPromptInFlight && interactivePromptEnabled()) {
      promptState.promptEverRendered = true;
      rl.prompt(true);
    }
  };

  const handleReadlineLine = (line) => enqueue(() => sendGcodeLine(line));
  const handleReadlineClose = () => shutdown(0);
  const attachInteractiveReadline = () => {
    if (!rl) rl = createInteractiveReadline({ onLine: handleReadlineLine, onClose: handleReadlineClose });
  };
  const detachInteractiveReadline = () => {
    if (!rl) return false;
    rl.off('line', handleReadlineLine);
    rl.off('close', handleReadlineClose);
    rl.pause();
    rl.close();
    rl = null;
    return true;
  };

  const askUserConfirmation = async (question) => {
    const target = rl || readline.createInterface({ input: process.stdin, output: process.stdout, terminal: process.stdin.isTTY });
    try {
      return await new Promise((resolve) => target.question(question, resolve));
    } finally {
      if (target !== rl) target.close();
    }
  };

  const primeConnection = async () => {
    const next = (async () => {
      await client.waitForConnection();
      return klippyState.prime();
    })();
    primePromise = next;
    try {
      return await next;
    } finally {
      if (primePromise === next) primePromise = null;
    }
  };
  const waitForPrimedConnection = () => primePromise || primeConnection();

  const terminateStaleKlippyProcess = async ({ reason }) => {
    if (managedKlippyProcess) return false;
    try {
      const terminated = await terminateKlippyApiProcess({ socketPath: args.socketPath });
      if (terminated) {
        debugLogger.log('stale-klippy-terminated', { socketPath: args.socketPath, reason });
        if (!args.quiet) console.log(`Stopped stale klippy.py on ${args.socketPath} before starting the managed stack.`);
      }
      return terminated;
    } catch (error) {
      debugLogger.log('stale-klippy-terminate-error', { socketPath: args.socketPath, reason, error });
      return false;
    }
  };

  const ensureKlippyServerReady = async ({ forceStart = false } = {}) => {
    if (autoStartInFlight) return autoStartInFlight;
    autoStartInFlight = (async () => {
      if (!forceStart) {
        try {
          await waitForKlippySocket(args.socketPath, 750);
          return managedKlippyProcess;
        } catch (_) {
          await terminateStaleKlippyProcess({ reason: 'socket-not-ready' });
        }
      } else {
        await terminateStaleKlippyProcess({ reason: 'forced-restart' });
      }
      if (!managedKlippyProcess) {
        managedKlippyProcess = await ensureKlippyApiServer({
          socketPath: args.socketPath, configPath: args.configPath, logPath: args.logPath,
          startScript: args.startScript, onInfo: args.quiet ? null : (msg) => console.log(msg),
        });
        return managedKlippyProcess;
      }
      await waitForKlippySocket(args.socketPath);
      return managedKlippyProcess;
    })();
    try {
      return await autoStartInFlight;
    } finally {
      autoStartInFlight = null;
    }
  };

  const maybeRecoverLostMcuStartupState = async () => {
    const snapshot = klippyState.getSnapshot();
    const stateMessage = snapshot.printerStateMessage || '';
    if (snapshot.printerState !== 'shutdown' || !LOST_MCU_STATE_RE.test(stateMessage)) return null;
    if (!args.quiet) console.log('Detected stale Klippy shutdown caused by a missing host MCU. Restarting the managed Klippy stack...');
    debugLogger.log('startup-recovery', { socketPath: args.socketPath, printerState: snapshot.printerState, printerStateMessage: stateMessage, managedKlippyProcess: Boolean(managedKlippyProcess) });
    if (managedKlippyProcess) {
      stopKlippyApiServer(managedKlippyProcess);
      managedKlippyProcess = null;
    } else {
      await terminateKlippyApiProcess({ socketPath: args.socketPath }).catch((error) => {
        debugLogger.log('startup-recovery-terminate-error', { socketPath: args.socketPath, error });
      });
    }
    primePromise = lastReportedPrinterState = lastReportedMotionKey = null;
    await ensureKlippyServerReady({ forceStart: true });
    return waitForPrimedConnection();
  };

  const printRuntimeLine = (line, stream = console.log) => {
    if (terminalHandoffInFlight) {
      deferredRuntimeLines.push({ line, stream });
      return;
    }
    stream(line);
    updatePromptForRuntimeState();
  };

  const reportPrinterState = (snapshot) => {
    if (args.quiet) return;
    const { printerState: state, printerStateMessage: msg } = snapshot;
    const key = `${state || ''}\n${msg || ''}`;
    if (!state || lastReportedPrinterState === key) return;
    lastReportedPrinterState = key;
    printRuntimeLine(`Klippy state: ${state}${msg && msg !== state ? `: ${msg}` : ''}`);
  };

  const reportMotionSources = ({ steppers = [], trapq = [] }) => {
    if (args.quiet) return;
    const key = JSON.stringify({ steppers, trapq });
    if (key === lastReportedMotionKey) return;
    lastReportedMotionKey = key;
    const parts = [steppers.length && `steppers=${steppers.join(', ')}`, trapq.length && `trapq=${trapq.join(', ')}`].filter(Boolean);
    if (parts.length > 0) printRuntimeLine(`Motion sources: ${parts.join(' | ')}`);
  };

  const maybeOfferFakeGpioChipSetup = async (snapshot) => {
    if (fakeGpioPromptShown || fakeGpioPromptInFlight || pendingFakeGpioPromptSnapshot || shuttingDown) return;
    if (!isMissingFakeGpioChipStateMessage(snapshot?.printerStateMessage)) return;
    if (!await configNeedsGpioChipSetup(path.resolve(process.cwd(), args.configPath))) return;
    if (shouldDeferFakeGpioSetupPromptUntilInteractiveReadline({ stdinIsTTY: process.stdin.isTTY, hasInteractiveReadline: Boolean(rl), hasCommand: Boolean(args.command) })) {
      pendingFakeGpioPromptSnapshot = snapshot;
      debugLogger.log('fake-gpio-setup-prompt', { phase: 'deferred-until-interactive-readline' });
      return;
    }
    fakeGpioPromptShown = fakeGpioPromptInFlight = true;
    const commandSpec = buildFakeGpioChipSetupCommand(args.configPath);
    try {
      printRuntimeLine('Klipper running on Linux needs a fake gpio chip before this config can start.');
      printRuntimeLine(`It can be created like this: ${commandSpec.command} ${commandSpec.args.join(' ')}`);
      if (!process.stdin.isTTY) {
        printRuntimeLine('Run that command, then use FIRMWARE_RESTART or restart klipper_terminal.');
        return;
      }
      confirmationPromptInFlight = true;
      debugLogger.log('fake-gpio-setup-prompt', { phase: 'question-shown' });
      const answer = await askUserConfirmation('Do you allow me to run that command for you? This command will ask you for sudo privileges. [y/N] ');
      debugLogger.log('fake-gpio-setup-prompt', { phase: 'question-answered', answer: String(answer ?? '') });
      if (!/^(y|yes)$/iu.test(String(answer).trim())) {
        printRuntimeLine('Skipped fake gpio chip setup. Run the command above, then use FIRMWARE_RESTART or restart klipper_terminal.');
        return;
      }
      const hadRl = detachInteractiveReadline();
      terminalHandoffInFlight = true;
      try {
        await runFakeGpioChipSetup(commandSpec);
      } finally {
        terminalHandoffInFlight = false;
        if (hadRl && !shuttingDown) attachInteractiveReadline();
        while (deferredRuntimeLines.length > 0) {
          const { line, stream } = deferredRuntimeLines.shift();
          stream(line);
        }
        updatePromptForRuntimeState({ forcePrompt: true });
      }
      let recovered = false;
      if (managedKlippyProcess) {
        try {
          printRuntimeLine('Restarting the terminal-managed Klippy process now that the fake gpio chip is available...');
          stopKlippyApiServer(managedKlippyProcess);
          managedKlippyProcess = primePromise = null;
          await new Promise((r) => setTimeout(r, 500));
          await ensureKlippyServerReady({ forceStart: true });
          await waitForPrimedConnection();
          await klippyState.waitForReady(15_000);
          recovered = true;
        } catch (error) {
          console.error(`Failed to restart Klippy after fake gpio chip setup: ${error.message}`);
        }
      }
      printRuntimeLine(recovered
        ? 'Fake gpio chip setup completed and Klippy restarted successfully.'
        : 'Fake gpio chip setup completed. Use FIRMWARE_RESTART or restart klipper_terminal to retry Klippy.');
    } catch (error) {
      console.error(`Failed to create fake gpio chip: ${error.message}`);
    } finally {
      confirmationPromptInFlight = fakeGpioPromptInFlight = false;
      updatePromptForRuntimeState();
    }
  };

  const sendGcodeLine = async (line) => {
    const trimmed = line?.trim?.();
    if (!trimmed) {
      promptIfInteractive();
      return true;
    }
    if (!args.quiet) console.log(`> ${trimmed}`);
    try {
      if (trimmed.toUpperCase() === RESET_COMMAND) {
        await bridgeContext.resetSimulation();
        console.log('hp-sim reset acknowledged; a new motion session started.');
        return true;
      }
      await waitForPrimedConnection();
      await klippyState.waitForReady(15_000);
      const rewritten = bridgeContext.rewriteGcodeLine?.(trimmed) ?? trimmed;
      const timeoutMs = bridgeContext.estimateGcodeScriptTimeoutMs?.(rewritten, client.requestTimeoutMs) ?? client.requestTimeoutMs;
      const result = await bridgeContext.runGcodeCommand(trimmed, async () => {
        const response = await client.request('gcode/script', { script: rewritten }, { timeoutMs, retryOnDisconnect: false });
        debugLogger.log('api-response', { method: 'gcode/script', channel: 'command', gcode: trimmed, result: response });
        return response;
      });
      if (!result?.printedLiveOutput) console.log(result?.reply?.trim?.() || 'ok');
      return true;
    } catch (error) {
      console.error(`Error sending "${trimmed}": ${error.message}`);
      return false;
    } finally {
      promptIfInteractive();
    }
  };

  const shutdown = (exitCode = 0) => {
    if (shuttingDown) return;
    shuttingDown = true;
    debugLogger.close();
    try { bridgeContext.close(); } catch (_) {}
    try { client.close(); } catch (_) {}
    if (managedKlippyProcess && !args.keepAlive) {
      stopKlippyApiServer(managedKlippyProcess);
      managedKlippyProcess = null;
    }
    process.exit(exitCode);
  };

  klippyState.on('gcode-output', ({ response }) => {
    const lines = bridgeContext.handleGcodeOutput(response);
    for (const line of Array.isArray(lines) ? lines : splitTerminalLines(response)) printRuntimeLine(line);
  });
  klippyState.on('printer-state-changed', ({ snapshot }) => {
    updatePromptForRuntimeState();
    reportPrinterState(snapshot);
    maybeOfferFakeGpioChipSetup(snapshot).catch((err) => {
      if (!shuttingDown) console.error(`Failed to offer fake gpio chip setup: ${err.message}`);
    });
  });
  klippyState.on('motion-sources-changed', reportMotionSources);
  client.on('connected', () => {
    updatePromptForRuntimeState();
    primeConnection().catch((err) => {
      if (!shuttingDown) console.error(`Failed to prime Klippy runtime state: ${err.message}`);
    });
  });
  client.on('disconnected', () => updatePromptForRuntimeState());
  client.on('socket-error', (error) => {
    debugLogger.log('socket-error', { error });
    if (!shuttingDown && !args.quiet && error?.code !== 'ENOENT' && error?.code !== 'ECONNREFUSED') {
      console.error(`Klippy socket error: ${error.message}`);
    }
  });

  const main = async () => {
    await ensureKlippyServerReady();
    await client.start();
    let primed = await waitForPrimedConnection();
    const recovered = await maybeRecoverLostMcuStartupState();
    if (recovered) primed = await recovered;

    if (args.command) {
      await bridgeContext.waitForHpSimConnection();
      shutdown((await sendGcodeLine(args.command)) ? 0 : 1);
      return;
    }

    attachInteractiveReadline();
    if (pendingFakeGpioPromptSnapshot && rl && !shuttingDown) {
      const snap = pendingFakeGpioPromptSnapshot;
      pendingFakeGpioPromptSnapshot = null;
      await maybeOfferFakeGpioChipSetup(snap);
    }
    if (process.stdin.isTTY && !args.quiet) updatePromptForRuntimeState({ forcePrompt: true });
    if (!args.quiet) {
      const snapshot = klippyState.getSnapshot();
      console.log(`Connected to Klippy on ${args.socketPath} (${snapshot.printerState || 'unknown'}, ${primed?.objectsList?.objects?.length ?? 0} objects).`);
      if (debugLogger.enabled) console.log(`Debug logging to ${debugLogger.path}`);
      if (bridgeContext.wss) {
        console.log(`WebSocket feed ready on ws://localhost:${args.wsPort}`);
        console.log(`Open hp-sim with ${buildKlippyBridgeWsHint(args.wsPort)} to follow along.`);
      }
      reportPrinterState(snapshot);
      reportMotionSources(snapshot.motionSources);
    }
  };

  return { client, klippyState, main, shutdown };
}

let activeRuntime = null;

export async function main(argv = process.argv.slice(2)) {
  const args = parseArgs(argv);
  if (args.help) {
    printHelp();
    return 0;
  }
  activeRuntime = buildRuntime(args, { cliArgv: argv });
  await activeRuntime.main();
  return 0;
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((error) => {
    console.error(`Failed to start klipper_terminal: ${error.message}`);
    process.exit(1);
  });
}

registerTerminalSignals((code) => (activeRuntime ? activeRuntime.shutdown(code) : process.exit(code)));
