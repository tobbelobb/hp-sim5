#!/usr/bin/env node
import path from 'node:path';
import fs from 'node:fs';
import {
  PROMPT_DISCONNECTED,
  PROMPT_READY,
  RESET_COMMAND,
  createInteractiveReadline,
  createSerialQueue,
  registerTerminalSignals,
  renderPrompt,
  takeOptionValue,
} from '../shared/firmwareTerminal.mjs';
import { createGcodeBridge } from './rrfSimulatorBridge.mjs';
import { parseRrfMotorAxisMapFromConfigText } from './rrfFirmwareModel.js';
import { waitForRrfSimulator } from '../../autocal/control/primitives/encoder_utils.mjs';
import {
  DEFAULT_RRF_HTTP_BRIDGE_START_SCRIPT,
  buildRrfHttpBridgeWsHint,
  ensureRrfHttpBridgeServer,
  isRrfServerUnavailableError,
  stopRrfHttpBridgeServer,
} from './rrf_http_bridge_cli_config.mjs';

function printHelp() {
  console.log(`Usage: node integrations/rrf/rrf_terminal.mjs [options]

Send single-line G-code to an rrf_simulator HTTP server and stream the resulting
motion commands over WebSocket for hp-sim to visualize.

Options:
  --server, --rrf <url>    Base URL of rrf_simulator (default: http://localhost:8080)
  --ws-port <port>         Port for the WebSocket fan-out (0 to disable, default: 8790)
  --no-ws                  Disable WebSocket fan-out entirely
  --cmd <GCODE>            Send one G-code line and exit
  -c, --config <CONFIG>    RRF config file for autostart (config_name.g or sys/config_name.g)
  -m, --machineType <TYPE> Machine type for autostart when --config is omitted
  --buildup, --line-layers Use config_<machine>_w_line_layers.g for autostart
  --no-buildup, --no_buildup, no_buildup, --no-line-layers
                           Use config_<machine>.g for autostart
  --quiet, -q              Only print replies (suppress prompts and extra logs)
  Auto-start launcher      ${DEFAULT_RRF_HTTP_BRIDGE_START_SCRIPT}
  --help, -h               Show this help`);
}

function resolveRrfConfigPath(configValue) {
  if (!configValue) return null;
  const candidates = path.isAbsolute(configValue)
    ? [configValue]
    : [
      path.resolve(process.cwd(), configValue),
      path.resolve(process.cwd(), 'RRF/run/vsd/sys', configValue),
      path.resolve(process.cwd(), 'RRF/run/vsd', configValue),
    ];
  return candidates.find((c) => fs.existsSync(c)) || candidates[0] || null;
}

export function parseArgs(argv) {
  const hasCustomStartScript = Boolean(process.env.RRF_HTTP_BRIDGE_START_SCRIPT);
  let simulatorConfig = null;
  let machineType = 'hp3';
  let lineLayerArg = '--line-layers';
  let hasAutostartOption = false;
  const args = {
    server: process.env.RRF_SERVER_URL || 'http://localhost:8080',
    wsPort: 8790,
    noWs: false,
    command: null,
    startScript: DEFAULT_RRF_HTTP_BRIDGE_START_SCRIPT,
    startScriptArgs: [],
    quiet: false,
    help: false,
  };

  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === '--server' || arg === '--rrf') {
      args.server = takeOptionValue(argv, i++, arg);
      args.serverExplicit = true;
    } else if (arg === '--ws-port') {
      const value = parseInt(takeOptionValue(argv, i++, arg), 10);
      args.wsPort = Number.isFinite(value) && value > 0 ? value : 0;
    } else if (arg === '--cmd') {
      args.command = takeOptionValue(argv, i++, arg);
    } else if (arg === '-c' || arg === '--config' || arg.startsWith('--config=')) {
      simulatorConfig = arg.startsWith('--config=') ? arg.slice('--config='.length) : takeOptionValue(argv, i++, arg);
      hasAutostartOption = true;
    } else if (arg === '-m' || arg === '--machineType' || arg.startsWith('--machineType=')) {
      machineType = arg.startsWith('--machineType=') ? arg.slice('--machineType='.length) : takeOptionValue(argv, i++, arg);
      hasAutostartOption = true;
    } else if (['--buildup', '--line-layers', '--no-buildup', '--no_buildup', 'no_buildup', '--no-line-layers'].includes(arg)) {
      lineLayerArg = arg;
      hasAutostartOption = true;
    } else if (arg === '--no-ws') {
      args.noWs = true;
    } else if (arg === '--quiet' || arg === '-q') {
      args.quiet = true;
    } else if (arg === '--help' || arg === '-h') {
      args.help = true;
    } else {
      throw new Error(`unknown option: ${arg}`);
    }
  }

  if (simulatorConfig) {
    args.startScriptArgs = ['-c', simulatorConfig];
    args.configPath = resolveRrfConfigPath(simulatorConfig);
  } else if (hasAutostartOption || !hasCustomStartScript) {
    const suffix = lineLayerArg === '--buildup' || lineLayerArg === '--line-layers' ? '_w_line_layers' : '';
    args.startScriptArgs = ['-m', machineType, lineLayerArg];
    args.configPath = resolveRrfConfigPath(`config_${machineType}${suffix}.g`);
  }
  return args;
}

let args = null;
let bridgeContext = null;
let promptConnectedState = true;
const promptState = { promptEverRendered: false };
let managedRrfServer = null;
let autoStartInFlight = null;
let shuttingDown = false;
let rl = null;
const enqueue = createSerialQueue((err) => console.error('Unexpected error while processing queue:', err));

const interactivePromptEnabled = () => rl && process.stdin.isTTY && !args.quiet;

function updatePromptForConnectionState(connected, { forcePrompt = false } = {}) {
  promptConnectedState = connected;
  if (!interactivePromptEnabled()) return;
  renderPrompt(rl, connected ? PROMPT_READY : PROMPT_DISCONNECTED, promptState, { forcePrompt });
}

async function ensureRrfServerReady({ forceStart = false } = {}) {
  if (autoStartInFlight) return autoStartInFlight;
  autoStartInFlight = (async () => {
    if (!forceStart) {
      try {
        await waitForRrfSimulator(args.server, 600);
        return managedRrfServer;
      } catch (_) {}
    }
    if (!managedRrfServer) {
      managedRrfServer = await ensureRrfHttpBridgeServer({
        serverUrl: args.server, startScript: args.startScript, startScriptArgs: args.startScriptArgs,
        onInfo: args.quiet ? null : (msg) => console.log(msg),
      });
      return managedRrfServer;
    }
    await waitForRrfSimulator(args.server);
    return managedRrfServer;
  })();
  try {
    return await autoStartInFlight;
  } finally {
    autoStartInFlight = null;
  }
}

async function handleGcodeLine(line) {
  const trimmed = line.trim();
  if (!trimmed) {
    if (interactivePromptEnabled()) {
      promptState.promptEverRendered = true;
      rl.prompt();
    }
    return;
  }
  if (!args.quiet) console.log(`> ${trimmed}`);
  try {
    if (trimmed.toUpperCase() === RESET_COMMAND) {
      await bridgeContext.resetSimulation();
      console.log('hp-sim reset acknowledged; a new motion session started.');
      return;
    }
    let result;
    try {
      result = await bridgeContext.sendGcodeLine(trimmed);
    } catch (err) {
      if (bridgeContext.motionGuard.fault || !isRrfServerUnavailableError(err)) throw err;
      await ensureRrfServerReady({ forceStart: true });
      result = await bridgeContext.sendGcodeLine(trimmed);
    }
    console.log(result.reply.trim());
  } catch (err) {
    console.error(`Error sending "${trimmed}": ${err.message}`);
  } finally {
    if (interactivePromptEnabled()) {
      promptState.promptEverRendered = true;
      rl.prompt();
    }
  }
}

function shutdown(exitCode = 0) {
  if (shuttingDown) return;
  shuttingDown = true;
  try { bridgeContext?.close(); } catch (_) {}
  if (managedRrfServer) {
    stopRrfHttpBridgeServer(managedRrfServer);
    managedRrfServer = null;
  }
  process.exit(exitCode);
}

export async function runCli(argv = process.argv.slice(2)) {
  try {
    args = parseArgs(argv);
  } catch (err) {
    console.error(`rrf_terminal.mjs: ${err.message}`);
    console.error('Try node integrations/rrf/rrf_terminal.mjs --help for usage.');
    return 2;
  }
  if (args.help) {
    printHelp();
    return 0;
  }

  let driverToAxis = null;
  if (args.configPath) {
    try {
      const map = parseRrfMotorAxisMapFromConfigText(fs.readFileSync(args.configPath, 'utf8'));
      if (map.size > 0) driverToAxis = map;
    } catch (err) {
      if (!args.quiet) console.warn(`rrf_terminal.mjs: unable to read RRF motor map from ${args.configPath}: ${err.message}`);
    }
  }

  bridgeContext = createGcodeBridge({
    server: args.server, wsPort: args.noWs ? 0 : args.wsPort, quiet: args.quiet,
    onClientChange: (connected) => updatePromptForConnectionState(connected),
    driverToAxis,
  });
  promptConnectedState = !bridgeContext.wss;

  if (args.command) {
    await ensureRrfServerReady();
    await bridgeContext.waitForHpSimConnection();
    await handleGcodeLine(args.command);
    shutdown(0);
    return 0;
  }

  await ensureRrfServerReady();
  rl = createInteractiveReadline({ onLine: (line) => enqueue(() => handleGcodeLine(line)), onClose: () => shutdown(0) });
  if (process.stdin.isTTY && !args.quiet) updatePromptForConnectionState(promptConnectedState, { forcePrompt: true });
  if (bridgeContext.wss && !args.quiet) {
    console.log(`WebSocket feed ready on ws://localhost:${args.wsPort}`);
    console.log(`Open hp-sim with ${buildRrfHttpBridgeWsHint(args.wsPort)} to follow along.`);
  }
  return 0;
}

if (path.basename(process.argv[1] || '') === 'rrf_terminal.mjs') {
  runCli()
    .then((exitCode) => { if (Number.isInteger(exitCode) && exitCode !== 0) process.exitCode = exitCode; })
    .catch((err) => {
      console.error(`Failed to start rrf_command_prompt: ${err.message}`);
      shutdown(1);
    });
}

registerTerminalSignals(shutdown);
