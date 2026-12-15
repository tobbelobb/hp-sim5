import {
  DEFAULT_KLIPPY_API_START_SCRIPT,
  DEFAULT_KLIPPY_CONFIG_PATH,
  DEFAULT_KLIPPY_LOG_PATH,
  DEFAULT_KLIPPY_SOCKET_PATH,
} from './klippy_api_cli_config.mjs';
import {
  isBuildupFlag,
  isNoBuildupFlag,
  resolveKlipperConfigFromMachine,
  resolveKlipperConfigSelector,
} from './klipperConfigResolver.js';
import { takeOptionValue } from '../shared/firmwareTerminal.mjs';

export function parseArgs(argv) {
  let machineType = 'hp3';
  let buildup = true;
  let configExplicit = false;
  let hasConfigSelectorOption = false;
  const args = {
    socketPath: process.env.KLIPPY_SOCKET_PATH || DEFAULT_KLIPPY_SOCKET_PATH,
    configPath: process.env.KLIPPY_CONFIG_PATH || DEFAULT_KLIPPY_CONFIG_PATH,
    logPath: process.env.KLIPPY_LOG_PATH || DEFAULT_KLIPPY_LOG_PATH,
    startScript: process.env.KLIPPY_API_START_SCRIPT || DEFAULT_KLIPPY_API_START_SCRIPT,
    wsPort: 8790,
    noWs: false,
    command: null,
    quiet: false,
    debug: false,
    keepAlive: false,
    help: false,
  };

  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === '--socket') args.socketPath = takeOptionValue(argv, i++, arg);
    else if (arg === '-c' || arg === '--config') {
      args.configPath = resolveKlipperConfigSelector(takeOptionValue(argv, i++, arg));
      configExplicit = hasConfigSelectorOption = true;
    } else if (arg.startsWith('--config=')) {
      args.configPath = resolveKlipperConfigSelector(arg.slice('--config='.length));
      configExplicit = hasConfigSelectorOption = true;
    } else if (arg === '-m' || arg === '--machineType') {
      machineType = takeOptionValue(argv, i++, arg);
      hasConfigSelectorOption = true;
    } else if (arg.startsWith('--machineType=')) {
      machineType = arg.slice('--machineType='.length);
      hasConfigSelectorOption = true;
    } else if (isBuildupFlag(arg)) {
      buildup = hasConfigSelectorOption = true;
    } else if (isNoBuildupFlag(arg)) {
      buildup = false;
      hasConfigSelectorOption = true;
    } else if (arg === '--log-path') args.logPath = takeOptionValue(argv, i++, arg);
    else if (arg === '--start-script') args.startScript = takeOptionValue(argv, i++, arg);
    else if (arg === '--ws-port') {
      const value = parseInt(takeOptionValue(argv, i++, arg), 10);
      args.wsPort = Number.isFinite(value) && value > 0 ? value : 0;
    } else if (arg === '--no-ws') args.noWs = true;
    else if (arg === '--cmd') args.command = takeOptionValue(argv, i++, arg);
    else if (arg === '--quiet' || arg === '-q') args.quiet = true;
    else if (arg === '--debug') args.debug = true;
    else if (arg === '--keep-alive') args.keepAlive = true;
    else if (arg === '--help' || arg === '-h') args.help = true;
  }

  if (!configExplicit && (hasConfigSelectorOption || !process.env.KLIPPY_CONFIG_PATH)) {
    args.configPath = resolveKlipperConfigFromMachine(machineType, { buildup });
  }
  return args;
}
