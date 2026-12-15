import net from 'node:net';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { stopDetachedProcess } from '../shared/firmwareTerminal.mjs';

export const DEFAULT_KLIPPY_API_START_SCRIPT = process.env.KLIPPY_API_START_SCRIPT || './scripts/run_klippy_api_mode.sh';
export const DEFAULT_KLIPPY_SOCKET_PATH = process.env.KLIPPY_SOCKET_PATH || '/tmp/klippy_uds';
export const DEFAULT_KLIPPY_LOG_PATH = process.env.KLIPPY_LOG_PATH || '/tmp/klipper.log';
export const DEFAULT_KLIPPY_CONFIG_PATH = process.env.KLIPPY_CONFIG_PATH || './public/klipper/hp3/printer-hp3-linux-mcu-with-buildup.cfg';
export const DEFAULT_KLIPPY_PYTHON = process.env.KLIPPY_PYTHON || './.venv/bin/python';
export const DEFAULT_KLIPPY_HOST_MCU_BIN = process.env.KLIPPY_HOST_MCU_BIN || './public/klipper/linux_mcu/klipper.elf';
export const DEFAULT_KLIPPY_HOST_MCU_SERIAL = process.env.KLIPPY_HOST_MCU_SERIAL || '/tmp/klipper_host_mcu';
export const DEFAULT_KLIPPY_HOST_MCU_REALTIME = process.env.KLIPPY_HOST_MCU_REALTIME || '0';
export const DEFAULT_KLIPPY_MOTION_QUEUE_SG_LOW_TIME = process.env.KLIPPY_MOTION_QUEUE_SG_LOW_TIME || null;
export const DEFAULT_KLIPPY_MOTION_QUEUE_SG_HIGH_TIME = process.env.KLIPPY_MOTION_QUEUE_SG_HIGH_TIME || null;

const SOCKET_UNAVAILABLE_CODES = new Set(['ECONNREFUSED', 'ECONNRESET', 'ENOENT', 'ENOTSOCK', 'EPERM']);
const resolvePathLike = (value, cwd) => (value && !path.isAbsolute(value) ? path.resolve(cwd, value) : value);
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

function listProcesses({ spawnImpl = spawn } = {}) {
  return new Promise((resolve, reject) => {
    const child = spawnImpl('ps', ['-eo', 'pid=,args='], { stdio: ['ignore', 'pipe', 'ignore'] });
    let stdout = '';
    child.once('error', reject);
    child.stdout.on('data', (chunk) => { stdout += chunk.toString(); });
    child.once('close', (code) => {
      if (code !== 0) return reject(new Error(`ps exited with code ${code}`));
      const processes = stdout.split(/\r?\n/).map((raw) => {
        const line = raw.trim();
        const sep = line.indexOf(' ');
        if (sep === -1) return null;
        const pid = Number.parseInt(line.slice(0, sep), 10);
        const commandLine = line.slice(sep + 1).trim();
        return Number.isFinite(pid) && commandLine
          ? { pid, commandLine, argv: commandLine.split(/\s+/).filter(Boolean) }
          : null;
      }).filter(Boolean);
      resolve(processes);
    });
  });
}

export async function findKlippyApiProcess({
  socketPath = DEFAULT_KLIPPY_SOCKET_PATH,
  cwd = process.cwd(),
  listProcessesImpl = listProcesses,
} = {}) {
  const targetSocket = resolvePathLike(socketPath, cwd);
  const processes = await listProcessesImpl();
  return processes.find(({ argv }) => (
    argv.some((arg) => arg.endsWith('/klippy.py') || arg === 'klippy.py')
    && argv.some((arg, i) => arg === '-a' && argv[i + 1] === targetSocket)
  )) || null;
}

export async function terminateKlippyApiProcess({
  socketPath = DEFAULT_KLIPPY_SOCKET_PATH,
  cwd = process.cwd(),
  signal = 'SIGTERM',
  timeoutMs = 5_000,
  pollMs = 100,
  listProcessesImpl = listProcesses,
  killImpl = process.kill,
} = {}) {
  const target = await findKlippyApiProcess({ socketPath, cwd, listProcessesImpl });
  if (!target) return false;
  killImpl(target.pid, signal);
  const deadline = Date.now() + Math.max(1, timeoutMs);
  while (Date.now() < deadline) {
    const active = await findKlippyApiProcess({ socketPath, cwd, listProcessesImpl });
    if (!active || active.pid !== target.pid) return true;
    await sleep(pollMs);
  }
  throw new Error(`Timed out waiting for stale Klippy process ${target.pid} to exit.`);
}

export function buildKlippyApiLaunchSpec({
  cwd = process.cwd(),
  startScript = DEFAULT_KLIPPY_API_START_SCRIPT,
  socketPath = DEFAULT_KLIPPY_SOCKET_PATH,
  logPath = DEFAULT_KLIPPY_LOG_PATH,
  configPath = DEFAULT_KLIPPY_CONFIG_PATH,
  python = DEFAULT_KLIPPY_PYTHON,
  hostMcuBin = DEFAULT_KLIPPY_HOST_MCU_BIN,
  hostMcuSerial = DEFAULT_KLIPPY_HOST_MCU_SERIAL,
  hostMcuRealtime = DEFAULT_KLIPPY_HOST_MCU_REALTIME,
  motionQueueStepGenLowTime = DEFAULT_KLIPPY_MOTION_QUEUE_SG_LOW_TIME,
  motionQueueStepGenHighTime = DEFAULT_KLIPPY_MOTION_QUEUE_SG_HIGH_TIME,
  shell = '/bin/bash',
} = {}) {
  const env = {
    ...process.env,
    KLIPPY_SOCKET_PATH: resolvePathLike(socketPath, cwd),
    KLIPPY_LOG_PATH: resolvePathLike(logPath, cwd),
    KLIPPY_CONFIG_PATH: resolvePathLike(configPath, cwd),
    KLIPPY_PYTHON: resolvePathLike(python, cwd),
    KLIPPY_HOST_MCU_BIN: resolvePathLike(hostMcuBin, cwd),
    KLIPPY_HOST_MCU_SERIAL: resolvePathLike(hostMcuSerial, cwd),
    KLIPPY_HOST_MCU_REALTIME: String(hostMcuRealtime),
  };
  if (motionQueueStepGenLowTime != null) env.KLIPPY_MOTION_QUEUE_SG_LOW_TIME = String(motionQueueStepGenLowTime);
  if (motionQueueStepGenHighTime != null) env.KLIPPY_MOTION_QUEUE_SG_HIGH_TIME = String(motionQueueStepGenHighTime);
  return {
    command: shell,
    args: [path.resolve(cwd, startScript)],
    options: { cwd, detached: true, stdio: 'ignore', env },
  };
}

export function isKlippySocketUnavailableError(error) {
  return Boolean(error) && (SOCKET_UNAVAILABLE_CODES.has(error.code) || SOCKET_UNAVAILABLE_CODES.has(error.cause?.code));
}

export async function waitForKlippySocket(socketPath, timeoutMs = 7_000) {
  const deadline = Date.now() + Math.max(1, timeoutMs);
  while (Date.now() < deadline) {
    try {
      await new Promise((resolve, reject) => {
        const socket = net.createConnection(socketPath);
        socket.once('connect', () => { socket.removeAllListeners(); socket.end(); resolve(); });
        socket.once('error', (err) => { socket.removeAllListeners(); socket.destroy(); reject(err); });
      });
      return;
    } catch (error) {
      if (!isKlippySocketUnavailableError(error)) throw error;
    }
    await sleep(150);
  }
  throw new Error(`Klippy API socket at ${socketPath} did not become ready in time.`);
}

export async function ensureKlippyApiServer({
  socketPath = DEFAULT_KLIPPY_SOCKET_PATH,
  startScript = DEFAULT_KLIPPY_API_START_SCRIPT,
  onInfo = null,
  spawnImpl = spawn,
  waitForSocket = waitForKlippySocket,
  ...launchOpts
} = {}) {
  const spec = buildKlippyApiLaunchSpec({ socketPath, startScript, ...launchOpts });
  onInfo?.(`Klippy is not responding on ${socketPath}. Starting ${startScript}...`);
  const child = spawnImpl(spec.command, spec.args, spec.options);
  child?.unref?.();
  await waitForSocket(socketPath);
  onInfo?.(`Klippy API socket is ready on ${socketPath}.`);
  return child;
}

export const stopKlippyApiServer = stopDetachedProcess;
