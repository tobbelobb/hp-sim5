import path from 'node:path';
import { findMachine, machineForScene, MACHINES, SCENES } from '../../machines/catalog.js';

export function normalizeMachineType(value) {
  const machine = findMachine(value);
  if (!machine) throw new Error(`unsupported machine type: ${value}`);
  // Keep the terminal's short names, including "skycam" for Four High Anchors.
  const type = SCENES[machine.scene].machine_type;
  const short = type?.replace(/^hangprinter_(?=\d)/u, 'hp');
  return machine.nicknames.includes(short) ? short : machine.nicknames[0];
}

export function isBuildupFlag(value) {
  return value === '--buildup' || value === '--line-layers';
}

export function isNoBuildupFlag(value) {
  return value === '--no-buildup'
    || value === '--no_buildup'
    || value === 'no_buildup'
    || value === '--no-line-layers';
}

export function normalizeRrfConfigName(value) {
  const text = String(value || '').trim();
  const match = /^(?:sys\/)?config_([A-Za-z0-9_-]+?)(?:_w_line_layers)?\.g$/u.exec(text);
  if (!match) {
    return null;
  }
  const machine = normalizeMachineType(match[1]);
  return {
    machine,
    buildup: text.endsWith('_w_line_layers.g'),
  };
}

export function resolveKlipperConfigFromMachine(machineType, { buildup } = {}) {
  const machine = findMachine(normalizeMachineType(machineType));
  const selected = buildup === undefined
    ? machineForScene(machine.scene, true) ?? machine
    : machineForScene(machine.scene, buildup);
  if (!selected) throw new Error(`${machine.name} has no variant with buildup=${buildup}`);
  return `./${selected.klipper_config}`;
}

export function resolveKlipperConfigFromRrfConfig(value) {
  // Prefer the actual pair, including scenes without a sweep profile. The
  // legacy config_<alias>.g selectors still work even when no such file exists.
  const text = String(value ?? '').trim().replace(/^sys\//u, '');
  const pair = MACHINES.find(entry => entry.rrf_config === `RRF/run/vsd/sys/${text}`);
  if (pair) return `./${pair.klipper_config}`;
  const parsed = normalizeRrfConfigName(value);
  if (!parsed) {
    return null;
  }
  return resolveKlipperConfigFromMachine(parsed.machine, { buildup: parsed.buildup });
}

export function resolveKlipperConfigSelector(value) {
  const fromRrf = resolveKlipperConfigFromRrfConfig(value);
  if (fromRrf) {
    return fromRrf;
  }
  return value;
}

export function resolveKlipperConfigPath(value, cwd = process.cwd()) {
  const selected = resolveKlipperConfigSelector(value);
  return path.isAbsolute(selected) ? selected : path.resolve(cwd, selected);
}
