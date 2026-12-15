import fs from 'node:fs';
import path from 'node:path';
import { mapStepperNameToAnchorIndex, mapStepperNameToAxis } from './klipperFirmwareModel.js';

function parseMotorAddress(rawValue) {
  const text = rawValue == null ? '' : String(rawValue).trim();
  if (!text) return null;
  const [canPart, driverPart] = text.split('.', 2);
  const canAddress = Number.parseInt(canPart, 10);
  if (!Number.isFinite(canAddress)) return null;
  const parsedDriver = driverPart?.trim() ? Number.parseInt(driverPart, 10) : 0;
  return { canAddress, driver: Number.isFinite(parsedDriver) ? parsedDriver : 0 };
}

const motorAddressKey = (addr) => (addr ? `${addr.canAddress}.${addr.driver ?? 0}` : null);
const parseOptNum = (raw, parser) => {
  if (raw == null) return null;
  const n = parser(String(raw).trim());
  return Number.isFinite(n) ? n : null;
};

function parseConfigFile(configPath, catalog, visited = new Set()) {
  const resolvedPath = path.resolve(configPath);
  if (visited.has(resolvedPath)) return;
  visited.add(resolvedPath);

  let source;
  try {
    source = fs.readFileSync(resolvedPath, 'utf8');
  } catch {
    return;
  }

  const baseDir = path.dirname(resolvedPath);
  let section = null;
  let options = new Map();

  const flushSection = () => {
    if (!section) return;
    if (section.toLowerCase() === 'printer') {
      catalog.printerOptions = new Map(options);
      return;
    }
    const axis = mapStepperNameToAxis(section);
    if (!axis) return;
    const motorAddress = parseMotorAddress(options.get('m569_address'));
    const addressKey = motorAddressKey(motorAddress);
    const descriptor = {
      stepperName: section,
      axis,
      anchorIndex: mapStepperNameToAnchorIndex(section),
      motorAddress,
      addressKey,
      canAddress: motorAddress?.canAddress ?? null,
      driver: motorAddress?.driver ?? null,
      hasMotorAddress: Boolean(motorAddress),
      // `dir_pin: !...` inverts the direction signal: with fixed wiring the motor turns
      // the other way for the same logical steps.
      invertDir: /^\s*[\^~]*!/.test(options.get('dir_pin') ?? ''),
      rotationDistanceMm: parseOptNum(options.get('rotation_distance'), Number.parseFloat),
      microsteps: parseOptNum(options.get('microsteps'), (s) => Number.parseInt(s, 10)),
      mechanicalAdvantage: 1,
    };
    catalog.stepperDescriptors.push(descriptor);
    catalog.stepperByName.set(descriptor.stepperName, descriptor);
    if (descriptor.hasMotorAddress) {
      catalog.stepperByAddress.set(addressKey, descriptor);
      catalog.hasConfiguredAddresses = true;
    }
  };

  for (const rawLine of source.split(/\r?\n/)) {
    const commentIdx = rawLine.search(/[#;]/);
    const line = (commentIdx < 0 ? rawLine : rawLine.slice(0, commentIdx)).trim();
    if (!line) continue;
    const sectionMatch = line.match(/^\[(.+)\]$/);
    if (sectionMatch) {
      flushSection();
      section = sectionMatch[1].trim();
      options = new Map();
      const includeMatch = section.match(/^include\s+(.+)$/i);
      if (includeMatch) {
        section = null;
        const spec = includeMatch[1].trim();
        if (spec) parseConfigFile(path.resolve(baseDir, spec), catalog, visited);
      }
      continue;
    }
    if (!section) continue;
    const optMatch = line.match(/^([A-Za-z0-9_]+)\s*:\s*(.*)$/);
    if (optMatch) options.set(optMatch[1].toLowerCase(), optMatch[2].trim());
  }

  flushSection();
  visited.delete(resolvedPath);
}

export function computeMmPerDegreeFromDescriptor(descriptor) {
  const rotationDistanceMm = Number(descriptor?.rotationDistanceMm);
  if (!Number.isFinite(rotationDistanceMm) || rotationDistanceMm === 0) return null;
  const ma = Number(descriptor?.mechanicalAdvantage);
  return rotationDistanceMm / (360 * (Number.isFinite(ma) && ma > 0 ? ma : 1));
}

export function buildMotorCatalogFromConfig(configPath) {
  const catalog = {
    stepperDescriptors: [],
    stepperByName: new Map(),
    stepperByAddress: new Map(),
    hasConfiguredAddresses: false,
    printerOptions: new Map(),
  };
  if (typeof configPath !== 'string' || !configPath.trim()) return catalog;
  parseConfigFile(configPath, catalog);
  const rawMa = catalog.printerOptions.get('winch_mechanical_advantage');
  const values = rawMa == null ? [] : String(rawMa).split(/[,:]/).map((p) => Number.parseFloat(p.trim())).filter(Number.isFinite);
  if (values.length > 0) {
    for (const d of catalog.stepperDescriptors) {
      const value = Number.isInteger(d?.anchorIndex) ? values[d.anchorIndex] : NaN;
      if (Number.isFinite(value) && value > 0) d.mechanicalAdvantage = value;
    }
  }
  return catalog;
}

export function resolveMotorToken(token, catalog) {
  const text = String(token || '').trim();
  if (!catalog || !Array.isArray(catalog.stepperDescriptors)) {
    return { error: `${text} did not match any stepper name or m569_address.` };
  }
  const byName = catalog.stepperByName instanceof Map ? catalog.stepperByName : new Map();
  const byAddress = catalog.stepperByAddress instanceof Map ? catalog.stepperByAddress : new Map();
  const addr = parseMotorAddress(text);
  const numericMatch = addr ? (byAddress.get(motorAddressKey(addr)) || null) : null;
  if (numericMatch) return { resolved: numericMatch, token: text };

  const nameMatch = byName.get(text) || null;
  if (nameMatch) {
    if (catalog.hasConfiguredAddresses && !nameMatch.hasMotorAddress) {
      return { error: `m569_address not configured for ${nameMatch.stepperName}` };
    }
    return { resolved: nameMatch, token: text };
  }
  return { error: `${text} did not match any stepper name or m569_address.` };
}
