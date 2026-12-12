export const STEP_ANGLE_RAD = (2 * Math.PI) / (200 * 16);
export const STEP_CLOCK_HZ_RRF_HOST = 48_000_000 / 64; // 750 kHz step clock
export const EXTRUDER_MM_PER_STEP_RRF = 1 / 95.922; // Matches M92 E95.922 from the RRF config

export const DEFAULT_AXIS_ORDER = ['A', 'B', 'C', 'D', 'E', 'I', 'J', 'L', 'O'];
export const RRF_VISIBLE_AXIS_TO_SPOOL_AXIS = new Map([
    ['X', 'A'],
    ['Y', 'B'],
    ['Z', 'C'],
    ['U', 'D'],
    ['V', 'I'],
    ['W', 'J'],
    ['A', 'L'],
    ['B', 'O'],
    ['E', 'E'],
]);
export const MOTOR_AXIS_MAP = new Map([
    [40, 'A'],
    [41, 'B'],
    [42, 'C'],
    [43, 'D'], // ABCDEIJLO is the new default order of can addresses
    [44, 'I'],
    [45, 'J'],
    [46, 'L'],
    [47, 'O'],
    [48, 'E'],
]);

export function computeTicksPerBucket(dt) {
  return Math.max(1, Math.round(STEP_CLOCK_HZ_RRF_HOST * dt));
}

export function rrfMotorId(canAddress, driver = 0) {
  // Keep legacy address-only keys for driver zero. Other slots use a string
  // so the driver index is never interpreted as a decimal fraction.
  return driver === 0 ? canAddress : `${canAddress}.${driver}`;
}

export function parseRrfDriveSpecifier(value) {
  if (value == null) {
    return null;
  }
  const text = String(value).trim();
  if (!text) {
    return null;
  }
  const match = /^(\d+)(?:\.(\d+))?$/.exec(text);
  if (!match) {
    return null;
  }
  return {
    canAddress: Number(match[1]),
    driver: Number(match[2] ?? 0),
  };
}

export function parseRrfMotorAxisMapFromConfigText(configText, {
  visibleAxisToSpoolAxis = RRF_VISIBLE_AXIS_TO_SPOOL_AXIS,
} = {}) {
  const result = new Map();
  if (typeof configText !== 'string' || configText.length === 0) {
    return result;
  }
  const tokenPattern = /\b([A-Za-z])\s*([-+]?\d+(?:\.\d+)?(?::[-+]?\d+(?:\.\d+)?)*)/g;
  for (const rawLine of configText.split(/\r?\n/)) {
    const line = rawLine.split(';')[0]?.trim() || '';
    if (!/^M584\b/i.test(line)) {
      continue;
    }
    let match = tokenPattern.exec(line);
    while (match) {
      const visibleAxis = match[1].toUpperCase();
      const spoolAxis = visibleAxisToSpoolAxis.get(visibleAxis);
      if (spoolAxis) {
        for (const driveToken of match[2].split(':')) {
          const descriptor = parseRrfDriveSpecifier(driveToken);
          if (descriptor && Number.isFinite(descriptor.canAddress)) {
            result.set(rrfMotorId(descriptor.canAddress, descriptor.driver), spoolAxis);
          }
        }
      }
      match = tokenPattern.exec(line);
    }
    tokenPattern.lastIndex = 0;
  }
  return result;
}

// Direction settings (`M569 P<driver> S<0|1>`) of CAN drivers in one G-code line, as a
// Map from motor id to "runs forwards", or null when the line sets none. On real
// hardware the remote board applies S to the steps the main board sends, while the
// main board applies it to encoder readings and torque requests. Local drivers are
// left out: the main board drives them itself.
export function parseRrfDriverDirectionCommand(line) {
  const code = String(line ?? '').split(';')[0].trim();
  if (!/^M569(?![.\d])/i.test(code)) {
    return null;
  }
  const directionMatch = /\bS\s*([-+]?\d+)/i.exec(code);
  const driversMatch = /\bP\s*(\d+(?:\.\d+)?(?::\d+(?:\.\d+)?)*)/i.exec(code);
  if (!directionMatch || !driversMatch) {
    return null;
  }
  const forwards = Number(directionMatch[1]) !== 0;
  const result = new Map();
  for (const token of driversMatch[1].split(':')) {
    const descriptor = parseRrfDriveSpecifier(token);
    if (descriptor && descriptor.canAddress > 0 && token.includes('.')) {
      result.set(rrfMotorId(descriptor.canAddress, descriptor.driver), forwards);
    }
  }
  return result.size > 0 ? result : null;
}

// The final direction setting of every CAN driver a config sets one for (see above).
export function parseRrfDriverDirectionsFromConfigText(configText) {
  const result = new Map();
  if (typeof configText !== 'string') {
    return result;
  }
  for (const line of configText.split(/\r?\n/)) {
    for (const [motorId, forwards] of parseRrfDriverDirectionCommand(line) ?? []) {
      result.set(motorId, forwards);
    }
  }
  return result;
}

// Normalizes a direction map (Map, entries or object) to the set of reversed motor ids.
export function reversedRrfMotorIds(driverDirections) {
  const entries = driverDirections instanceof Map
    ? Array.from(driverDirections.entries())
    : Array.isArray(driverDirections)
      ? driverDirections
      : Object.entries(driverDirections || {});
  const reversed = new Set();
  for (const [driver, forwards] of entries) {
    const descriptor = parseRrfDriveSpecifier(driver);
    if (descriptor && forwards === false) {
      reversed.add(rrfMotorId(descriptor.canAddress, descriptor.driver));
    }
  }
  return reversed;
}
