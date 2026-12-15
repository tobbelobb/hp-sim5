import { replyClockSample } from './forceObservation.js';

export function splitTerminalLines(response) {
  return String(response).split(/\r?\n/).map((line) => line.trimEnd()).filter(Boolean);
}

export function isEncoderQuery(gcode) {
  return typeof gcode === 'string' && /^M569\.3\b/i.test(gcode.trim());
}

export function parseM569Tokens(gcode, codeRegex, tokenRegex = /P([A-Za-z0-9_:\.]+)/i) {
  if (typeof gcode !== 'string' || !codeRegex.test(gcode.trim())) {
    return { tokens: [], setReference: false };
  }
  const pMatch = gcode.match(tokenRegex);
  const tokens = pMatch ? pMatch[1].split(':').map((v) => v.trim()).filter(Boolean) : [];
  return { tokens, setReference: /\bS(?:\s|$|-?[0-9])/i.test(gcode) };
}

export function formatEncoderReply(values) {
  if (!Array.isArray(values) || values.length === 0) return '[ ]';
  return `[${values.map((v) => (Number.isFinite(v) ? v.toFixed(2) : 'nan')).join(', ')}, ]`;
}

export function unpackEncoderResolverResult(resolverResult, { setReference, expectedCount, channels }) {
  if (Array.isArray(resolverResult)) return { anglesDeg: resolverResult, forceObservation: undefined };
  if (!resolverResult || !Array.isArray(resolverResult.anglesDeg)) return { anglesDeg: null, forceObservation: undefined };
  const { anglesDeg } = resolverResult;
  let forceObservation;
  if (resolverResult.forceObservation && !setReference && !resolverResult.sessionError
    && channels.length === expectedCount && anglesDeg.length === expectedCount && anglesDeg.every(Number.isFinite)) {
    const clockSample = replyClockSample(resolverResult.simulationClock);
    forceObservation = {
      ...resolverResult.forceObservation,
      encoder_channels: channels,
      ...(clockSample && { clock_sample: clockSample }),
    };
  }
  return { anglesDeg, forceObservation };
}

export function computeRelativeEncoderValues(entries, anglesDeg, references, { setReference = false, invert = () => false } = {}) {
  const values = [];
  let idx = 0;
  for (const entry of entries) {
    if (!entry.axis) {
      values.push(null);
      continue;
    }
    const raw = anglesDeg[idx++];
    if (setReference && entry.key && Number.isFinite(raw)) references.set(entry.key, raw);
    const ref = entry.key && references.has(entry.key) ? references.get(entry.key) : 0;
    const rel = Number.isFinite(raw) ? raw - ref : null;
    values.push(Number.isFinite(rel) ? (invert(entry) ? -rel : rel) : null);
  }
  return values;
}
