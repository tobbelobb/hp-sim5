export const DEFAULT_UPLOAD_PRESET_MATCHES = Object.freeze([
  { substring: '3DBenchy_364x188x291_mm', presetKey: 'benchy' },
  { substring: 'Hangprinter_logo6', presetKey: 'hangprinterLogo' },
  { substring: 'draw_squares_bigger', presetKey: 'straightMovesBigger' },
  { substring: 'draw_squares', presetKey: 'straightMoves' },
]);

export const DEFAULT_UPLOAD_PRESET_EXTENSIONS = Object.freeze(['.txt', '.serial', '.csv', '.can']);

export function parseUploadPresetMappings(value) {
  if (typeof value !== 'string' || value.trim().length === 0) {
    return DEFAULT_UPLOAD_PRESET_MATCHES;
  }
  const entries = [];
  const normalized = value
    .split(',')
    .map((segment) => segment.trim())
    .filter((segment) => segment.length > 0);
  for (const segment of normalized) {
    const [name, key] = segment.split('=').map((entry) => entry.trim());
    if (name && key) {
      entries.push({ substring: name, presetKey: key });
    }
  }
  return entries.length > 0 ? entries : DEFAULT_UPLOAD_PRESET_MATCHES;
}

export function parseUploadPresetExtensions(value) {
  if (typeof value !== 'string' || value.trim().length === 0) {
    return DEFAULT_UPLOAD_PRESET_EXTENSIONS;
  }
  const entries = value
    .split(',')
    .map((segment) => segment.trim().toLowerCase())
    .filter((segment) => segment.length > 0)
    .map((segment) => (segment.startsWith('.') ? segment : `.${segment}`));
  return entries.length > 0 ? entries : DEFAULT_UPLOAD_PRESET_EXTENSIONS;
}

export function buildUploadPresetConfig(inputElement) {
  const dataset = inputElement?.dataset;
  const presets = parseUploadPresetMappings(dataset?.referencePresets);
  const extensions = parseUploadPresetExtensions(dataset?.referenceExtensions);
  return {
    presets,
    extensionSet: new Set(extensions),
  };
}


function fileStem(fileName) {
  const name = String(fileName ?? '').trim().toLowerCase();
  const dot = name.lastIndexOf('.');
  return dot > 0 ? name.slice(0, dot) : name;
}

// Picks the uploaded G-code whose name a firmware upload carries, so benchy.can and
// benchy_klipper.serial both find benchy.gcode. The longest matching name wins.
export function findUploadedReference(fileName, gcodeNames, extensionSet = new Set(DEFAULT_UPLOAD_PRESET_EXTENSIONS)) {
  const name = String(fileName ?? '').trim().toLowerCase();
  const dot = name.lastIndexOf('.');
  if (dot <= 0 || !extensionSet.has(name.slice(dot))) {
    return null;
  }
  const stem = fileStem(name);
  let best = null;
  for (const gcodeName of gcodeNames) {
    const gcodeStem = fileStem(gcodeName);
    if (gcodeStem && stem.includes(gcodeStem) && (!best || gcodeStem.length > fileStem(best).length)) {
      best = gcodeName;
    }
  }
  return best;
}
