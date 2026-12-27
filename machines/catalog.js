// Machine catalogue: which scene, firmware configs and compiled commands belong together.
// machines/catalog.json is the single source of truth. Paths are relative to the repository root.
import catalog from './catalog.json' with { type: 'json' };

export const SCENES = catalog.scenes;
export const MACHINES = catalog.machines;

export function findMachine(name) {
  const key = String(name).trim().toLowerCase();
  return MACHINES.find((entry) => entry.name.toLowerCase() === key
    || entry.nicknames.some((nickname) => nickname.toLowerCase() === key)) || null;
}

export function machineForScene(scene, lineLayering) {
  return MACHINES.find((entry) => entry.scene === scene && entry.line_layering === lineLayering) || null;
}

// Authored scene roots identify their catalogue machine, independent of file location.
export function sceneSettingsForMachine(name) {
  if (!name) return {};
  const machine = findMachine(name);
  if (!machine) throw new Error(`Unknown catalogue machine: ${name}`);
  return SCENES[machine.scene];
}

// A collector type identifies the nominal machine by nickname. Several physical
// scenes (e.g. worn HP4 bearings) can deliberately share that controller type.
export const SWEEP_PROFILES = Object.freeze(Object.fromEntries(
  catalog.sweep_profiles.flatMap(profile => profile.machine_types.map(type => [type, profile])),
));
export const MACHINE_TYPE_ALIASES = Object.freeze(Object.fromEntries(
  Object.keys(SWEEP_PROFILES).flatMap(type => findMachine(type).nicknames.map(alias => [alias, type])),
));
