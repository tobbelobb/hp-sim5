import { findMachine, machineForScene, MACHINE_TYPE_ALIASES, SWEEP_PROFILES } from '../../../machines/catalog.js';

export { MACHINE_TYPE_ALIASES };
export const RRF_SIM_VSD_PATH = 'RRF/run/vsd';

function vsdConfig(machine) {
  const prefix = `${RRF_SIM_VSD_PATH}/`;
  if (!machine.rrf_config.startsWith(prefix)) throw new Error(`Config outside the virtual SD card: ${machine.rrf_config}`);
  return machine.rrf_config.slice(prefix.length);
}

export const RRF_SIM_CONFIGS = Object.freeze(Object.fromEntries(
  Object.keys(SWEEP_PROFILES).map(type => {
    const machine = findMachine(type);
    const layered = machineForScene(machine.scene, true);
    return [type, Object.freeze({ default: vsdConfig(machine), lineLayer: layered && vsdConfig(layered) })];
  }),
));

export function normalizeMachineType(machineType, fallback = 'slideprinter') {
  const raw = typeof machineType === 'string' && machineType.trim().length > 0
    ? machineType.trim().toLowerCase()
    : fallback;
  return Object.hasOwn(MACHINE_TYPE_ALIASES, raw) ? MACHINE_TYPE_ALIASES[raw] : raw;
}

export function resolveRrfSimulatorConfig(machineType, { preferLineLayerConfig = false } = {}) {
  const normalized = normalizeMachineType(machineType);
  if (!Object.hasOwn(RRF_SIM_CONFIGS, normalized)) throw new Error(`No default RRF simulator config for ${normalized}`);
  const configSet = RRF_SIM_CONFIGS[normalized];
  return preferLineLayerConfig ? configSet.lineLayer ?? configSet.default : configSet.default;
}
