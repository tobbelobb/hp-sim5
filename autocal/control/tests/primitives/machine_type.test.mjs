import { readFileSync } from 'node:fs';
import { MACHINES, findMachine, machineForScene, SWEEP_PROFILES } from '../../../../machines/catalog.js';
import {
  resolveKlipperConfigFromMachine, resolveKlipperConfigSelector,
} from '../../../../integrations/klipper/klipperConfigResolver.js';
import { MACHINE_CONFIGS, MOTOR_IDS_BY_MACHINE } from '../../behaviors/sweep_data_collection.mjs';
import { buildRrfSimulatorArgs } from '../../primitives/encoder_utils.mjs';
import { normalizeMachineType, resolveRrfSimulatorConfig } from '../../primitives/machine_type.mjs';

test.each(Object.keys(SWEEP_PROFILES))('%s uses its catalogue variants and actual CAN addresses', type => {
  const nominal = findMachine(type);
  for (const layered of [false, true]) {
    const variant = machineForScene(nominal.scene, layered);
    for (const alias of nominal.nicknames) {
      expect(normalizeMachineType(` ${alias.toUpperCase()} `)).toBe(type);
      const [, vsd, , config] = buildRrfSimulatorArgs(8081, { machineType: alias, preferLineLayerConfig: layered });
      expect(`${vsd}/${config}`).toBe(variant.rrf_config);
      expect(resolveKlipperConfigFromMachine(alias, { buildup: layered })).toBe(`./${variant.klipper_config}`);
    }
    const config = readFileSync(variant.rrf_config, 'utf8');
    const mapping = config.match(/^M584\s+([^;\n]+)/mu)[1].trim().split(/\s+/u);
    const { axes, numAnchors } = MACHINE_CONFIGS[type];
    expect(mapping.slice(0, numAnchors)).toEqual(axes.map((axis, i) => axis + MOTOR_IDS_BY_MACHINE[type][i]));
    expect(mapping).toContain(`P${numAnchors}`);
  }
});

test('both five-axis variants honor an explicit request for layering', () => {
  expect(resolveRrfSimulatorConfig('hp5', { preferLineLayerConfig: true })).toBe('sys/config_hp5_w_line_layers.g');
  expect(resolveRrfSimulatorConfig('hp5r', { preferLineLayerConfig: true }))
    .toBe('sys/config_hp5_pulley_reduced_w_line_layers.g');
  expect(resolveRrfSimulatorConfig('hp5r')).toBe('sys/config_hp5_pulley_reduced.g');
});

test('the Klipper terminal follows RRF catalogue pairs and preserves native config overrides', () => {
  for (const entry of MACHINES) {
    const selector = entry.rrf_config.slice('RRF/run/vsd/'.length);
    expect(resolveKlipperConfigSelector(selector)).toBe(`./${entry.klipper_config}`);
    expect(resolveKlipperConfigFromMachine(entry.nicknames[0], { buildup: entry.line_layering }))
      .toBe(`./${entry.klipper_config}`);
  }
  expect(resolveKlipperConfigSelector('my/own/printer.cfg')).toBe('my/own/printer.cfg');
  expect(resolveKlipperConfigSelector('config_hangprinter-v4.g')).toContain('/hp4/');
});

test('a scene variant cannot silently replace a nominal controller', () => {
  expect(() => resolveRrfSimulatorConfig('hp4_worn_bearings')).toThrow('No default RRF');
  expect(() => resolveRrfSimulatorConfig('constructor')).toThrow('No default RRF');
  expect(resolveRrfSimulatorConfig('hp4')).toBe('sys/config_hp4.g');
});
