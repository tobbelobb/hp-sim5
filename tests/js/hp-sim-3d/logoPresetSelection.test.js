import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { MACHINES } from '../../../machines/catalog.js';
import { resolvePresetCommand } from '../../../hp-sim-3d/app/commandPresetResolver.js';

const HP3_USDA_KEY = 'hp3.usda';
const FOUR_HIGH_ANCHORS_USDA_KEY = 'four_high_anchors.usda';
const CUBECORNERS_USDA_KEY = 'cubecorners.usda';

describe('hp-sim-3d preset selection', () => {
  test('uses hp3 CAN logo defaults when the hp3 scene is loaded', () => {
    const layeredPreset = resolvePresetCommand('hangprinterLogo', true, [HP3_USDA_KEY]);
    const plainPreset = resolvePresetCommand('hangprinterLogo', false, [HP3_USDA_KEY]);

    expect(layeredPreset.path).toContain('Hangprinter_logo6_hp3_w_line_layers.can');
    expect(layeredPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainPreset.path).toContain('Hangprinter_logo6_hp3_no_buildup.can');
    expect(plainPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
  });

  test('uses hp3 CAN square defaults when the hp3 scene is loaded', () => {
    const layeredPreset = resolvePresetCommand('straightMoves', true, [HP3_USDA_KEY]);
    const plainPreset = resolvePresetCommand('straightMoves', false, [HP3_USDA_KEY]);

    expect(layeredPreset.path).toContain('draw_squares_bigger_hp3_w_line_layers.can');
    expect(layeredPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(layeredPreset.referencePresetKey).toBe('straightMovesBigger');
    expect(plainPreset.path).toContain('draw_squares_bigger_hp3_no_buildup.can');
    expect(plainPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainPreset.referencePresetKey).toBe('straightMovesBigger');
  });

  test('uses skycam CAN logo defaults when the Four High Anchors scene is loaded', () => {
    const layeredPreset = resolvePresetCommand('hangprinterLogo', true, [FOUR_HIGH_ANCHORS_USDA_KEY]);
    const plainPreset = resolvePresetCommand('hangprinterLogo', false, [FOUR_HIGH_ANCHORS_USDA_KEY]);

    expect(layeredPreset.path).toContain('Hangprinter_logo6_skycam_w_line_layers.can');
    expect(layeredPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainPreset.path).toContain('Hangprinter_logo6_skycam_no_buildup.can');
    expect(plainPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
  });

  test('uses skycam CAN square defaults when the Four High Anchors scene is loaded', () => {
    const layeredPreset = resolvePresetCommand('straightMoves', true, [FOUR_HIGH_ANCHORS_USDA_KEY]);
    const plainPreset = resolvePresetCommand('straightMoves', false, [FOUR_HIGH_ANCHORS_USDA_KEY]);

    expect(layeredPreset.path).toContain('draw_squares_bigger_skycam_w_line_layers.can');
    expect(layeredPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(layeredPreset.referencePresetKey).toBe('straightMovesBigger');
    expect(plainPreset.path).toContain('draw_squares_bigger_skycam_no_buildup.can');
    expect(plainPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainPreset.referencePresetKey).toBe('straightMovesBigger');
  });

  test('uses cubecorners CAN square defaults when the cubecorners scene is loaded', () => {
    const layeredPreset = resolvePresetCommand('straightMoves', true, [CUBECORNERS_USDA_KEY]);
    const plainPreset = resolvePresetCommand('straightMoves', false, [CUBECORNERS_USDA_KEY]);

    expect(layeredPreset.path).toContain('draw_squares_bigger_cubecorners_w_line_layers.can');
    expect(layeredPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(layeredPreset.referencePresetKey).toBe('straightMovesBigger');
    expect(plainPreset.path).toContain('draw_squares_bigger_cubecorners_no_buildup.can');
    expect(plainPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainPreset.referencePresetKey).toBe('straightMovesBigger');
  });

  test('uses slideprinter presets for uploaded scenes', () => {
    const layeredLogoPreset = resolvePresetCommand('hangprinterLogo', true, []);
    const plainLogoPreset = resolvePresetCommand('hangprinterLogo', false, []);
    const layeredSquarePreset = resolvePresetCommand('straightMoves', true, []);
    const plainSquarePreset = resolvePresetCommand('straightMoves', false, []);

    expect(layeredLogoPreset.path).toContain('Hangprinter_logo6_slideprinter_w_line_layers.can');
    expect(layeredLogoPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainLogoPreset.path).toContain('Hangprinter_logo6_slideprinter_no_buildup.can');
    expect(plainLogoPreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(layeredSquarePreset.path).toContain('draw_squares_bigger_slideprinter_w_line_layers.can');
    expect(layeredSquarePreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(layeredSquarePreset.referencePresetKey).toBe('straightMovesBigger');
    expect(plainSquarePreset.path).toContain('draw_squares_bigger_slideprinter_no_buildup.can');
    expect(plainSquarePreset.format).toBe(FileFormat.RRF_CAN_BINARY);
    expect(plainSquarePreset.referencePresetKey).toBe('straightMovesBigger');
  });
});

test.each(MACHINES.map(m => [m.nicknames[0], m]))('%s runs Benchy against the matching G-code', (_, machine) => {
  const scene = machine.scene.split('/').pop();
  const preset = resolvePresetCommand('benchy', machine.line_layering, [scene]);
  const logo = resolvePresetCommand('hangprinterLogo', machine.line_layering, [scene]);
  expect(preset).toEqual({
    path: logo.path.replace('Hangprinter_logo6', '3DBenchy_364x188x291_mm'),
    rrfConfig: machine.rrf_config,
    referencePresetKey: 'benchy',
    format: FileFormat.RRF_CAN_BINARY,
  });
});

for (const name of ['hp5', 'hp5_pulley_reduced']) {
  test(`${name} selects its own five-axis compilations`, () => {
    for (const layering of [false, true]) {
      const suffix = layering ? 'w_line_layers' : 'no_buildup';
      expect(resolvePresetCommand('hangprinterLogo', layering, [`${name}.usda`]).path)
        .toContain(`Hangprinter_logo6_${name}_${suffix}.can`);
      expect(resolvePresetCommand('straightMoves', layering, [`${name}.usda`]).path)
        .toContain(`draw_squares_bigger_${name}_${suffix}.can`);
    }
  });
}

test('COPacabana keeps the same lab drum model with either global toggle setting', () => {
  const scene = ['copacabana.usda'];
  expect(resolvePresetCommand('benchy', true, scene)).toEqual(resolvePresetCommand('benchy', false, scene));
});

test.each(['planeATargets', 'planeAEncoders'])('%s replays the selected experiment alone', key => {
  const scene = 'copacabana.usda';
  const replay = resolvePresetCommand(key, false, [scene]);
  expect(replay.traceEntity).toBe('Reflector');
  expect(replay.preserveTiming).toBe(true);
  expect(replay.kinematicMotors).toBe(key === 'planeAEncoders');
  expect(replay.path).toContain(key === 'planeATargets' ? 'targets.can' : 'encoders.can');
  expect(resolvePresetCommand(key, false, [scene, HP3_USDA_KEY])).toBeNull();
  expect(resolvePresetCommand(key, false, [])).toBeNull();
});
