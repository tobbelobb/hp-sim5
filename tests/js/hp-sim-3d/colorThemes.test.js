import { readFileSync } from 'node:fs';
import { basename, resolve } from 'node:path';
import { Color } from 'three';

import { PRESET_COLORS } from '../../../hp-sim-3d/app/machineColors.js';
import { RenderSystem3D } from '../../../src/js/cable_joints_3d/render_system_3d.js';
import {
  COLOR_THEMES,
  DEFAULT_COLOR_THEME,
  resolveColorTheme,
} from '../../../src/js/cable_joints_3d/color_themes.js';

const SCENE_KEYS = [
  'label', 'backdrop', 'floor', 'line', 'slack', 'frame', 'rotor', 'rotorBack',
  'eyelet', 'axes', 'axesOpacity', 'printPalette', 'printShading',
];

jest.mock('../../../src/js/cable_joints_3d/cable_lines_3d.js', () => ({}));

function luminance(hex) {
  const { r, g, b } = new Color(hex);
  return 0.2126 * r + 0.7152 * g + 0.0722 * b;
}

describe('colour themes', () => {
  test.each(Object.entries(COLOR_THEMES))('%s gives every preset a distinct, contrasting print', (_, theme) => {
    const { scenes } = JSON.parse(readFileSync('machines/catalog.json', 'utf8'));
    const colors = Object.keys(scenes).map(path => PRESET_COLORS[basename(path)][theme.printPalette]);
    expect(new Set(colors).size).toBe(colors.length);
    for (const color of colors) {
      expect(color).toMatch(/^#[0-9a-f]{6}$/);
      for (const background of [theme.floor, theme.backdrop]) {
        const ratio = (luminance(color) + 0.05) / (luminance(background) + 0.05);
        expect(Math.max(ratio, 1 / ratio)).toBeGreaterThanOrEqual(3.5);
      }
    }
  });

  test('redrawing a mixed print uses current machine colours and preserves quality annotations', () => {
    const hp4 = PRESET_COLORS['hp4.usda'];
    const hp3 = PRESET_COLORS['hp3.usda'];
    const colors = new Map([
      ['a', { extrusionColor: hp4.light }],
      ['b', { extrusionColor: hp3.light }],
    ]);
    const extrusions = [
      { machineId: 'a', color: hp4.dark, pos: [0, 0, 0] },
      { machineId: 'b', color: hp3.dark, pos: [0, 1, 0] },
      { machineId: 'a', color: hp4.dark, pos: [0, 2, 0], qualityColor: '#ffffff' },
      { color: '#113355', pos: [0, 3, 0] },
    ];
    const world = {
      query: () => [1],
      getComponent: () => ({ extrusions }),
      getResource: key => key === 'machineColors' ? colors : null,
    };
    const cloud = { appendPoint: jest.fn(), flushUpdates: jest.fn() };
    RenderSystem3D.prototype._syncExtrusions.call({ drawnExtrusionCount: 0, extrusionPointCloud: cloud }, world);
    expect(cloud.appendPoint.mock.calls.map(call => call[3])).toEqual([hp4.light, hp3.light, '#ffffff', '#113355']);
  });

  test('every theme defines every scene colour the renderer reads', () => {
    for (const [id, theme] of Object.entries(COLOR_THEMES)) {
      for (const key of SCENE_KEYS) {
        expect([id, key, key in theme]).toEqual([id, key, true]);
      }
      expect(theme.axes).toHaveLength(3);
      if (theme.frame !== null) {
        expect(Number.isFinite(theme.frameTint)).toBe(true);
      }
    }
  });

  test('Graphite is the default theme', () => {
    expect(DEFAULT_COLOR_THEME).toBe('graphite');
  });

  test('unknown ids fall back to the default theme', () => {
    expect(resolveColorTheme('no-such-theme')).toBe(COLOR_THEMES[DEFAULT_COLOR_THEME]);
    expect(resolveColorTheme('graphite')).toBe(COLOR_THEMES.graphite);
  });

  test('every non-default theme has UI colour tokens', () => {
    const css = readFileSync(resolve(__dirname, '../../../hp-sim-3d/style.css'), 'utf8');
    for (const id of Object.keys(COLOR_THEMES)) {
      if (id !== DEFAULT_COLOR_THEME) {
        expect(css).toContain(`:root[data-theme='${id}']`);
      }
    }
  });
});
