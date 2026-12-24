import { parseUsdaAst } from '../../src/js/usd/usda_parser.js';
import { getAttribute, getChild } from '../../src/js/usd/stage.js';
import { serializeUsdaSceneAst } from '../../src/js/usd/cable_scene_baker.js';

// Metres above the original installation. Allow for a bed as wide as 1.6 m
// and carriage travel to ±600 mm, including the return spans.
const LIFT = new Map([
  ['hp3.usda', .10],
  ['hp4.usda', .15],
  ['hp4_worn_bearings.usda', .15],
  ['hp5.usda', .05],
  ['hp5_pulley_reduced.usda', .11],
  ['cubecorners.usda', .10],
  ['slideprinter.usda', .015],
  ['slideprinter_hexagon.usda', .015],
  ['slideprinter_multi_unit.usda', .010],
  ['slideprinter_single_pinholes.usda', .015],
  ['copacabana.usda', .15],
]);

// Slideprinter lines run level with the carriage, so it is lifted only until
// it rests on the bed: on the lower faces of its spools (half their 30 mm
// radius, see printContact.js) or on the multi-unit carriage's 10 mm
// attachments. The nozzle then homes this far above the bed. It still draws
// on it, since a line laid even at zero gap is 0.16 mm thick, but no longer
// shares the carriage's weight. A nozzle touching the bed beside three
// supports would add a fourth rigid contact that the solver cannot balance.
const RESTING = new Set([
  'slideprinter.usda',
  'slideprinter_hexagon.usda',
  'slideprinter_multi_unit.usda',
  'slideprinter_single_pinholes.usda',
]);
export const RESTING_NOZZLE_GAP = .00005;

// Apply one rigid translation before baking. The extruder frame follows
// its centre sources, so only the local tip offset needs the inverse shift.
// Keep this source with recordings, leaving the calibration files untouched.
export function printInstallation(sourceKey, source) {
  const lift = LIFT.get(sourceKey);
  if (!lift) return source;
  const ast = parseUsdaAst(source);
  const scene = getChild(getChild(ast, 'World'), getAttribute(ast, 'defaultPrim'));
  const tip = getChild(getChild(scene, 'Extruder'), 'Tip');
  const offset = getAttribute(tip, 'xformOp:translate');
  if (!offset || getAttribute(scene, 'xformOpOrder')) {
    throw new Error(`Unexpected installation transform for ${sourceKey}`);
  }
  scene.statements.unshift(
    { type: 'declaration', defineType: 'double3', reference: 'xformOp:translate', value: [0, 0, lift] },
    { type: 'declaration', keyword: 'uniform', defineType: 'token[]', reference: 'xformOpOrder', value: ['xformOp:translate'] },
  );
  offset[2] -= lift - (RESTING.has(sourceKey) ? RESTING_NOZZLE_GAP : 0);
  return serializeUsdaSceneAst(ast);
}
