// Start poses for homing: the nozzle somewhere off the origin and every line a bit slack, the way
// a machine looks when it is switched on.
import { bakeCableSceneUsdaSource } from '../../../src/js/usd/cable_scene_baker.js';

const NUMBER = String.raw`[-+\d.eE]+`;

// The text range of a prim's definition, up to the next prim on the same level
function primRange(source, name) {
  const start = source.search(new RegExp(String.raw`^[ \t]*def \w+ "${name}"`, 'm'));
  if (start < 0) throw new Error(`Scene has no prim named ${name}`);
  const indent = /^[ \t]*/.exec(source.slice(start))[0];
  const rest = source.slice(start + 1), next = rest.search(new RegExp(`^${indent}(def|\\}|#)`, 'm'));
  const close = rest.indexOf(`\n${indent}}`);
  return [start, start + 1 + (close >= 0 ? close : next >= 0 ? next : rest.length)];
}

const readPrim = (source, name) => source.slice(...primRange(source, name));

function editPrim(source, name, edit) {
  const [start, end] = primRange(source, name);
  return source.slice(0, start) + edit(source.slice(start, end)) + source.slice(end);
}

function attribute(prim, name) {
  const value = new RegExp(String.raw`${name} = (${NUMBER})`).exec(prim)?.[1];
  return value === undefined ? undefined : Number(value);
}

const targets = (source, relationship) => new RegExp(String.raw`${relationship} = \[([^\]]*)\]`).exec(source)?.[1]
  .match(/\w+(?=>)/g) ?? [];

// Every line: its path prim, its spool, and the joints from the spool to the mover
function linesOf(source) {
  const names = [...source.matchAll(/^[ \t]*def \w+ "(CablePath\w+)"/gm)].map(match => match[1]);
  return names.map(name => {
    const prim = readPrim(source, name), joints = targets(prim, 'cablePath:joints');
    const spool = joints.map(joint => /\/(Spool\w*)>/.exec(readPrim(source, joint))?.[1]).find(Boolean);
    const stored = /cablePath:stored = \[([^\]]*)\]/.exec(prim)?.[1].split(',').map(Number);
    if (!spool || !(stored?.[0] > 0)) throw new Error(`${name} does not start on a spool with rope on it`);
    const spans = joints.reduce((sum, joint) => sum + (attribute(readPrim(source, joint), 'restLength') ?? NaN), 0);
    return { name, spool, joints, stored, spans, halfWidth: attribute(prim, 'cablePath:halfWidth') };
  });
}

const bake = (source, layered) => bakeCableSceneUsdaSource(source,
  layered ? {} : { cablePathHalfWidthOverride: 0, deriveAll: true }).source;

function moveMover(source, shiftMm) {
  const translate = new RegExp(String.raw`(xformOp:translate = \()(${NUMBER}), (${NUMBER}), (${NUMBER})\)`);
  return targets(source, 'rigidBody:members').reduce((out, name) => editPrim(out, name, prim => prim.replace(translate,
    (_, head, ...at) => `${head}${shiftMm.map((shift, axis) => +(Number(at[axis]) + shift / 1000).toFixed(9)).join(', ')})`)), source);
}

function scaleMass(source, totalKg) {
  const members = targets(source, 'rigidBody:members');
  const masses = members.map(name => Math.max(0, attribute(readPrim(source, name), 'physics:mass') ?? 0));
  const scale = totalKg / masses.reduce((sum, value) => sum + value, 0);
  return members.reduce((out, name, i) => masses[i] === 0 ? out : editPrim(out, name, prim => prim.replace(
    new RegExp(String.raw`(physics:mass = )${NUMBER}`), (_, head) => `${head}${masses[i] * scale}`)), source);
}

// shiftMm moves the whole mover. slackMm holds one value per spool, in scene order: a motor that has
// turned a bit loosens all of its parallel lines alike. moverMassKg scales the mover's mass.
// Every line keeps its rope: what the spans gain comes off the spool. Returns a baked scene.
export function displacedScene(source, { shiftMm = [0, 0, 0], slackMm = [0], moverMassKg = null, layered = true } = {}) {
  const home = linesOf(bake(source, layered));
  const spools = [...new Set(home.map(line => line.spool))];
  let out = moveMover(moverMassKg === null ? source : scaleMass(source, moverMassKg), shiftMm);
  const moved = linesOf(bake(out, layered));
  const slack = home.map(line => slackMm[spools.indexOf(line.spool) % slackMm.length] / 1000);
  home.forEach((line, i) => {
    const stored = [line.stored[0] - (moved[i].spans - line.spans) - slack[i], ...line.stored.slice(1)];
    if (!(stored[0] > 0)) throw new Error(`${line.name} would run out of rope`);
    out = editPrim(out, line.name, prim => prim.replace(/(cablePath:stored = \[)[^\]]*/, (_, head) => head + stored.join(', ')));
  });
  out = bake(out, layered);
  home.forEach((line, i) => {
    out = editPrim(out, line.joints.at(-1), prim => prim.replace(new RegExp(String.raw`(restLength = )(${NUMBER})`),
      (_, head, length) => `${head}${Number(length) + slack[i]}`));
  });
  return out;
}

// What a careful owner of this machine configures: per spool, the radius the line leaves it at when the
// nozzle is at the origin, in mm, and how much the squared radius shrinks per mm of line paid out.
// The simulated rope lies in full turns on top of each other, so its radius grows in steps. This is the
// spiral through the middle of the steps.
export function spoolSettings(source, { layered = true } = {}) {
  const settings = new Map();
  for (const { spool, stored, halfWidth } of linesOf(bake(source, layered))) {
    const coreMm = 1000 * attribute(readPrim(source, spool), 'radius');
    const buildup = layered ? 2000 * halfWidth / Math.PI : 0;
    settings.set(spool, { radiusMm: Math.sqrt(coreMm ** 2 + buildup * 1000 * stored[0]), buildup });
  }
  return settings;
}
