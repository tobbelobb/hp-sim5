import { readFileSync } from 'node:fs';
import { OpenText } from '../../../src/js/usd/stage.js';
import { parseStage, readMachineSceneSpec, validateMachineSceneSpec } from '../../../hp-sim-3d/app/scene/machineSceneSpec.js';

const check = (source, scenePrimPath) =>
  validateMachineSceneSpec(readMachineSceneSpec(parseStage(OpenText(source)), scenePrimPath));

const scene = body => `#usda 1.0
def Xform "World" {
    def Xform "Scene" {
        def Xform "A" {}
        def Xform "B" {}
        def CableJoint "J" {
            rel physics:body0 = </World/Scene/A>
            rel physics:body1 = </World/Scene/B>
        }
${body}
    }
}
`;

test('cable joints are accepted', () => {
  expect(check(scene(''), '/World/Scene')).toMatchObject({ valid: true, warnings: [] });
});

test.each([
  ['a distance joint', 'def DistancePhysicsJoint "D" { rel physics:body0 = </World/Scene/A> }', '/World/Scene/D'],
  ['a nested revolute joint', 'def Xform "G" { def PhysicsRevoluteJoint "R" {} }', '/World/Scene/G/R'],
  ['an untyped prim binding two bodies', 'def Xform "X" { rel physics:body1 = </World/Scene/B> }', '/World/Scene/X'],
])('%s is rejected instead of ignored', (_, body, path) => {
  const checked = check(scene(body), '/World/Scene');
  expect(checked.valid).toBe(false);
  expect(checked.warnings).toEqual([expect.stringContaining(path)]);
});

test('remote scenes are not checked for joints', () => {
  const spec = readMachineSceneSpec(parseStage(OpenText(scene('def PhysicsFixedJoint "F" {}'))), '/World/Scene', { remote: true });
  expect(validateMachineSceneSpec(spec).valid).toBe(true);
});

test('every catalog scene passes joint validation', () => {
  const catalog = JSON.parse(readFileSync('machines/catalog.json', 'utf8'));
  const files = Object.keys(catalog.scenes ?? catalog).filter(file => file.endsWith('.usda'));
  expect(files.length).toBeGreaterThan(5);
  for (const file of files) {
    const stage = OpenText(readFileSync(file, 'utf8'));
    const roots = (stage.GetPrimAtPath('/World')?.statements ?? []).filter(s => s.type === 'definition');
    expect(roots.length).toBeGreaterThan(0);
    for (const root of roots) {
      expect({ file, root: root.name, warnings: check(readFileSync(file, 'utf8'), `/World/${root.name}`).warnings })
        .toEqual({ file, root: root.name, warnings: [] });
    }
  }
});
