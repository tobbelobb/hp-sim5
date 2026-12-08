import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import {
  signedArcLengthOnWheel,
  tangentFromPointToSphere,
  tangentFromSphereToPoint,
} from '../../../src/js/cable_joints_3d/geometry3.js';
import { bakeCableSceneUsdaSource } from '../../../src/js/usd/cable_scene_baker.js';
import { Open as UsdOpen, getAttribute } from '../../../src/js/usd/stage.js';

const PLANE_NORMAL = new Vector3(0.0, 0.0, 1.0);

function expectVectorClose(actual, expected) {
  expect(actual[0]).toBeCloseTo(expected.x);
  expect(actual[1]).toBeCloseTo(expected.y);
  expect(actual[2] ?? 0.0).toBeCloseTo(expected.z);
}

describe('cable scene baker', () => {
  test('derives missing CableJoint values and rewrites path policy to manual', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Circle "SpoolA"
        {
            custom bool cable:linkable = 1
            double radius = 1
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "AnchorA"
        {
            double3 xformOp:translate = (3, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointA"
        {
            custom rel physics:body0 = </World/Scene/SpoolA>
            custom rel physics:body1 = </World/Scene/AnchorA>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1]
            custom rel cablePath:joints = [</World/Scene/JointA>]
            custom token[] cablePath:linkTypes = ["hybrid", "attachment"]
            custom double cablePath:halfWidth = 0.25
        }
    }
}
    `;

    const baked = bakeCableSceneUsdaSource(source);
    expect(baked.source.startsWith('#usda 1.0')).toBe(true);
    const stage = await UsdOpen(baked.source);
    const jointPrim = stage.GetPrimAtPath('/World/Scene/JointA');
    const pathPrim = stage.GetPrimAtPath('/World/Scene/CablePathA');

    const expectedTangent = tangentFromSphereToPoint(
      new Vector3(3.0, 0.0, 0.0),
      new Vector3(0.0, 0.0, 0.0),
      1.25,
      PLANE_NORMAL,
      false,
    ).a_sphere;

    expectVectorClose(getAttribute(jointPrim, 'localPos0'), expectedTangent);
    expectVectorClose(getAttribute(jointPrim, 'localPos1'), new Vector3(0.0, 0.0, 0.0));
    expect(getAttribute(jointPrim, 'restLength')).toBeCloseTo(expectedTangent.distanceTo(new Vector3(3.0, 0.0, 0.0)));

    const loadedSource = source.replace('custom double cablePath:halfWidth', `
      custom double cablePath:initialTension = 100
      custom double cablePath:initialStorageTension = 25
      custom double cablePath:stiffnessPerUnitLength = 1000
      custom double cablePath:halfWidth`);
    const loaded = await UsdOpen(bakeCableSceneUsdaSource(loadedSource).source);
    expect(getAttribute(loaded.GetPrimAtPath('/World/Scene/JointA'), 'restLength'))
      .toBeCloseTo(getAttribute(jointPrim, 'restLength') / 1.1, 9);

    expect(getAttribute(pathPrim, 'cablePath:initPolicy')).toBe('manual');
    expect(getAttribute(pathPrim, 'cablePath:storedMode')).toEqual(['manual', 'manual']);
    expect(getAttribute(pathPrim, 'cablePath:stored')).toEqual([0.0, 0.0]);
  });

  test('derives only stored entries marked auto under deriveMissing', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Xform "AnchorL"
        {
            double3 xformOp:translate = (-2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Circle "Wheel"
        {
            custom bool cable:linkable = 1
            double radius = 1
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "AnchorR"
        {
            double3 xformOp:translate = (2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointL"
        {
            custom rel physics:body0 = </World/Scene/AnchorL>
            custom rel physics:body1 = </World/Scene/Wheel>
        }

        def CableJoint "JointR"
        {
            custom rel physics:body0 = </World/Scene/Wheel>
            custom rel physics:body1 = </World/Scene/AnchorR>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1, 1]
            custom rel cablePath:joints = [</World/Scene/JointL>, </World/Scene/JointR>]
            custom token[] cablePath:linkTypes = ["attachment", "rolling", "attachment"]
            custom double[] cablePath:stored = [5, 999, 7]
            custom token[] cablePath:storedMode = ["manual", "auto", "manual"]
            custom token cablePath:initPolicy = "deriveMissing"
            custom double cablePath:halfWidth = 0.25
        }
    }
}
`;

    const baked = bakeCableSceneUsdaSource(source);
    const stage = await UsdOpen(baked.source);
    const pathPrim = stage.GetPrimAtPath('/World/Scene/CablePathA');
    const jointLPrim = stage.GetPrimAtPath('/World/Scene/JointL');
    const jointRPrim = stage.GetPrimAtPath('/World/Scene/JointR');

    const leftTangent = tangentFromPointToSphere(
      new Vector3(-2.0, 0.0, 0.0),
      new Vector3(0.0, 0.0, 0.0),
      1.25,
      PLANE_NORMAL,
      true,
    ).a_sphere;
    const rightTangent = tangentFromSphereToPoint(
      new Vector3(2.0, 0.0, 0.0),
      new Vector3(0.0, 0.0, 0.0),
      1.25,
      PLANE_NORMAL,
      true,
    ).a_sphere;
    const expectedStored = 1.25 * signedArcLengthOnWheel(
      leftTangent,
      rightTangent,
      new Vector3(0.0, 0.0, 0.0),
      1.0,
      true,
      PLANE_NORMAL,
      true,
    );

    expectVectorClose(getAttribute(jointLPrim, 'localPos1'), leftTangent);
    expectVectorClose(getAttribute(jointRPrim, 'localPos0'), rightTangent);
    const stored = getAttribute(pathPrim, 'cablePath:stored');
    expect(stored[0]).toBe(5);
    expect(stored[1]).toBeCloseTo(expectedStored);
    expect(stored[2]).toBe(7);
    expect(getAttribute(pathPrim, 'cablePath:initPolicy')).toBe('manual');
    expect(getAttribute(pathPrim, 'cablePath:storedMode')).toEqual(['manual', 'manual', 'manual']);
  });

  test('derives direct hybrid-to-rolling joints on the wheel perimeter', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Circle "Spool"
        {
            custom bool cable:linkable = 1
            double radius = 1
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Circle "Wheel"
        {
            double radius = 0.5
            double3 xformOp:translate = (3, 0, 0)
            vector3f physics:rotationAxis = (0, 1, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "Attach"
        {
            double3 xformOp:translate = (3, 0, 2)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointSpoolToWheel"
        {
            custom rel physics:body0 = </World/Scene/Spool>
            custom rel physics:body1 = </World/Scene/Wheel>
        }

        def CableJoint "JointWheelToAttach"
        {
            custom rel physics:body0 = </World/Scene/Wheel>
            custom rel physics:body1 = </World/Scene/Attach>
        }

        def Xform "CablePathD0" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 0, 1]
            custom rel cablePath:joints = [</World/Scene/JointSpoolToWheel>, </World/Scene/JointWheelToAttach>]
            custom token[] cablePath:linkTypes = ["hybrid", "rolling", "attachment"]
            custom double[] cablePath:stored = [1, 0, 0]
            custom token[] cablePath:storedMode = ["manual", "auto", "manual"]
            custom double cablePath:halfWidth = 0.1
            custom token cablePath:initPolicy = "deriveMissing"
        }
    }
}
`;

    const baked = bakeCableSceneUsdaSource(source);
    const stage = await UsdOpen(baked.source);
    const firstJoint = stage.GetPrimAtPath('/World/Scene/JointSpoolToWheel');
    const secondJoint = stage.GetPrimAtPath('/World/Scene/JointWheelToAttach');
    const pathPrim = stage.GetPrimAtPath('/World/Scene/CablePathD0');

    const wheelPos = new Vector3(3.0, 0.0, 0.0);
    const wheelPlaneNormal = new Vector3(0.0, 1.0, 0.0);
    const spoolTangent = tangentFromSphereToPoint(
      wheelPos,
      new Vector3(0.0, 0.0, 0.0),
      1.1,
      PLANE_NORMAL,
      false,
    ).a_sphere;
    const wheelTangent = tangentFromPointToSphere(
      new Vector3(0.0, 0.0, 0.0),
      wheelPos,
      0.6,
      wheelPlaneNormal,
      false,
    ).a_sphere;
    const attachTangent = tangentFromSphereToPoint(
      new Vector3(3.0, 0.0, 2.0),
      wheelPos,
      0.6,
      wheelPlaneNormal,
      false,
    ).a_sphere;
    const expectedStored = 0.6 * signedArcLengthOnWheel(
      wheelTangent,
      attachTangent,
      wheelPos,
      1.0,
      false,
      wheelPlaneNormal,
      true,
    );

    expectVectorClose(getAttribute(firstJoint, 'localPos0'), spoolTangent);
    expectVectorClose(getAttribute(firstJoint, 'localPos1'), wheelTangent.clone().subtract(wheelPos));
    expectVectorClose(getAttribute(secondJoint, 'localPos0'), attachTangent.clone().subtract(wheelPos));
    expect(getAttribute(firstJoint, 'localPos1')[0] ** 2 + getAttribute(firstJoint, 'localPos1')[2] ** 2)
      .toBeCloseTo(0.36);
    expect(getAttribute(pathPrim, 'cablePath:stored')[0]).toBe(1);
    expect(getAttribute(pathPrim, 'cablePath:stored')[1]).toBeCloseTo(expectedStored);
    expect(getAttribute(pathPrim, 'cablePath:stored')[1]).toBeGreaterThan(0);
  });

  test('uses stored line-layer radius when deriving hybrid endpoint tangents', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Circle "Spool"
        {
            custom bool cable:linkable = 1
            double radius = 1
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "Anchor"
        {
            double3 xformOp:translate = (5, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointA"
        {
            custom rel physics:body0 = </World/Scene/Spool>
            custom rel physics:body1 = </World/Scene/Anchor>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1]
            custom rel cablePath:joints = [</World/Scene/JointA>]
            custom token[] cablePath:linkTypes = ["hybrid", "attachment"]
            custom double[] cablePath:stored = [8, 0]
            custom token[] cablePath:storedMode = ["manual", "manual"]
            custom double cablePath:halfWidth = 0.1
            custom token cablePath:initPolicy = "deriveMissing"
        }
    }
}
`;

    const baked = bakeCableSceneUsdaSource(source);
    const stage = await UsdOpen(baked.source);
    const jointPrim = stage.GetPrimAtPath('/World/Scene/JointA');

    const expectedTangent = tangentFromSphereToPoint(
      new Vector3(5.0, 0.0, 0.0),
      new Vector3(0.0, 0.0, 0.0),
      1.3,
      PLANE_NORMAL,
      false,
    ).a_sphere;

    expectVectorClose(getAttribute(jointPrim, 'localPos0'), expectedTangent);
    expect(Math.hypot(...getAttribute(jointPrim, 'localPos0'))).toBeCloseTo(1.3);
    expect(getAttribute(jointPrim, 'restLength')).toBeCloseTo(
      expectedTangent.distanceTo(new Vector3(5.0, 0.0, 0.0))
    );
  });

  test('keeps rolling-to-rolling tangents in each offset wheel plane', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Circle "WheelA"
        {
            double radius = 0.1
            vector3f physics:rotationAxis = (1, 0, 0)
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Circle "WheelB"
        {
            double radius = 0.1
            vector3f physics:rotationAxis = (1, 0, 0)
            double3 xformOp:translate = (0.01, 0, 1)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointAB"
        {
            custom rel physics:body0 = </World/Scene/WheelA>
            custom rel physics:body1 = </World/Scene/WheelB>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1]
            custom rel cablePath:joints = [</World/Scene/JointAB>]
            custom token[] cablePath:linkTypes = ["rolling", "rolling"]
            custom token cablePath:initPolicy = "deriveMissing"
        }
    }
}
`;

    const baked = bakeCableSceneUsdaSource(source);
    const stage = await UsdOpen(baked.source);
    const jointPrim = stage.GetPrimAtPath('/World/Scene/JointAB');
    const localA = getAttribute(jointPrim, 'localPos0');
    const localB = getAttribute(jointPrim, 'localPos1');

    expect(localA[0]).toBeCloseTo(0.0);
    expect(localB[0]).toBeCloseTo(0.0);
    expect(Math.hypot(localA[1], localA[2])).toBeCloseTo(0.1);
    expect(Math.hypot(localB[1], localB[2])).toBeCloseTo(0.1);
  });

  test('can override authored cablePath:halfWidth while baking', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Xform "AnchorL"
        {
            double3 xformOp:translate = (-2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Circle "Wheel"
        {
            double radius = 1
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "AnchorR"
        {
            double3 xformOp:translate = (2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointL"
        {
            custom rel physics:body0 = </World/Scene/AnchorL>
            custom rel physics:body1 = </World/Scene/Wheel>
        }

        def CableJoint "JointR"
        {
            custom rel physics:body0 = </World/Scene/Wheel>
            custom rel physics:body1 = </World/Scene/AnchorR>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1, 1]
            custom rel cablePath:joints = [</World/Scene/JointL>, </World/Scene/JointR>]
            custom token[] cablePath:linkTypes = ["attachment", "rolling", "attachment"]
            custom token[] cablePath:storedMode = ["manual", "auto", "manual"]
            custom double[] cablePath:stored = [0, 0, 0]
            custom double cablePath:halfWidth = 0.25
        }
    }
}
`;

    const defaultBaked = bakeCableSceneUsdaSource(source);
    const overrideBaked = bakeCableSceneUsdaSource(source, { cablePathHalfWidthOverride: 0.0 });
    const defaultStage = await UsdOpen(defaultBaked.source);
    const overrideStage = await UsdOpen(overrideBaked.source);
    const defaultPath = defaultStage.GetPrimAtPath('/World/Scene/CablePathA');
    const overridePath = overrideStage.GetPrimAtPath('/World/Scene/CablePathA');

    expect(getAttribute(overridePath, 'cablePath:halfWidth')).toBe(0.0);
    expect(getAttribute(overridePath, 'cablePath:stored')[1]).toBeLessThan(
      getAttribute(defaultPath, 'cablePath:stored')[1]
    );
  });

  test('deriveAll overwrites authored joint values and derivable stored values', async () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Xform "AnchorL"
        {
            double3 xformOp:translate = (-2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Circle "Wheel"
        {
            custom bool cable:linkable = 1
            double radius = 1
            double3 xformOp:translate = (0, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "AnchorR"
        {
            double3 xformOp:translate = (2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointL"
        {
            custom point3d localPos0 = (9, 9, 9)
            custom point3d localPos1 = (8, 8, 8)
            custom rel physics:body0 = </World/Scene/AnchorL>
            custom rel physics:body1 = </World/Scene/Wheel>
            custom double restLength = 123
        }

        def CableJoint "JointR"
        {
            custom point3d localPos0 = (7, 7, 7)
            custom point3d localPos1 = (6, 6, 6)
            custom rel physics:body0 = </World/Scene/Wheel>
            custom rel physics:body1 = </World/Scene/AnchorR>
            custom double restLength = 456
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1, 1]
            custom rel cablePath:joints = [</World/Scene/JointL>, </World/Scene/JointR>]
            custom token[] cablePath:linkTypes = ["attachment", "rolling", "attachment"]
            custom double[] cablePath:stored = [5, 999, 7]
            custom token cablePath:initPolicy = "deriveAll"
            custom double cablePath:halfWidth = 0.25
        }
    }
}
`;

    const baked = bakeCableSceneUsdaSource(source);
    const stage = await UsdOpen(baked.source);
    const jointLPrim = stage.GetPrimAtPath('/World/Scene/JointL');
    const pathPrim = stage.GetPrimAtPath('/World/Scene/CablePathA');

    expect(getAttribute(jointLPrim, 'localPos0')).not.toEqual([9, 9, 9]);
    expect(getAttribute(jointLPrim, 'restLength')).not.toBe(123);
    expect(getAttribute(pathPrim, 'cablePath:stored')[0]).toBe(5);
    expect(getAttribute(pathPrim, 'cablePath:stored')[1]).not.toBe(999);
    expect(getAttribute(pathPrim, 'cablePath:stored')[2]).toBe(7);
  });

  test('manual init policy rejects missing authored values', () => {
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Xform "AnchorL"
        {
            double3 xformOp:translate = (-2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Xform "AnchorR"
        {
            double3 xformOp:translate = (2, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "JointA"
        {
            custom rel physics:body0 = </World/Scene/AnchorL>
            custom rel physics:body1 = </World/Scene/AnchorR>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1]
            custom rel cablePath:joints = [</World/Scene/JointA>]
            custom token[] cablePath:linkTypes = ["attachment", "attachment"]
            custom token cablePath:initPolicy = "manual"
            custom double[] cablePath:stored = [0, 0]
        }
    }
}
`;

    expect(() => bakeCableSceneUsdaSource(source)).toThrow(/manual/);
  });

  async function bakeSwivel(route) {
    const metres = mm => mm.map(x => x / 1000);
    const entry = metres(route.entry_mm);
    const axis = route.entry_axis;
    const feed = entry.map((x, i) => x - 0.2 * axis[i]);
    const source = `#usda 1.0

def Xform "World"
{
    def Xform "Scene"
    {
        def Xform "Feed"
        {
            double3 xformOp:translate = (${feed})
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Circle "Pulley"
        {
            token[] ecs:tags = ["SwivelPulley"]
            double radius = ${route.radius_mm / 1000}
            double3 xformOp:translate = (${entry})
            uniform token[] xformOpOrder = ["xformOp:translate"]
            custom vector3d swivel:axis = (${axis})
        }

        def Xform "Attach"
        {
            double3 xformOp:translate = (${metres(route.attachment_mm)})
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def CableJoint "Joint0"
        {
            custom rel physics:body0 = </World/Scene/Feed>
            custom rel physics:body1 = </World/Scene/Pulley>
        }

        def CableJoint "Joint1"
        {
            custom rel physics:body0 = </World/Scene/Pulley>
            custom rel physics:body1 = </World/Scene/Attach>
        }

        def Xform "CablePathA" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [0, 1, 0]
            custom rel cablePath:joints = [</World/Scene/Joint0>, </World/Scene/Joint1>]
            custom token[] cablePath:linkTypes = ["attachment", "rolling", "attachment"]
            custom double[] cablePath:stored = [0, 0, 0]
        }
    }
}
`;
    const stage = await UsdOpen(bakeCableSceneUsdaSource(source).source);
    return (path, name) => getAttribute(stage.GetPrimAtPath(`/World/Scene/${path}`), name);
  }

  const swivelRoutes = require('../../fixtures/kinematics/swivel_routes.json');
  test.each(swivelRoutes)('swivel route: $case', async route => {
    const get = await bakeSwivel(route);
    const center = route.center_mm.map(x => x / 1000);
    const entry = route.entry_mm.map(x => x / 1000);
    for (let i = 0; i < 3; i++) {
      expect(get('Pulley', 'swivel:center')[i]).toBeCloseTo(center[i], 11);
      expect(get('Joint0', 'localPos1')[i]).toBeCloseTo(entry[i] - center[i], 11);
      expect(get('Joint1', 'localPos0')[i]).toBeCloseTo(route.exit_mm[i] / 1000 - center[i], 11);
    }
    expect(get('Joint0', 'restLength')).toBeCloseTo(0.2, 12);
    expect(get('Joint1', 'restLength')).toBeCloseTo(route.span_mm / 1000, 11);
    expect(get('CablePathA', 'cablePath:stored')[1]).toBeCloseTo(route.wrap_mm / 1000, 11);
  });
  const machine = require('../../fixtures/kinematics/copacabana_plane_a.json');
  const poses = require('node:fs').readFileSync(
    'tests/fixtures/kinematics/rigid_poses.csv', 'utf8',
  ).trim().split('\n').slice(1).map(row => {
    const values = row.split(',').map(Number);
    return { xyz_mm: values.slice(0, 3), relative_payout_mm: values.slice(3) };
  });
  test.each(poses)('COPacabana routed lengths at $xyz_mm', async pose => {
    for (const [i, entry] of machine.entry_mm.entries()) {
      const get = await bakeSwivel({
        entry_mm: entry, entry_axis: machine.entry_axis[i], radius_mm: machine.pulley_radius_mm[i],
        attachment_mm: machine.attachment_mm[i].map((x, j) => x + pose.xyz_mm[j]),
      });
      const routedMm = 1000 * (get('Joint1', 'restLength') + get('CablePathA', 'cablePath:stored')[1]);
      expect(routedMm - machine.home_routed_mm[i]).toBeCloseTo(pose.relative_payout_mm[i], 7);
    }
  });
});

test.each(['hp3', 'hp5'])('%s derives tight spans with and without layering', name => {
  const source = require('node:fs').readFileSync(`public/usd_scenes/${name}.usda`, 'utf8');
  for (const options of [{}, { cablePathHalfWidthOverride: 0, deriveAll: true }]) {
    const baked = bakeCableSceneUsdaSource(source, options);
    for (const path of baked.resolvedPaths) {
      for (const joint of path.jointResults) {
        expect(joint.restLength).toBeCloseTo(joint.world0.distanceTo(joint.world1), 12);
      }
    }
  }
});

test('cablePath:seriesCompliance accounts for L3 deflection in initialTension baking and rejects negative values', () => {
  const mkScene = (seriesCompliance) => `#usda 1.0
def Xform "World" {
  def Xform "A" {
    double3 xformOp:translate = (0, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
  }
  def Xform "B" {
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
  }
  def CableJoint "J0" {
    rel physics:body0 = </World/A>
    rel physics:body1 = </World/B>
  }
  def CablePath "P0" {
    rel cablePath:joints = [</World/J0>]
    token[] cablePath:linkTypes = ["attachment", "attachment"]
    bool[] cablePath:clockwise = [0, 0]
    double cablePath:stiffnessPerUnitLength = 1000000000.0
    double cablePath:initialTension = 20.0
    double cablePath:seriesCompliance = ${seriesCompliance}
  }
}`;
  const baked = bakeCableSceneUsdaSource(mkScene(0.001));
  // Span 2.0 m, EA = 1e9 N (rope stretch ~ 4e-8 m), seriesCompliance = 0.001 m/N at 20 N -> 0.02 m L3 deflection.
  expect(baked.resolvedPaths[0].jointResults[0].restLength).toBeCloseTo(1.98, 6);
  expect(() => bakeCableSceneUsdaSource(mkScene(-0.001))).toThrow(/seriesCompliance/);
});
