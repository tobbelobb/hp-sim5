import { bakeCableSceneUsdaSource } from '../../../../src/js/usd/cable_scene_baker.js';
import { createSpoolTrace } from '../../../../autocal/control/primitives/spool_trace.mjs';

function traceCase(force, response) {
  const { trace, record } = createSpoolTrace([40]);
  record(`M569.4 P40 T${force}`, response, 0);
  record('M569.3 P40', '0.0, ', 1);
  return { requested_n: force, driver_reply: response, recorded_n: trace.forces_n[0][0] };
}

// Two 1 m legs, one freely traversed contact, EA 1 GN and total C_path 1 mm/N.
// With one common 20 N tension, each leg's rest length includes 0.01 m L3 offset.
function bakeRestLengths(firstRest) {
  const scene = `#usda 1.0
def Xform "World" {
  def Xform "A" {
    double3 xformOp:translate = (0, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
  }
  def Xform "Guide" {
    double3 xformOp:translate = (1, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
  }
  def Xform "B" {
    double3 xformOp:translate = (2, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
  }
  def CableJoint "J0" {
    rel physics:body0 = </World/A>
    rel physics:body1 = </World/Guide>
    ${firstRest === null ? '' : `custom double restLength = ${firstRest}`}
  }
  def CableJoint "J1" {
    rel physics:body0 = </World/Guide>
    rel physics:body1 = </World/B>
  }
  def CablePath "P" {
    rel cablePath:joints = [</World/J0>, </World/J1>]
    token[] cablePath:linkTypes = ["attachment", "pinhole", "attachment"]
    bool[] cablePath:clockwise = [0, 0, 0]
    double cablePath:stiffnessPerUnitLength = 1000000000
    double cablePath:initialTension = 20
    double cablePath:seriesCompliance = 0.001
  }
}`;
  return bakeCableSceneUsdaSource(scene).resolvedPaths[0].jointResults.map(joint => joint.restLength);
}

const derived = bakeRestLengths(null);
console.log(JSON.stringify({
  trace: [
    traceCase(-2.5, '0.075000 Nm, '),
    traceCase(0.0005, 'pos_mode, '),
    traceCase(4, 'Error: driver not available'),
    traceCase(4, '0.120000 Nm, '),
  ],
  three_body_home_rest_m: {
    all_derived: derived,
    first_explicit_same_value: bakeRestLengths(derived[0]),
  },
}, null, 2));
