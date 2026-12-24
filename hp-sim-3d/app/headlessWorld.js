import { PrintContact } from './printContact.js';
import { RustPhysicsEngine } from '../../src/js/cable_joints_3d/rust_physics_engine.js';
import { setPhysicsSubsteps } from './physics-substeps.js';
import { World } from '../../src/js/cable_joints_3d/ecs.js';
import { OpenText } from '../../src/js/usd/stage.js';
import { bakeCableSceneUsdaSource } from '../../src/js/usd/cable_scene_baker.js';
import { parseStage, readMachineSceneSpec, validateMachineSceneSpec, buildEntityPlan, applyEntityPlan } from './scene/machineScenePipeline.js';
import { registerSimulationSystems } from './simulationSystems.js';
import { RemoteSpoolSystem } from './remoteSpoolSystem.js';
import { setLineLayeringFeatureFlags } from './line-layering-flags.js';
import { setClosedLoopMotorFeatureFlags } from './closed-loop-flags.js';
import { setClosedLoopServoSpeedup } from './servo-tracking.js';
import { setKinematicMotorMode } from './hangprinter_runtime.js';
import { PerformanceMonitor } from './performance-monitor.js';

// The same scene construction and system order used by the production app.
// `closedLoopServoSpeedup`: see servo-tracking.js (1: the scene's servo drives,
// Infinity, the default: perfect tracking).
export function createHeadlessWorld(sceneText, { lineLayeringEnabled = true, closedLoopMotorsEnabled = false, closedLoopServoSpeedup = Infinity, kinematicMotors = false, physicsSubsteps = undefined, profiling = {}, cableSolverBackend = undefined,
  printContact = false, scenePrimPath, requireRrfTimestep = true, baked = false } = {}) {
  const sceneName = sceneText.match(/defaultPrim\s*=\s*"([^"]+)"/)?.[1];
  if (!sceneName && !scenePrimPath) throw new Error('Scene has no defaultPrim');
  // Match the browser bake: changing only runtime flags leaves layered initial
  // lengths in a supposedly unlayered world. Baking without layers derives every
  // rest length anew, so a scene with slack lines comes `baked` already.
  const bakedScene = baked ? sceneText : bakeCableSceneUsdaSource(sceneText, lineLayeringEnabled
    ? {} : { cablePathHalfWidthOverride: 0, deriveAll: true }).source;
  const checked = validateMachineSceneSpec(readMachineSceneSpec(parseStage(OpenText(bakedScene)), scenePrimPath ?? `/World/${sceneName}`));
  if (!checked.valid) throw new Error(checked.warnings.join('\n'));
  const world = new World();
  world.setResource('performanceMonitor', new PerformanceMonitor(profiling));
  applyEntityPlan(world, buildEntityPlan(checked));
  setLineLayeringFeatureFlags(world, lineLayeringEnabled);
  setClosedLoopMotorFeatureFlags(world, closedLoopMotorsEnabled);
  setClosedLoopServoSpeedup(world, closedLoopServoSpeedup);
  if (physicsSubsteps !== undefined) setPhysicsSubsteps(world, physicsSubsteps);
  registerSimulationSystems(world, { cableSolverBackend });
  setKinematicMotorMode(world, kinematicMotors);
  if (printContact && !kinematicMotors) {
    if (world.getResource('cableSolverBackend') instanceof RustPhysicsEngine) {
      world.setResource('printContact', new PrintContact(world, printContact.bead, printContact.material));
    } else {
      console.warn('hp-sim-3d: printContact requires RustPhysicsEngine; skipping contact installation.');
    }
  }
  const remote = world.systems.find(system => system instanceof RemoteSpoolSystem);
  remote._ensureAxisMapping(world);
  const dt = world.getResource('dt');
  if (requireRrfTimestep && dt !== .002) throw new Error('RRF requires 0.002 s physics steps');
  return { world, remote, dt, bakedScene };
}
