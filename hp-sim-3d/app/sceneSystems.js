import Vector3 from '../../src/js/cable_joints_3d/vector3.js';
import { InputSystem } from './hangprinter_input.js';
import { ExtruderSystem } from './hangprinter_extruder.js';
import { RenderSystem3D } from '../../src/js/cable_joints_3d/render_system_3d.js';
import { registerSimulationSystems } from './simulationSystems.js';

const DEFAULT_PLANE_NORMAL = new Vector3(0, 0, 1);

export function registerSceneSystems(world, { canvas, mode = '3d' } = {}) {
  if (mode !== '3d') throw new Error(`registerSceneSystems: unsupported mode "${mode}"`);

  const existingRenderSystem = world.getResource('renderSystem');
  if (world.systems.length === 0) {
    const inputSys = new InputSystem(canvas, world, document.getElementById('pauseBtn'));
    inputSys.scaleMultiplier = 1.1;
    inputSys.viewOffsetX = 0.0;
    inputSys.viewOffsetY = 0.0;
    world.registerSystem(inputSys);
    registerSimulationSystems(world);

    const renderSystem = new RenderSystem3D(canvas, {
      planeNormal: DEFAULT_PLANE_NORMAL,
      targetX: 0.0,
      targetY: 0.0,
      cameraZ: 2.2 / Math.max(0.02, inputSys.scaleMultiplier),
      initialOrbitAzimuth: -Math.PI * 0.25,
      initialOrbitPolar: 1.05,
      controlsEnabled: false,
      renderOnSimulationStep: false,
    });
    renderSystem.setViewTransform?.({ scaleMultiplier: inputSys.scaleMultiplier, offsetX: 0.0, offsetY: 0.0 });
    world.setResource('renderSystem', renderSystem);
  } else if (existingRenderSystem instanceof RenderSystem3D) {
    existingRenderSystem.setCanvasSize(canvas.clientWidth, canvas.clientHeight);
  }

  world.systems.find((system) => system instanceof ExtruderSystem)?.update?.(world, 0);
  const renderSystem = world.getResource('renderSystem');
  if (renderSystem instanceof RenderSystem3D) renderSystem.update?.(world, 0);
}
