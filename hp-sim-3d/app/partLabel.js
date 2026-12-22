import { PositionComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { CableJointComponent, CablePathComponent } from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { MAX_DRAPE_POINTS } from '../../src/js/cable_joints_3d/cable_drape.js';
import { SpoolStateComponent } from './hangprinter_spools.js';
import { InputSystem } from './hangprinter_input.js';
import { FULL_STEPS_PER_SLIP } from './motor-diagnostics.js';
import { StepperMotorComponent } from './hangprinter_stepper_motor.js';

const LINE_REACH_PX = 7;
const TEXT_INTERVAL_MS = 120;
const SKIP_CHECK_MS = 250;
const SKIP_SHOWN_MS = 4000;

export function jointTension(joint) {
  return Math.max(0, joint?.constraintForceMagnitude || 0, joint?.transferredConstraintForceMagnitude || 0);
}

export function formatTension(newtons) {
  return newtons < .05 ? 'slack' : `${newtons < 10 ? newtons.toFixed(1) : Math.round(newtons)} N`;
}

// Distance in pixels from a point to a segment on the screen.
export function distanceToSegment(px, py, a, b) {
  const dx = b.x - a.x, dy = b.y - a.y;
  const along = Math.max(0, Math.min(1, ((px - a.x) * dx + (py - a.y) * dy) / (dx * dx + dy * dy || 1)));
  return Math.hypot(px - a.x - along * dx, py - a.y - along * dy);
}

const infoOf = (world, id) => world.getComponent(id, SceneEntityInfoComponent);

// The axis letter the user knows from the firmware, else the scene's name.
export function lineName(world, pathId) {
  const joints = world.getComponent(pathId, CablePathComponent)?.jointEntities ?? [];
  for (const [joint, end] of [[joints[0], 'entityA'], [joints.at(-1), 'entityB']]) {
    const axis = world.getComponent(world.getComponent(joint, CableJointComponent)?.[end], SpoolStateComponent)?.axis;
    if (axis) return `Line ${String(axis).toUpperCase()}`;
  }
  return infoOf(world, pathId)?.name ?? 'Line';
}

export function partName(world, id) {
  const axis = world.getComponent(id, SpoolStateComponent)?.axis;
  if (axis) return `Winch ${String(axis).toUpperCase()}`;
  const tags = infoOf(world, id)?.tags ?? [];
  return tags.includes('Anchor') ? 'Anchor' : 'Tool frame';
}

// Names what is under the pointer and shows the force in it. The same label
// shows how hard a drag is pulling, and which winch just skipped steps.
export function bindPartLabel({ document, world, dom, now = () => performance.now() }) {
  const canvas = dom.canvas;
  if (!canvas?.parentElement) return null;
  const add = className => {
    const el = document.createElement('div');
    el.className = `sim-part-label ${className}`;
    el.hidden = true;
    canvas.parentElement.append(el);
    return el;
  };
  const label = add('');
  const skips = new Map();
  const span = new Float32Array(3 * MAX_DRAPE_POINTS);
  let from, to;
  const inputs = () => world.systems.find(system => system instanceof InputSystem);
  let pointer = null, force = null, subject = null, lastText = 0, lastSkipCheck = 0, generation;

  function project(renderer, pos) {
    const v = renderer.camera.position.clone().set(pos.x, pos.y, pos.z).project(renderer.camera);
    return v.z > 1 ? null : { x: (v.x + 1) / 2 * canvas.clientWidth, y: (1 - v.y) / 2 * canvas.clientHeight };
  }

  // The visible part of a segment on the screen. Lines often run past the camera.
  function projectSegment(renderer, a, b) {
    const camera = renderer.camera;
    camera.matrixWorldInverse.copy(camera.matrixWorld).invert();
    from.fromArray(span, a * 3).applyMatrix4(camera.matrixWorldInverse);
    to.fromArray(span, b * 3).applyMatrix4(camera.matrixWorldInverse);
    const near = -camera.near;
    if (from.z > near && to.z > near) return false;
    if (from.z > near) from.lerp(to, (near - from.z) / (to.z - from.z));
    else if (to.z > near) to.lerp(from, (near - to.z) / (from.z - to.z));
    for (const v of [from, to]) {
      v.applyMatrix4(camera.projectionMatrix);
      v.set((v.x + 1) / 2 * canvas.clientWidth, (1 - v.y) / 2 * canvas.clientHeight, 0);
    }
    return true;
  }

  function lineAt(renderer, scene, x, y) {
    from ??= renderer.camera.position.clone();
    to ??= from.clone();
    let best = null;
    for (const path of scene.query([CablePathComponent])) {
      if (path === inputs()?.grabSpring?.pathE) continue;
      for (const id of scene.getComponent(path, CablePathComponent).jointEntities ?? []) {
        const joint = scene.getComponent(id, CableJointComponent);
        const points = joint ? renderer.writeSpan(scene, joint, span) : 0;
        for (let i = 1; i < points; ++i) {
          if (!projectSegment(renderer, i - 1, i)) continue;
          const distance = distanceToSegment(x, y, from, to);
          if (distance <= (best?.distance ?? LINE_REACH_PX)) best = { path, joint, distance };
        }
      }
    }
    return best;
  }

  function place(el, x, y) {
    // Stay inside the frame, and clear of the pointer itself.
    const flip = x + 24 + el.offsetWidth > canvas.clientWidth;
    el.style.transform = `translate(${Math.round(flip ? x - 14 - el.offsetWidth : x + 16)}px, ${Math.round(Math.max(4, y - 14 - el.offsetHeight))}px)`;
  }

  function highlight(renderer, path) {
    if (renderer.highlightedPath === path) return;
    renderer.highlightedPath = path;
    renderer.requestRender();
  }

  function hide(renderer = world.getResource('renderSystem')) {
    label.hidden = true;
    subject = force = null;
    if (renderer) highlight(renderer, null);
  }

  function show(key, name, tension, hint = '') {
    const fresh = subject !== key;
    if (fresh) { subject = key; force = tension; }
    // Solver forces vary from step to step. Show the level, not the noise.
    else if (tension != null) force += (tension - force) * .1;
    label.hidden = false;
    const time = now();
    if (fresh || time - lastText >= TEXT_INTERVAL_MS) {
      lastText = time;
      label.textContent = [name, force == null ? '' : formatTension(force), hint].filter(Boolean).join(' · ');
    }
    place(label, pointer.x, pointer.y);
  }

  function updatePointer(renderer) {
    if (!pointer) return;
    const input = inputs(), scene = renderer.replayWorld ?? world;
    if (input?.grabSpring) {
      highlight(renderer, null);
      canvas.style.cursor = 'grabbing';
      const joint = world.getComponent(input.grabSpring.jointE, CableJointComponent);
      show(input.grabSpring.jointE, 'Pull', jointTension(joint));
      return;
    }
    const busy = input?.isOrbiting || input?.isPanning || input?.pinchActive;
    if (busy || pointer.touch || renderer.measureEnabled || renderer.positionTraceEnabled || input?.interactionMode === 'pan') {
      canvas.style.cursor = busy ? 'grabbing' : '';
      hide(renderer);
      return;
    }
    const grab = input?.findGrabTarget?.(pointer.clientX, pointer.clientY);
    const line = lineAt(renderer, scene, pointer.x, pointer.y);
    // A line under the pointer is exact. A part has a generous reach.
    if (line && !(grab && grab.onPart)) {
      canvas.style.cursor = grab ? 'grab' : '';
      highlight(renderer, line.path);
      show(line.joint, lineName(scene, line.path), jointTension(line.joint), grab ? 'drag to pull' : '');
    } else if (grab) {
      canvas.style.cursor = 'grab';
      highlight(renderer, null);
      show(`part${grab.entity}`, partName(world, grab.entity), null, 'drag to pull');
    } else {
      canvas.style.cursor = '';
      const part = renderer.resolvePositionTracePoint?.(scene, pointer.clientX, pointer.clientY)?.entityId;
      if (part != null && scene.getComponent(part, SpoolStateComponent)?.axis) {
        highlight(renderer, null);
        const skipped = Math.max(0, Math.round(world.getComponent(part, StepperMotorComponent)?.missedSteps || 0)) * FULL_STEPS_PER_SLIP;
        show(`part${part}`, partName(scene, part), null, skipped ? `skipped ${skipped} steps in all` : '');
      } else hide(renderer);
    }
  }

  // A skipped step is why a print fails. Say which winch, where it happens.
  function updateSkips(renderer) {
    const time = now();
    const current = world.getResource('sceneGeneration');
    if (current !== generation) {
      generation = current;
      for (const skip of skips.values()) skip.el.remove();
      skips.clear();
    }
    if (time - lastSkipCheck >= SKIP_CHECK_MS) {
      lastSkipCheck = time;
      for (const id of world.query([StepperMotorComponent, SpoolStateComponent, PositionComponent])) {
        const count = Math.max(0, Math.round(world.getComponent(id, StepperMotorComponent).missedSteps || 0));
        const skip = skips.get(id);
        if (!skip) { skips.set(id, { count, before: count, until: 0, el: add('sim-part-label--skip') }); continue; }
        if (count > skip.count) {
          if (time > skip.until) skip.before = skip.count;
          skip.until = time + SKIP_SHOWN_MS;
          skip.el.textContent = `${partName(world, id)} skipped ${(count - skip.before) * FULL_STEPS_PER_SLIP} steps`;
        }
        skip.count = count;
      }
    }
    for (const [id, skip] of skips) {
      const pos = time < skip.until && !renderer.replayWorld ? world.getComponent(id, PositionComponent)?.pos : null;
      const at = pos && project(renderer, pos);
      skip.el.hidden = !at;
      // A winch outside the frame reports from the nearest edge.
      if (at) place(skip.el, Math.max(8, Math.min(canvas.clientWidth - 8, at.x)), Math.max(40, Math.min(canvas.clientHeight - 8, at.y)));
    }
  }

  function update() {
    const renderer = world.getResource('renderSystem');
    if (!renderer?.camera) return;
    updatePointer(renderer);
    updateSkips(renderer);
  }

  const track = event => {
    const rect = canvas.getBoundingClientRect();
    const input = inputs();
    if (event.target !== canvas && !input?.grabSpring) return;
    pointer = {
      clientX: event.clientX, clientY: event.clientY,
      x: event.clientX - rect.left, y: event.clientY - rect.top, touch: event.pointerType === 'touch',
    };
    const renderer = world.getResource('renderSystem');
    if (!renderer?.camera) return;
    updatePointer(renderer);
  };
  const leave = () => {
    if (inputs()?.grabSpring) return;
    pointer = null;
    canvas.style.cursor = '';
    hide();
  };
  // After the input system's own listeners, so its state is current.
  document.addEventListener('pointermove', track);
  document.addEventListener('pointerdown', track);
  document.addEventListener('pointerup', event => {
    if (event.pointerType === 'touch') leave();
    else if (event.target === canvas) track(event);
  });
  canvas.addEventListener('pointerleave', leave);
  return { update };
}
