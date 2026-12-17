import Vector3 from '../../src/js/cable_joints_3d/vector3.js';
import {
  PositionComponent,
  RadiusComponent,
  VelocityComponent,
  PrevFinalPosComponent,
  RenderableComponent,
} from '../../src/js/cable_joints_3d/ecs.js';
import {
  CableLinkComponent,
  CableJointComponent,
  CablePathComponent,
} from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { SpoolTagComponent } from './hangprinter_spools.js';

const DEFAULT_PLANE_NORMAL = new Vector3(0.0, 0.0, 1.0);
// Match the old cord's initial spring rate: EA=100 N over 0.1 m.
// Keep that rate as it stretches, rather than approaching a 100 N ceiling.
export const GRAB_SPRING_STIFFNESS = 1000.0; // N/m
const GRAB_REST_LENGTH = 0.1;

const TOUCH_OVERRIDE_TARGETS = [
  ['body', 'touchAction', 'none'],
  ['body', 'overflow', 'hidden'],
  ['body', 'overscrollBehavior', 'none'],
  ['documentElement', 'touchAction', 'none'],
  ['documentElement', 'overscrollBehavior', 'none'],
];

export function updateGrabSpring(world, { jointE, pathE, ptrE }) {
  const joint = world.getComponent(jointE, CableJointComponent);
  const path = world.getComponent(pathE, CablePathComponent);
  const pointer = world.getComponent(ptrE, PositionComponent)?.pos;
  if (!joint || !path || !pointer) return;
  const length = joint.attachmentPointA_world.distanceTo(pointer);
  // The cable solver uses k = EA / current span length. Adapt only this
  // temporary grab path so the hand behaves as a linear, compliant spring.
  const ea = GRAB_SPRING_STIFFNESS * Math.max(GRAB_REST_LENGTH, length);
  path.stiffnessPerUnitLength = ea;
  path.compliancePerUnitLength = 1 / ea;
}

export function getViewPlaneMetrics(canvas, world, scaleMultiplier) {
  const renderSystem = world.getResource('renderSystem');
  const metrics = renderSystem?.getViewPlaneMetrics?.(scaleMultiplier);
  if (metrics && Number.isFinite(metrics.worldUnitsPerPixel) && metrics.worldUnitsPerPixel > 0) {
    return {
      right: new Vector3(metrics.right?.x ?? 1.0, metrics.right?.y ?? 0.0, metrics.right?.z ?? 0.0),
      up: new Vector3(metrics.up?.x ?? 0.0, metrics.up?.y ?? 1.0, metrics.up?.z ?? 0.0),
      worldUnitsPerPixel: metrics.worldUnitsPerPixel,
      target: metrics.target,
    };
  }
  const simHeight = world.getResource('simHeight');
  const baseScale = canvas && Number.isFinite(simHeight) && simHeight > 0 ? canvas.height / simHeight : 0;
  return {
    right: new Vector3(1.0, 0.0, 0.0),
    up: new Vector3(0.0, 1.0, 0.0),
    worldUnitsPerPixel: baseScale > 0 && scaleMultiplier > 0 ? 1.0 / (baseScale * scaleMultiplier) : 0.0,
  };
}

export function clientToCanvasPixels(canvas, clientX, clientY) {
  const rect = canvas?.getBoundingClientRect?.();
  if (!rect || rect.width <= 0 || rect.height <= 0) return null;
  return {
    x: (clientX - rect.left) * (canvas.width / rect.width),
    y: (clientY - rect.top) * (canvas.height / rect.height),
  };
}

export function computeViewPlaneShift(canvas, world, prevScale, prevX, prevY, nextX, nextY, nextScale = prevScale) {
  const offsetAt = (x, y, scale) => {
    const m = getViewPlaneMetrics(canvas, world, scale);
    const px = m.worldUnitsPerPixel > 0 ? clientToCanvasPixels(canvas, x, y) : null;
    if (!px) return null;
    return m.right.clone().scale((px.x - canvas.width / 2) * m.worldUnitsPerPixel)
      .add(m.up.clone().scale((canvas.height / 2 - px.y) * m.worldUnitsPerPixel));
  };
  const prevOffset = offsetAt(prevX, prevY, prevScale);
  const nextOffset = offsetAt(nextX, nextY, nextScale);
  return prevOffset && nextOffset ? prevOffset.subtract(nextOffset) : null;
}

function tryPointerCapture(canvas, method, pointerId) {
  if (pointerId == null || typeof canvas?.[method] !== 'function') return;
  try {
    canvas[method](pointerId);
  } catch {
    // Ignore browsers that disallow capture/release here.
  }
}

export class InputSystem {
  runInPause = true;

  constructor(canvas, world, pauseBtn) {
    this.canvas = canvas;
    this.world = world;
    this.pauseBtn = pauseBtn;
    this.grabSpring = null;
    this.scaleMultiplier = 1.0;
    this.viewOffsetX = 0.0;
    this.viewOffsetY = 0.0;
    this.viewOffsetZ = 0.0;
    this.interactionMode = 'select';
    this.isPanning = false;
    this.panPointerId = null;
    this.panLastX = 0;
    this.panLastY = 0;
    this.isOrbiting = false;
    this.orbitPointerId = null;
    this.orbitLastX = 0;
    this.orbitLastY = 0;
    this.onViewChange = null;
    this.grabPlanePoint = null;
    this.grabPlaneNormal = null;
    this.touchActionBeforeGrab = null;
    this.activeGrabPointerId = null;
    this.scrollBlockerAttached = false;
    this.activePointers = new Map();
    this.pinchActive = false;
    this.pinchLastDistance = 0;
    this.pinchLastCenterX = 0;
    this.pinchLastCenterY = 0;
    this.globalTouchOverrides = null;

    this.canvas.setAttribute('tabindex', '0');
    this.canvas.style.outline = 'none';

    this.preventScrollDuringGrab = (event) => {
      if (this.activeGrabPointerId !== null && event.cancelable) event.preventDefault();
    };
    document.addEventListener('pointerdown', (e) => this.handlePointerDown(e));
    document.addEventListener('pointerup', (e) => this.handlePointerUp(e));
    document.addEventListener('pointercancel', (e) => this.handlePointerCancel(e));
    document.addEventListener('pointermove', (e) => this.handlePointerMove(e));
  }

  getRenderSystem() {
    return this.world.getResource('renderSystem') || null;
  }

  setInteractionMode(mode) {
    this.interactionMode = mode === 'pan' ? 'pan' : 'select';
    if (this.interactionMode !== 'pan') this.cancelPan();
    else this.cancelOrbit();
  }

  setViewTransform({ scaleMultiplier, offsetX, offsetY, offsetZ }) {
    if (typeof scaleMultiplier === 'number') this.scaleMultiplier = scaleMultiplier;
    if (typeof offsetX === 'number') this.viewOffsetX = offsetX;
    if (typeof offsetY === 'number') this.viewOffsetY = offsetY;
    if (typeof offsetZ === 'number') this.viewOffsetZ = offsetZ;
  }

  setViewChangeListener(listener) {
    this.onViewChange = typeof listener === 'function' ? listener : null;
  }

  getViewPlaneMetrics(scaleMultiplier = this.scaleMultiplier) {
    return getViewPlaneMetrics(this.canvas, this.world, scaleMultiplier);
  }

  computeViewPlaneShift(prevX, prevY, nextX, nextY, nextScale = this.scaleMultiplier) {
    return computeViewPlaneShift(this.canvas, this.world, this.scaleMultiplier, prevX, prevY, nextX, nextY, nextScale);
  }

  projectClientToSim(clientX, clientY) {
    const projected = this.getRenderSystem()?.projectClientToSim?.(clientX, clientY);
    if (projected && Number.isFinite(projected.x) && Number.isFinite(projected.y)) {
      return { x: projected.x, y: projected.y };
    }
    const pixel = clientToCanvasPixels(this.canvas, clientX, clientY);
    if (!pixel) return { x: Number.NaN, y: Number.NaN };
    const scale = (this.canvas.height / this.world.getResource('simHeight')) * this.scaleMultiplier;
    return {
      x: (pixel.x - this.canvas.width / 2) / scale + this.viewOffsetX,
      y: (this.canvas.height / 2 - pixel.y) / scale + this.viewOffsetY,
    };
  }

  getCameraPlaneNormal() {
    const n = this.getRenderSystem()?.getCameraPlaneNormal?.();
    return n && Number.isFinite(n.x) && Number.isFinite(n.y) && Number.isFinite(n.z)
      ? new Vector3(n.x, n.y, n.z)
      : DEFAULT_PLANE_NORMAL.clone();
  }

  projectClientToPlane(clientX, clientY, planePoint, planeNormal = null) {
    const p = this.getRenderSystem()?.projectClientToPlane?.(clientX, clientY, planePoint, planeNormal);
    if (p && Number.isFinite(p.x) && Number.isFinite(p.y) && Number.isFinite(p.z)) {
      return new Vector3(p.x, p.y, p.z);
    }
    const sim = this.projectClientToSim(clientX, clientY);
    return sim ? new Vector3(sim.x, sim.y, Number.isFinite(planePoint?.z) ? planePoint.z : 0.0) : null;
  }

  reset() {
    this.isPanning = false;
    this.panPointerId = null;
    this.isOrbiting = false;
    this.orbitPointerId = null;
    this.orbitLastX = 0;
    this.orbitLastY = 0;
    this.activeGrabPointerId = null;
    this.setTouchScrollBlockActive(false);
    this.activePointers.clear();
    this.endPinch();
    if (this.touchActionBeforeGrab !== null) {
      this.canvas.style.touchAction = this.touchActionBeforeGrab;
      this.touchActionBeforeGrab = null;
    }
    this.grabPlanePoint = null;
    this.grabPlaneNormal = null;
    if (this.grabSpring) {
      const { ptrE, jointE, pathE } = this.grabSpring;
      this.world.destroyEntity(pathE);
      this.world.destroyEntity(jointE);
      this.world.destroyEntity(ptrE);
      this.grabSpring = null;
    }
  }

  setTouchScrollBlockActive(active) {
    if (typeof window === 'undefined' || !('ontouchstart' in window)) return;
    if (active) {
      if (!this.scrollBlockerAttached) {
        document.addEventListener('touchmove', this.preventScrollDuringGrab, { passive: false, capture: true });
        this.scrollBlockerAttached = true;
      }
      this.applyGlobalTouchOverrides(true);
    } else {
      if (this.scrollBlockerAttached) {
        document.removeEventListener('touchmove', this.preventScrollDuringGrab, { passive: false, capture: true });
        this.scrollBlockerAttached = false;
      }
      if (this.globalTouchOverrides) this.applyGlobalTouchOverrides(false);
    }
  }

  applyGlobalTouchOverrides(activate) {
    if (typeof document === 'undefined' || !document.documentElement || !document.body) return;
    if (activate) {
      if (!this.globalTouchOverrides) {
        this.globalTouchOverrides = TOUCH_OVERRIDE_TARGETS.map(([root, prop]) => document[root].style[prop]);
      }
      for (const [root, prop, value] of TOUCH_OVERRIDE_TARGETS) {
        if (prop !== 'overscrollBehavior' || document[root].style[prop] !== undefined) {
          document[root].style[prop] = value;
        }
      }
      return;
    }
    if (!this.globalTouchOverrides) return;
    TOUCH_OVERRIDE_TARGETS.forEach(([root, prop], i) => {
      if (prop !== 'overscrollBehavior' || document[root].style[prop] !== undefined) {
        document[root].style[prop] = this.globalTouchOverrides[i];
      }
    });
    this.globalTouchOverrides = null;
  }

  cancelPan() {
    if (!this.isPanning) return;
    tryPointerCapture(this.canvas, 'releasePointerCapture', this.panPointerId);
    this.isPanning = false;
    this.panPointerId = null;
  }

  cancelOrbit() {
    if (!this.isOrbiting) return;
    tryPointerCapture(this.canvas, 'releasePointerCapture', this.orbitPointerId);
    this.isOrbiting = false;
    this.orbitPointerId = null;
  }

  computePinchMetrics() {
    if (this.activePointers.size < 2) return null;
    const [first, second] = this.activePointers.values();
    const distance = first && second ? Math.hypot(first.x - second.x, first.y - second.y) : 0;
    return distance > 0
      ? { distance, centerX: (first.x + second.x) * 0.5, centerY: (first.y + second.y) * 0.5 }
      : null;
  }

  isScrollThrough() {
    return this.canvas.matches?.('.scroll-through:not(.is-fullscreen) #myCanvas') ?? false;
  }

  beginPinch() {
    if (this.pinchActive) return;
    const metrics = this.computePinchMetrics();
    if (!metrics) return;
    this.cancelPan();
    this.cancelOrbit();
    this.releaseGrabSpring();
    this.pinchActive = true;
    this.pinchLastDistance = metrics.distance;
    this.pinchLastCenterX = metrics.centerX;
    this.pinchLastCenterY = metrics.centerY;
  }

  updatePinchGesture() {
    const metrics = this.pinchActive ? this.computePinchMetrics() : null;
    if (!metrics) return;
    const { distance, centerX, centerY } = metrics;
    const delta = this.pinchLastDistance > 0 ? distance / this.pinchLastDistance : 0;
    if (Number.isFinite(delta) && delta > 0) {
      const nextScale = this.scaleMultiplier * delta;
      // In the homepage embed the midpoint drag orbits instead of panning.
      const orbit = this.isScrollThrough() && this.interactionMode !== 'pan';
      if (orbit) {
        this.getRenderSystem()?.rotateOrbitByPixels?.(centerX - this.pinchLastCenterX, centerY - this.pinchLastCenterY);
      }
      const shift = this.computeViewPlaneShift(this.pinchLastCenterX, this.pinchLastCenterY,
        orbit ? this.pinchLastCenterX : centerX, orbit ? this.pinchLastCenterY : centerY, nextScale);
      if (shift) {
        this.scaleMultiplier = nextScale;
        this.viewOffsetX += shift.x;
        this.viewOffsetY += shift.y;
        this.viewOffsetZ += shift.z;
        this.emitViewChange({ gesture: 'pinch' });
      }
    }
    this.pinchLastDistance = distance;
    this.pinchLastCenterX = centerX;
    this.pinchLastCenterY = centerY;
  }

  endPinch() {
    this.pinchActive = false;
    this.pinchLastDistance = 0;
    this.pinchLastCenterX = 0;
    this.pinchLastCenterY = 0;
  }

  emitViewChange(options) {
    this.onViewChange?.({
      scale: this.scaleMultiplier,
      offsetX: this.viewOffsetX,
      offsetY: this.viewOffsetY,
      offsetZ: this.viewOffsetZ,
    }, options);
  }

  releaseGrabSpring() {
    if (!this.grabSpring) return;
    const { ptrE, jointE, pathE, ballE } = this.grabSpring;
    const posComp = this.world.getComponent(ballE, PositionComponent);
    const velComp = this.world.getComponent(ballE, VelocityComponent);
    const prevFinalPosComp = this.world.getComponent(ballE, PrevFinalPosComponent);
    const dt = this.world.getResource('dt');
    if (velComp && posComp && prevFinalPosComp && dt > 1e-9) {
      velComp.vel.set(posComp.pos.clone().subtract(prevFinalPosComp.pos).scale(1.0 / dt));
    } else if (velComp) {
      velComp.vel.set(new Vector3(0.0, 0.0, 0.0));
    }
    this.world.destroyEntity(pathE);
    this.world.destroyEntity(jointE);
    this.world.destroyEntity(ptrE);
    this.grabSpring = null;
    this.grabPlanePoint = null;
    this.grabPlaneNormal = null;
    this.world.setResource('grabbedBall', null);
    if (this.touchActionBeforeGrab !== null && this.interactionMode !== 'pan') {
      this.canvas.style.touchAction = this.touchActionBeforeGrab;
      this.touchActionBeforeGrab = null;
    }
  }

  endTouchInteraction(event) {
    const isTouchLike = event?.pointerType === 'touch' || event?.pointerType === 'pen';
    if (!isTouchLike || this.activeGrabPointerId === null) return;
    if (event.pointerType === 'touch' && this.activePointers.size > 0) return;
    if (event.pointerType !== 'touch' && this.activeGrabPointerId !== event.pointerId) return;
    this.activeGrabPointerId = null;
    this.setTouchScrollBlockActive(false);
  }

  handlePointerDown(event) {
    if (event.target !== this.canvas) return;
    if (event.pointerType === 'touch' && this.isScrollThrough()) {
      this.activePointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
      if (this.activePointers.size === 2) this.beginPinch();
      return;
    }
    const wantsAuxPan = event.pointerType === 'mouse' && event.button === 1;
    if (event.pointerType === 'mouse' && event.button !== 0 && !wantsAuxPan) return;

    event.preventDefault();
    tryPointerCapture(this.canvas, 'setPointerCapture', event.pointerId);
    if (event.pointerType === 'touch') {
      this.activePointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
      if (this.activePointers.size >= 2) this.beginPinch();
    }
    const isTouchLike = event.pointerType === 'touch' || event.pointerType === 'pen';
    if (isTouchLike && this.interactionMode !== 'pan') {
      if (this.activeGrabPointerId === null) this.activeGrabPointerId = event.pointerId;
      this.setTouchScrollBlockActive(true);
    }
    if (this.pinchActive) return;

    if (this.interactionMode === 'pan' || wantsAuxPan) {
      this.isPanning = true;
      this.panPointerId = event.pointerId;
      this.panLastX = event.clientX;
      this.panLastY = event.clientY;
      return;
    }

    const measurePrimaryPointer = Boolean(this.getRenderSystem()?.measureEnabled)
      && ((event.pointerType === 'mouse' && event.button === 0) || isTouchLike);
    const { x: simX, y: simY } = this.projectClientToSim(event.clientX, event.clientY);
    const cameraPlaneNormal = this.getCameraPlaneNormal();
    const extraClickableRadius = ((isTouchLike ? 1.5 : 1.0) * (96 / 2.54))
      / ((this.canvas.height / this.world.getResource('simHeight')) * this.scaleMultiplier);

    let closestBall = null;
    let closestDistSq = Infinity;
    let closestPointerPos = null;
    for (const entityId of this.world.query([SpoolTagComponent, PositionComponent, RadiusComponent])) {
      const pos = this.world.getComponent(entityId, PositionComponent)?.pos;
      const radius = this.world.getComponent(entityId, RadiusComponent)?.radius;
      if (!pos || !Number.isFinite(radius)) continue;
      const pointerPos = this.projectClientToPlane(event.clientX, event.clientY, pos, cameraPlaneNormal);
      if (!pointerPos) continue;
      const distSq = (pointerPos.x - pos.x) ** 2 + (pointerPos.y - pos.y) ** 2 + (pointerPos.z - pos.z) ** 2;
      const limit = radius + extraClickableRadius;
      if (distSq <= limit * limit && distSq < closestDistSq) {
        closestBall = entityId;
        closestDistSq = distSq;
        closestPointerPos = pointerPos;
      }
    }

    const shouldOrbit = (closestBall === null || measurePrimaryPointer)
      && ((event.pointerType === 'mouse' && event.button === 0)
        || (isTouchLike && (event.pointerType !== 'touch' || this.activePointers.size === 1)))
      && typeof this.getRenderSystem()?.rotateOrbitByPixels === 'function';
    if (shouldOrbit) {
      this.isOrbiting = true;
      this.orbitPointerId = event.pointerId;
      this.orbitLastX = event.clientX;
      this.orbitLastY = event.clientY;
      return;
    }
    if (measurePrimaryPointer || closestBall === null) return;

    if (isTouchLike && this.touchActionBeforeGrab === null) {
      this.touchActionBeforeGrab = this.canvas.style.touchAction;
      this.canvas.style.touchAction = 'none';
    }

    const ballPos = this.world.getComponent(closestBall, PositionComponent).pos.clone();
    const ptrPos = closestPointerPos ? closestPointerPos.clone() : new Vector3(simX, simY, ballPos.z);
    this.grabPlanePoint = ballPos.clone();
    this.grabPlaneNormal = cameraPlaneNormal.clone();

    const ptrE = this.world.createEntity();
    this.world.addComponent(ptrE, new PositionComponent(ptrPos.x, ptrPos.y, ptrPos.z));
    this.world.addComponent(ptrE, new CableLinkComponent(ptrPos.x, ptrPos.y, ptrPos.z, null, DEFAULT_PLANE_NORMAL));

    const jointE = this.world.createEntity();
    this.world.addComponent(jointE, CableJointComponent.fromWorld(closestBall, ptrE, GRAB_REST_LENGTH, ballPos, ptrPos));
    this.world.addComponent(jointE, new RenderableComponent('line', '#888888'));

    const pathE = this.world.createEntity();
    this.world.addComponent(
      pathE,
      new CablePathComponent(this.world, [jointE], ['attachment', 'attachment'], [true, true], GRAB_SPRING_STIFFNESS * GRAB_REST_LENGTH)
    );

    this.grabSpring = { ptrE, jointE, pathE, ballE: closestBall };
    this.world.setResource('grabbedBall', closestBall);

    const pauseState = this.world.getResource('pauseState');
    if (pauseState?.paused && this.pauseBtn && !this.pauseBtn.disabled && typeof this.pauseBtn.click === 'function') {
      this.pauseBtn.click();
    } else if (pauseState) {
      pauseState.paused = false;
    }
    if (this.pauseBtn) this.pauseBtn.textContent = 'Pause';
  }

  handlePointerUp(event) {
    const wasPan = this.isPanning && this.panPointerId === event.pointerId;
    const wasOrbit = this.isOrbiting && this.orbitPointerId === event.pointerId;
    if (event.pointerType === 'touch') {
      this.activePointers.delete(event.pointerId);
      if (this.activePointers.size < 2) this.endPinch();
    }
    if (wasPan) {
      event.preventDefault();
      this.emitViewChange({ forceRedraw: true });
      this.cancelPan();
      this.endTouchInteraction(event);
      return;
    }
    if (wasOrbit) {
      event.preventDefault();
      this.cancelOrbit();
      this.endTouchInteraction(event);
      return;
    }
    tryPointerCapture(this.canvas, 'releasePointerCapture', event.pointerId);
    if (event.target === this.canvas) {
      event.preventDefault();
      this.releaseGrabSpring();
    }
    this.endTouchInteraction(event);
  }

  handlePointerCancel(event) {
    this.handlePointerUp(event);
  }

  update(world, dt) {
    if (this.grabSpring) updateGrabSpring(world, this.grabSpring);
  }

  handlePointerMove(event) {
    if (event.pointerType === 'touch' && this.activePointers.has(event.pointerId)) {
      this.activePointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
    }
    if (this.pinchActive) {
      event.preventDefault();
      this.updatePinchGesture();
      return;
    }
    if (this.isPanning && this.panPointerId === event.pointerId) {
      event.preventDefault();
      const shift = this.computeViewPlaneShift(this.panLastX, this.panLastY, event.clientX, event.clientY);
      if (!shift) return;
      this.panLastX = event.clientX;
      this.panLastY = event.clientY;
      this.viewOffsetX += shift.x;
      this.viewOffsetY += shift.y;
      this.viewOffsetZ += shift.z;
      this.emitViewChange();
      return;
    }
    if (this.isOrbiting && this.orbitPointerId === event.pointerId) {
      event.preventDefault();
      this.getRenderSystem()?.rotateOrbitByPixels?.(event.clientX - this.orbitLastX, event.clientY - this.orbitLastY);
      this.orbitLastX = event.clientX;
      this.orbitLastY = event.clientY;
      return;
    }
    if (event.target !== this.canvas || this.interactionMode === 'pan' || this.grabSpring === null) return;

    event.preventDefault();
    const projected = this.grabPlanePoint && this.grabPlaneNormal
      ? this.projectClientToPlane(event.clientX, event.clientY, this.grabPlanePoint, this.grabPlaneNormal)
      : null;
    const nextPos = projected ?? (() => {
      const { x, y } = this.projectClientToSim(event.clientX, event.clientY);
      return new Vector3(x, y, this.grabPlanePoint?.z ?? 0.0);
    })();
    this.world.getComponent(this.grabSpring.ptrE, PositionComponent)?.pos?.set(nextPos);
  }
}
