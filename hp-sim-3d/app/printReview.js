import { PrintTrack } from './printTrack.js';
import { PositionComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent } from './hangprinter_extruder.js';

export function timestamp(seconds) {
  const ticks = Math.round(seconds * 100);
  const hours = Math.floor(ticks / 360000);
  const minutes = Math.floor((ticks % 360000) / 6000);
  const secs = ((ticks % 6000) / 100).toFixed(2).padStart(5, '0');
  return hours > 0
    ? `${hours}:${String(minutes).padStart(2, '0')}:${secs}`
    : `${minutes}:${secs}`;
}

// Standalone CAN jobs have no reference bounds. Measure the visible prefix
// only when Print is selected, so scrubbing and live frames stay cheap.
function depositedBounds(events = [], count = events.length) {
  let minX = Infinity, minY = Infinity, minZ = 0;
  let maxX = -Infinity, maxY = -Infinity, maxZ = 0;
  for (let i = 0; i < count; ++i) {
    const event = events[i];
    const p = event?.landedPos ?? event?.pos;
    if (!p || !Number.isFinite(p[0]) || !Number.isFinite(p[1]) || !Number.isFinite(p[2])) continue;
    minX = Math.min(minX,p[0]); maxX = Math.max(maxX,p[0]);
    minY = Math.min(minY,p[1]); maxY = Math.max(maxY,p[1]);
    minZ = Math.min(minZ,p[2]); maxZ = Math.max(maxZ,p[2]);
  }
  return minX <= maxX ? { minX, minY, minZ, maxX, maxY, maxZ } : null;
}

export function bindPrintReview({ document, world, runtime, view, startClock }) {
  const byId = id => document.getElementById(id);
  const record = byId('keepReplay');
  const focus = byId('focusView');
  if (!record) return;
  const slider = byId('replayTime'), play = byId('replayPlay'), speed = byId('replaySpeed');
  const bar = byId('replayBar'), clock = byId('replayClock'), live = byId('replayLive');
  const warning = byId('replayWarning');
  const renderer = () => world.getResource('renderSystem');
  let track, request, stopClock, pausedByReview = false;
  const liveControls = new Map();

  function stop() {
    if (request != null) cancelAnimationFrame(request);
    request = null;
    stopClock?.();
    stopClock = null;
    play.textContent = renderer()?.replayWorld ? 'Play' : 'Replay';
  }

  function exit(resume) {
    stop();
    const r = renderer();
    if (r?.replayWorld) {
      r.replayWorld = null;
      play.textContent = 'Replay';
      r.requestRender();
      for (const [button, disabled] of liveControls) button.disabled = disabled;
      liveControls.clear();
      if (resume) {
        if (pausedByReview) runtime.resume();
        else runtime.getGameControls().pause();
      }
    }
    pausedByReview = false;
    live.hidden = true;
  }

  function reset({ keepFollow = false } = {}) {
    exit(false);
    if (!keepFollow) {
      if (renderer()) renderer().followPart = null;
      focus.selectedIndex = 0;
    }
    bar.hidden = true;
    warning.hidden = true;
    world.setResource('activePrintTrack', null);
    track = null;
    record.disabled = false;
  }

  function start() {
    reset({ keepFollow: true });
    record.disabled = true;
    if (!record.checked) return;
    const mobile = globalThis.matchMedia?.('(pointer: coarse)')?.matches;
    track = new PrintTrack(world, mobile ? 32 * 1024 * 1024 : undefined);
    track.onInvalidated = () => {
      warning.hidden = false;
      world.setResource('activePrintTrack', null);
      track = null; // Release the unusable recording during the rest of the job.
    };
    world.setResource('activePrintTrack',track);
  }

  function finish() {
    record.disabled = false;
    if (!track) return;
    world.setResource('activePrintTrack',null);
    track.capture(world.getResource('researchClock').time,true);
    if (!track || track.frames.length < 2) return; // The last sample can invalidate it.
    slider.max = track.frames.length - 1;
    slider.value = slider.max;
    clock.textContent = timestamp(track.frames.at(-1).time);
    slider.setAttribute('aria-valuetext',clock.textContent);
    bar.hidden = false;
  }

  function seek(index) {
    const r = renderer();
    if (!r.replayWorld) {
      pausedByReview = !world.getResource('pauseState').paused;
      runtime.getGameControls().pause();
      for (const id of [
        'pauseBtn', 'resetBtn', 'stepBtn', 'speedSlowerBtn', 'speedFasterBtn',
        'collisionsToggle', 'lineLayeringToggle', 'closedLoopMotorsToggle', 'servoTracking', 'motorStrength', 'physicsSubsteps',
      ]) {
        const button = byId(id);
        if (!button) continue;
        liveControls.set(button, button.disabled);
        button.disabled = true;
      }
      live.hidden = false;
      play.textContent = 'Play';
    }
    slider.value = index;
    r.replayWorld = track.seek(index);
    clock.textContent = timestamp(track.frames[index].time);
    slider.setAttribute('aria-valuetext',clock.textContent);
    r.requestRender();
  }

  function toggle() {
    if (request != null) return stop();
    let i = Number(slider.value);
    if (i === track.frames.length - 1) i = 0;
    seek(i);
    const sound = world.getResource('motorSound');
    sound?.cut();
    sound?.sample(renderer().replayWorld, 1); // Where the motors start from.
    let elapsed = track.frames[i].time;
    let last = performance.now();
    function advance(now) {
      elapsed += (now-last)*Number(speed.value)/1000;
      last = now;
      const previous = i;
      while (i+1 < track.frames.length && track.frames[i+1].time <= elapsed) ++i;
      if (previous !== i) {
        seek(i);
        sound?.sample(renderer().replayWorld, track.frames[i].time - track.frames[previous].time);
      }
      if (i+1 === track.frames.length) stop();
    }
    function tick(now) {
      advance(now);
      if (request != null) request = requestAnimationFrame(tick);
    }
    play.textContent = 'Pause';
    request = requestAnimationFrame(tick);
    // Hidden tabs get no frames. Keep playing there, for the sound.
    stopClock = startClock(now => { if (document.hidden) advance(now); }, error => {
      console.error('hp-sim-3d: replay failed.', error);
      stop();
    });
  }

  play.addEventListener('click',toggle);
  slider.addEventListener('input',() => { stop(); seek(Number(slider.value)); });
  live.addEventListener('click',() => {
    exit(true);
    slider.value = slider.max;
    clock.textContent = timestamp(track.frames.at(-1).time);
    slider.setAttribute('aria-valuetext',clock.textContent);
  });
  focus.addEventListener('change',() => {
    const r = renderer();
    if (!r) return;
    const display = r.replayWorld ?? world;
    const ext = display.getComponent(display.query([ExtruderComponent])[0],ExtruderComponent);
    const target = focus.value;
    if (target === 'installation') {
      r.followPart = null;
      focus.selectedIndex = 0;
      view.frameInstallation();
      return;
    }
    const follow = ['nozzle', 'Wheel', 'carriage'].includes(target);
    if (!follow) focus.selectedIndex = 0;
    r.followPart = null;
    const part = display.query([SceneEntityInfoComponent,PositionComponent])
      .find(id => display.getComponent(id,SceneEntityInfoComponent).tags.includes(target));
    const pos = display.getComponent(part,PositionComponent)?.pos;
    const bounds = r.referenceMetadata?.bounds ?? (target === 'print'
      ? depositedBounds(ext?.extrusions, display.visibleExtrusions) : null);
    const minZ = Math.min(0, bounds?.minZ ?? 0);
    // Fit the bounding sphere even when orbiting around a tall print.
    const size = bounds ? Math.hypot(bounds.maxX-bounds.minX, bounds.maxY-bounds.minY, bounds.maxZ-minZ) : .45;
    const subjects = {
      carriage: [ext?.effectorCenterPos,1.35],
      print: [bounds ? { x:(bounds.minX+bounds.maxX)/2, y:(bounds.minY+bounds.maxY)/2, z:(minZ+bounds.maxZ)/2 } : {x:0,y:0,z:0}, Math.max(.08,size*1.35)],
      nozzle: [ext?.tipPos,.095],
      Wheel: [pos,.12],
      Spool: [pos,.32],
    };
    const [point,distance] = subjects[target] ?? [];
    if (!point) { focus.selectedIndex = 0; return; }
    if (follow) {
      let x = point.x, y = point.y, z = point.z;
      r.followPart = scene => {
        const current = target === 'Wheel' ? scene.getComponent(part,PositionComponent)?.pos :
          scene.getComponent(scene.query([ExtruderComponent])[0],ExtruderComponent)?.[target === 'nozzle' ? 'tipPos' : 'effectorCenterPos'];
        if (!current || (current.x === x && current.y === y && current.z === z)) return;
        // Apply only the translation since the last frame. Preserve user pan and orbit.
        view.shiftView(current.x-x,current.y-y,current.z-z);
        x = current.x; y = current.y; z = current.z;
      };
    }
    // Keep the side the user is looking from. Low at the nozzle, to see the bead go down.
    view.moveCamera({
      polar: target === 'nozzle' ? 1.28 : 1.03,
      offsetX: point.x, offsetY: point.y, offsetZ: point.z,
      scale: r._baseCameraDistance*Math.min(1,r.camera.aspect)/distance,
    });
  });
  world.setResource('printReview',{ reset,start,finish });
}
