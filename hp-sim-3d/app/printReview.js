import { PrintTrack } from './printTrack.js';
import { PositionComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent } from './hangprinter_extruder.js';

function timestamp(seconds) {
  const ticks = Math.round(seconds * 100);
  return Math.floor(ticks/6000) + ':' + ((ticks%6000)/100).toFixed(2).padStart(5,'0');
}

export function bindPrintReview({ document, world, runtime, view }) {
  const byId = id => document.getElementById(id);
  const record = byId('keepReplay');
  if (!record) return;
  const slider = byId('replayTime'), play = byId('replayPlay'), speed = byId('replaySpeed');
  const bar = byId('replayBar'), clock = byId('replayClock'), live = byId('replayLive');
  const renderer = () => world.getResource('renderSystem');
  let track, request, pausedByReview = false;

  function stop() {
    if (request != null) cancelAnimationFrame(request);
    request = null;
    play.textContent = renderer()?.replayWorld ? 'Play' : 'Replay';
  }

  function exit(resume) {
    stop();
    const r = renderer();
    if (r?.replayWorld) {
      r.replayWorld = null;
      play.textContent = 'Replay';
      r.requestRender();
      byId('pauseBtn').disabled = false;
      if (resume && pausedByReview) runtime.resume();
    }
    pausedByReview = false;
    live.hidden = true;
  }

  function reset() {
    exit(false);
    if (renderer()) renderer().followPart = null;
    bar.hidden = true;
    world.setResource('activePrintTrack', null);
    track = null;
    record.disabled = false;
  }

  function start() {
    reset();
    record.disabled = true;
    const recorder = world.getResource('flightRecorder');
    if (!record.checked && recorder?.socket?.readyState !== 1) return;
    const mobile = globalThis.matchMedia?.('(pointer: coarse)')?.matches;
    track = new PrintTrack(world, mobile ? 32 * 1024 * 1024 : undefined);
    world.setResource('activePrintTrack',track);
  }

  function finish() {
    record.disabled = false;
    if (!track) return;
    world.setResource('activePrintTrack',null);
    track.capture(world.getResource('researchClock').time,true);
    if (track.frames.length < 2) return;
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
      byId('pauseBtn').disabled = true;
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
    let elapsed = track.frames[i].time;
    let last = performance.now();
    function tick(now) {
      elapsed += (now-last)*Number(speed.value)/1000;
      last = now;
      const previous = i;
      while (i+1 < track.frames.length && track.frames[i+1].time <= elapsed) ++i;
      if (previous !== i) seek(i);
      if (i+1 === track.frames.length) stop();
      else request = requestAnimationFrame(tick);
    }
    play.textContent = 'Pause';
    request = requestAnimationFrame(tick);
  }

  play.addEventListener('click',toggle);
  slider.addEventListener('input',() => { stop(); seek(Number(slider.value)); });
  live.addEventListener('click',() => {
    exit(true);
    slider.value = slider.max;
    clock.textContent = timestamp(track.frames.at(-1).time);
    slider.setAttribute('aria-valuetext',clock.textContent);
  });
  const focus = byId('focusView');
  focus.addEventListener('change',() => {
    const r = renderer();
    if (!r) return;
    const display = r.replayWorld ?? world;
    const ext = display.getComponent(display.query([ExtruderComponent])[0],ExtruderComponent);
    const target = focus.value;
    focus.selectedIndex = 0;
    r.followPart = null;
    const part = display.query([SceneEntityInfoComponent,PositionComponent])
      .find(id => display.getComponent(id,SceneEntityInfoComponent).tags.includes(target));
    const pos = display.getComponent(part,PositionComponent)?.pos;
    const bounds = r.referenceMetadata?.bounds;
    const size = bounds ? Math.max(bounds.maxX-bounds.minX,bounds.maxY-bounds.minY) : .45;
    const subjects = {
      installation: [{ x:0, y:0, z:.5 }, r.stage.floor.scale.x/6 * 2.8],
      carriage: [ext?.effectorCenterPos,1.35],
      print: [bounds ? { x:(bounds.minX+bounds.maxX)/2, y:(bounds.minY+bounds.maxY)/2, z:bounds.maxZ/2 } : {x:0,y:0,z:0}, Math.max(.08,size*1.35)],
      nozzle: [ext?.tipPos,.095],
      Wheel: [pos,.12],
      Spool: [pos,.32],
    };
    const [point,distance] = subjects[target] ?? [];
    if (!point) return;
    if (target === 'nozzle' || target === 'Wheel' || target === 'carriage') {
      let x = point.x, y = point.y, z = point.z;
      const tool = display.query([ExtruderComponent])[0];
      r.followPart = scene => {
        const current = target === 'Wheel' ? scene.getComponent(part,PositionComponent)?.pos :
          scene.getComponent(tool,ExtruderComponent)?.[target === 'nozzle' ? 'tipPos' : 'effectorCenterPos'];
        if (!current || (current.x === x && current.y === y && current.z === z)) return;
        // Apply only the translation since the last frame. Preserve user pan and orbit.
        view.shiftView(current.x-x,current.y-y,current.z-z);
        x = current.x; y = current.y; z = current.z;
      };
    }
    r.orbitAzimuth = -Math.PI*.38;
    r.orbitPolar = target === 'nozzle' ? 1.28 : 1.03;
    view.applyViewStateFromController({
      offsetX: point.x, offsetY: point.y, offsetZ: point.z,
      scale: r._baseCameraDistance*Math.min(1,r.camera.aspect)/distance,
    });
  });
  world.setResource('printReview',{ reset,start,finish });
}
