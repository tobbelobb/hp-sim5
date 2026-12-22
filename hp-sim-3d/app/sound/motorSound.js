import { AngularVelocityComponent, PositionComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { StepperMotorComponent } from '../hangprinter_stepper_motor.js';

const STORAGE_KEY = 'hp-sim-3d.motorVolume';
const MAX_VOICES = 16;
// A target that jumps further than this in one step was set, not driven.
const MAX_REV_PER_S = 40;
// Slips in a row share one announcement, with room to breathe before the next.
const PAUSE_S = 2;
// The motors step back while the voice speaks.
const DUCKED = .3;
const GESTURES = ['click', 'keydown', 'pointerup'];

// How a motor sounds from the camera. A motor at the edge of the picture is
// nearly all in that ear, and getting closer to one brings it forward.
export function hearFrom(camera, pos, scratch) {
  const p = scratch.set(pos.x, pos.y, pos.z).applyMatrix4(camera.matrixWorldInverse);
  const distance = Math.max(1e-6, p.length());
  const halfHeight = camera.fov * Math.PI / 360;
  const edge = Math.sin(Math.atan(Math.tan(halfHeight) * camera.aspect));
  return {
    gain: (1.85 / (.85 + .2 * distance)) ** 1.2,
    pan: .85 * Math.max(-1, Math.min(1, p.x / distance / edge)),
  };
}

const workletUrl = async () => (await import('./motorSound.worklet.js?worker&url')).default;
const speechUrl = async () => (await import('./skippedStep.wav?url')).default;

// Reads the motors after each physics step and lets a worklet voice them.
// A recorded voice reports missed steps. It runs on the listener's clock, so it
// stays intelligible at any simulation speed.
// Off until someone asks for it, and costs nothing while off.
export function createMotorSound({ document, window, world, slider, readout, loadWorklet = workletUrl, loadSpeech = speechUrl }) {
  const Context = window?.AudioContext;
  let context = null, node = null, motorLevel = null, output = null, starting = null;
  let speech = null, quietUntil = 0;
  let volume = 0;
  let motors = [], scene = null, version = null, voices = '';
  let batch = [], scheduled = false, scratch = null;

  function bind(next) {
    const known = new Map(motors.map(motor => [motor.stepper, motor]));
    motors = next.query([StepperMotorComponent, PositionComponent]).slice(0, MAX_VOICES).map(id => {
      const stepper = next.getComponent(id, StepperMotorComponent);
      const old = known.get(stepper);
      return {
        stepper, target: old?.target ?? null, slips: old?.slips ?? 0,
        position: next.getComponent(id, PositionComponent),
        spin: next.getComponent(id, AngularVelocityComponent),
      };
    });
    scene = next;
    version = next.structureVersion;
    const polePairs = motors.map(({ stepper }) => stepper.numPolePairs || 50);
    if (voices === polePairs.join()) return;
    voices = polePairs.join();
    flush();
    node.port.postMessage({ polePairs });
  }

  // `next` is the live world or a replay's display copy. Without `hum`, only
  // missed steps are heard.
  function sample(next, dt, { hum = true } = {}) {
    if (context?.state !== 'running' || !node || !volume || !(dt > 0)) return;
    if (next !== scene || next.structureVersion !== version) bind(next);
    let primed = false;
    const values = [];
    for (const motor of motors) {
      const { stepper } = motor;
      // The coils follow the command, whether or not the rotor keeps up.
      const target = stepper.commandedAngle - stepper.deltaAngle;
      const slips = stepper.missedSteps || 0;
      let speed = 0;
      if (motor.target != null) {
        primed = true;
        speed = (stepper.torqueMode ? motor.spin?.omega?.length?.() ?? 0 : (target - motor.target) / dt) / (2 * Math.PI);
        if (slips > motor.slips) announceSlip(motor);
        if (!(Math.abs(speed) <= MAX_REV_PER_S)) speed = 0;
      }
      motor.target = target;
      motor.slips = slips;
      const load = Math.abs(stepper.driveTorque) / stepper.holdingTorque;
      values.push(speed, load >= 0 ? Math.min(1, load) : 0);
    }
    if (!primed || !hum) return;
    for (const value of values) batch.push(value);
    if (scheduled) return;
    // Send all steps of a tick together.
    scheduled = true;
    queueMicrotask(flush);
  }

  // Which motor it was is heard from the direction. The level stays the same, so
  // that a distant motor is not missed.
  function announceSlip({ position }) {
    const now = context.currentTime;
    if (now < quietUntil) return;
    const end = now + speech.duration;
    quietUntil = end + PAUSE_S;
    const camera = world.getResource('renderSystem')?.camera;
    const pan = camera ? .6 * hearFrom(camera, position.pos, scratch ??= camera.position.clone()).pan : 0;
    const source = new window.AudioBufferSourceNode(context, { buffer: speech });
    source.connect(new window.StereoPannerNode(context, { pan })).connect(output);
    source.start(now);
    motorLevel.gain.setTargetAtTime(DUCKED, now, .02);
    motorLevel.gain.setTargetAtTime(1, end, .12);
  }

  function flush() {
    scheduled = false;
    if (!batch.length || !node) return;
    const steps = Float32Array.from(batch);
    batch = [];
    const camera = world.getResource('renderSystem')?.camera;
    const message = { steps };
    if (camera) {
      scratch ??= camera.position.clone();
      message.places = Float32Array.from(motors.flatMap(({ position }) => {
        const { gain, pan } = hearFrom(camera, position.pos, scratch);
        return [gain, pan];
      }));
    }
    node.port.postMessage(message, [steps.buffer]);
  }

  // The next sample starts a new take, with no motion to it from the last one.
  function cut() {
    for (const motor of motors) motor.target = null;
  }

  async function open() {
    if (!Context || !window.AudioWorkletNode) throw new Error('This browser has no AudioWorklet here');
    context ??= new Context();
    if (!context.audioWorklet) throw new Error('Sound needs a secure page (https or localhost)');
    const [recording] = await Promise.all([
      loadSpeech().then(url => window.fetch(url)).then(response => response.arrayBuffer()),
      loadWorklet().then(url => context.audioWorklet.addModule(url)),
    ]);
    speech = await context.decodeAudioData(recording);
    node = new window.AudioWorkletNode(context, 'motor-sound', { numberOfInputs: 0, outputChannelCount: [2] });
    output = new window.GainNode(context, { gain: loudness() });
    motorLevel = new window.GainNode(context);
    node.connect(motorLevel).connect(output).connect(context.destination);
  }

  // Equal steps of the slider sound about equally large.
  function loudness() {
    return (volume / 100) ** 2;
  }

  function wake() {
    if (!volume) return;
    starting ??= open().catch(error => {
      console.warn('hp-sim-3d: motor sound is unavailable.', error);
      setVolume(0);
      if (slider) slider.disabled = true;
      if (readout) readout.textContent = 'N/A';
    });
    starting.then(() => {
      if (!node || !volume || context.state === 'running') return;
      cut();
      context.resume();
    });
  }

  function setVolume(next) {
    volume = Math.min(100, Math.max(0, Number(next) || 0));
    if (slider) slider.value = volume;
    if (readout) readout.textContent = volume ? `${volume}%` : 'Off';
    output?.gain.setTargetAtTime(loudness(), context.currentTime, .02);
    // Let the last sound fade before the audio thread rests.
    if (!volume) setTimeout(() => { if (!volume) context?.suspend(); }, 300);
  }

  function bindUi() {
    const change = () => {
      setVolume(slider.value);
      try { window.localStorage.setItem(STORAGE_KEY, volume); } catch {}
      wake();
    };
    // Dragging is `input`. Touch counts as a gesture only when it ends, at `change`.
    slider?.addEventListener('input', change);
    slider?.addEventListener('change', change);
    // Sound goes on in a hidden tab, so the machine can be followed by ear.
    // Some browsers stop it on their own, for instance during a phone call.
    document.addEventListener('visibilitychange', () => {
      if (!document.hidden && context) wake();
    });
    try { setVolume(window.localStorage.getItem(STORAGE_KEY)); } catch {}
    if (!volume) return;
    // Browsers hold sound back until the first click or key.
    const first = () => {
      for (const name of GESTURES) document.removeEventListener(name, first, true);
      wake();
    };
    for (const name of GESTURES) document.addEventListener(name, first, true);
  }

  return { bindUi, sample, cut };
}
