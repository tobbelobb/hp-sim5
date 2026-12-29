import {
  RenderableComponent,
  MachineTagComponent,
} from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent } from './hangprinter_extruder.js';
import { SpoolTagComponent, SpoolStateComponent } from './hangprinter_spools.js';
import { StepperMotorComponent } from './hangprinter_stepper_motor.js';
import {
  STEPPER_KINEMATIC_RESOURCE,
  applyKinematicSpoolAngle,
  setStepperTorqueMode,
  setStepperPositionMode,
} from './hangprinter_runtime.js';
import { commandSteps } from '../../integrations/shared/scheduledCommands.js';

const SIMULATION_PLAYBACK_RESOURCE = 'simulationPlayback';

// The queue is an execution cursor over scheduled entries it never mutates: a
// schedule assigned to `commands` or passed to addCommand replays unchanged.
export class RemoteSpoolSystem {
  constructor() {
    this._commands = [];
    this.commandHead = 0;
    // Steps of the Idle entry at commandHead that have already run.
    this._headIdleSteps = 0;
    this._idleExtraSteps = 0;
    this.commandCompactThreshold = 1024;
    this.onWorkerDrained = null;
    this.drainingFileJob = false;
    this.commandStepPending = false;
    this.waitForWorker = false;
    Object.defineProperty(this, 'commands', {
      configurable: true,
      enumerable: true,
      get: () => this._commands,
      set: (value) => {
        this.cancelWorkerDrain();
        this._commands = value && typeof value.length === 'number' ? Array.from(value) : [];
        this.commandHead = 0;
        this._headIdleSteps = 0;
        this._recountIdleExtraSteps();
      },
    });
    this.axisToEntity = {};
    // Machines this stream drives; null drives every machine.
    this.machineIds = null;
    // Machines playing different command files get one stream each. This system
    // plays the first stream and steps the others alongside it.
    this.extraStreams = [];
    // Advances whenever machines, stream ownership or playback state are reset. A live
    // session's command origin holds only within the epoch where it was established.
    this.originEpoch = 0;
    // The sender's angle per axis as of the last command queued, which may not have run.
    // After a rebase, axes it has not named since count from that rebase.
    this._sent = {};
    this._sentRebased = false;
    this.wasPaused = false;
    this.baseHighWaterMark = 320;
    this.baseLowWaterMark = 160;
    this.highWaterMark = this.baseHighWaterMark;
    this.lowWaterMark = this.baseLowWaterMark;
    this.fastModeActive = false;
    this.history = [];
    this.recordHistory = true;
    this.onCommandExecuted = null;
    this.onExtrusion = null;
    this.playbackMode = 'linear';
    this.asapModeActive = false;
    this._worker = null;
    Object.defineProperty(this, 'worker', {
      configurable: true,
      enumerable: true,
      get: () => this._worker,
      set: (value) => {
        this.cancelWorkerDrain();
        this._worker = value || null;
        this.waitForWorker = false;
        this.wasPaused = false;
        this.fastModeActive = false;
        if (!this._worker || typeof this._worker.postMessage !== 'function') {
          return;
        }
        try {
          this._worker.postMessage({
            type: 'set_asap_mode',
            enable: this.asapModeActive,
          });
          this._worker.postMessage({
            type: 'set_fast_mode',
            enable: false,
          });
        } catch (err) {
          console.warn('RemoteSpoolSystem: unable to sync playback pacing on worker.', err);
        }
      },
    });
  }

  get streams() {
    return [this, ...this.extraStreams];
  }

  // One stream per group of machine ids; no groups gives one stream for all machines.
  // Keeping the current layout keeps its streams and origin epoch, so a live session
  // survives a normal job completion.
  setStreams(machineIdGroups = [null]) {
    const layout = (groups) => JSON.stringify(groups.map((ids) => ids ?? null));
    if (layout(machineIdGroups) === layout(this.streams.map((stream) => stream.machineIds))) {
      for (const stream of this.streams) {
        stream.axisToEntity = {};
      }
      return;
    }
    this.machineIds = machineIdGroups[0] ?? null;
    this.extraStreams = machineIdGroups.slice(1).map((machineIds) => {
      const stream = new RemoteSpoolSystem();
      stream.machineIds = machineIds;
      stream.onCommandExecuted = this.onCommandExecuted;
      stream.onExtrusion = this.onExtrusion;
      return stream;
    });
    this.resetAxisMapping();
  }

  // True once every stream's worker has finished and its commands have run.
  isDrained() {
    return this.streams.every((stream) => !stream.worker && !stream.onWorkerDrained && stream.getQueueLength() === 0);
  }

  // The motion-ownership policy: a file or preset job owns every stream from start
  // through tail drain, and live sources may not add motion meanwhile.
  hasActiveFileJob() {
    return this.extraStreams.length > 0
      || this.streams.some((stream) => Boolean((stream.worker && stream.waitForWorker) || (stream.onWorkerDrained && stream.drainingFileJob)));
  }

  // Research controls (bounded steps, direct commands) also need no attached producer.
  hasMotionProducer() {
    return this.hasActiveFileJob() || this.streams.some((stream) => Boolean(stream.worker));
  }

  // Where this stream's sender has put each axis, in its own count: queued commands
  // count, as the sender has moved on from them.
  sentAngles(world) {
    this._ensureAxisMapping(world);
    return Object.fromEntries(Object.entries(this.axisToEntity).map(([axis, entityIds]) => [axis,
      this._sent[axis] ?? (this._sentRebased ? 0 : world.getComponent([entityIds].flat()[0], StepperMotorComponent)?.commandedAngle ?? 0)]));
  }

  _noteSent(command) {
    if (command.type === 'Frame') {
      command.commands?.forEach((entry) => entry && this._noteSent(entry));
    } else if (command.type === 'Rebase reference') {
      this._sent = { ...command };
      this._sentRebased = true;
    } else if (command.type === 'Move') {
      Object.assign(this._sent, command.axes ?? command);
    }
  }

  resetAxisMapping() {
    this.originEpoch += 1;
    for (const stream of this.streams) {
      stream.axisToEntity = {};
    }
  }

  _ensureAxisMapping(world) {
    if (Object.keys(this.axisToEntity).length !== 0) {
      return;
    }
    const spoolEntities = world.query([SpoolTagComponent, SpoolStateComponent]);
    for (const e of spoolEntities) {
      const state = world.getComponent(e, SpoolStateComponent);
      if (!state?.axis) {
        continue;
      }
      if (this.machineIds && !this.machineIds.includes(world.getComponent(e, MachineTagComponent)?.id)) {
        continue;
      }
      if (!this.axisToEntity[state.axis]) {
        this.axisToEntity[state.axis] = [];
      }
      this.axisToEntity[state.axis].push(e);
    }
  }

  _recountIdleExtraSteps() {
    let extra = -this._headIdleSteps;
    for (let i = this.commandHead; i < this._commands.length; i += 1) {
      if (this._commands[i]?.type === 'Idle') {
        extra += commandSteps(this._commands[i]) - 1;
      }
    }
    this._idleExtraSteps = extra;
  }

  addIdleSteps(steps = 1) {
    const count = Math.floor(Number(steps));
    if (!Number.isFinite(count) || count <= 0) {
      return;
    }
    const tailIndex = this._commands.length - 1;
    if (tailIndex >= this.commandHead && this._commands[tailIndex]?.type === 'Idle') {
      this._commands[tailIndex] = { type: 'Idle', steps: commandSteps(this._commands[tailIndex]) + count };
      this._idleExtraSteps += count;
      return;
    }
    this._commands.push({ type: 'Idle', steps: count });
    this._idleExtraSteps += count - 1;
  }

  addCommand(command) {
    if (!command) {
      return;
    }
    this._noteSent(command);
    if (command.type === 'Idle') {
      this.addIdleSteps(command.steps ?? 1);
      return;
    }
    if (command.type === 'Frame') {
      const entries = Array.isArray(command.commands) ? command.commands.filter(Boolean) : [];
      if (entries.length === 0) {
        // A Frame always occupies one physics step.
        this.addIdleSteps(1);
        return;
      }
      this._commands.push(entries.length === 1 ? entries[0] : { type: 'Frame', commands: entries });
      return;
    }
    this._commands.push(command);
  }

  clearPlaybackState() {
    this.originEpoch += 1;
    this._sent = {};
    this._sentRebased = false;
    this.history = [];
    this.clearCommandQueue();
  }

  _cloneCommand(cmd) {
    if (cmd?.type === 'Frame' && Array.isArray(cmd.commands)) {
      return { ...cmd, commands: cmd.commands.map((sub) => ({ ...sub })) };
    }
    return { ...cmd };
  }

  getPlaybackState() {
    const queue = this._commands.slice(this.commandHead).map((cmd) => this._cloneCommand(cmd));
    if (this._headIdleSteps > 0) {
      queue[0].steps = commandSteps(queue[0]) - this._headIdleSteps;
    }
    return {
      history: this.history.map((cmd) => this._cloneCommand(cmd)),
      queue,
    };
  }

  setPlaybackState(state = {}) {
    const nextHistory = Array.isArray(state.history) ? state.history : [];
    const nextQueue = Array.isArray(state.queue) ? state.queue : [];
    this.history = nextHistory.map((cmd) => this._cloneCommand(cmd));
    this.commands = nextQueue.map((cmd) => this._cloneCommand(cmd));
  }

  setCommandExecutedListener(listener) {
    for (const stream of this.streams) {
      stream.onCommandExecuted = typeof listener === 'function' ? listener : null;
    }
  }

  setExtrusionListener(listener) {
    for (const stream of this.streams) {
      stream.onExtrusion = typeof listener === 'function' ? listener : null;
    }
  }

  getQueueLength() {
    const available = this._commands.length - this.commandHead + this._idleExtraSteps;
    return available > 0 ? available : 0;
  }

  clearCommandQueue() {
    this.cancelWorkerDrain();
    this._commands.length = 0;
    this.commandHead = 0;
    this._headIdleSteps = 0;
    this._idleExtraSteps = 0;
  }

  cancelWorkerDrain() {
    this.onWorkerDrained = null;
  }

  finishWorker(onDrained) {
    // A live stream's tail drains without owning playback.
    const fileJob = this.waitForWorker;
    this.worker = null;
    this.onWorkerDrained = onDrained;
    this.drainingFileJob = fileJob;
    // Short jobs can finish their last physics step before "done" arrives.
    this._notifyWorkerDrained();
  }

  afterPhysicsStep() {
    for (const stream of this.streams) {
      stream.commandStepPending = false;
      stream._notifyWorkerDrained();
    }
  }

  _notifyWorkerDrained() {
    if (!this.onWorkerDrained || this.commandStepPending || this.getQueueLength() > 0) {
      return;
    }
    const onDrained = this.onWorkerDrained;
    this.cancelWorkerDrain();
    onDrained();
  }

  _compactCommands(force = false) {
    if (this.commandHead === 0) {
      return;
    }
    const remaining = this._commands.length - this.commandHead;
    if (!force) {
      const thresholdReached = this.commandHead >= this.commandCompactThreshold;
      const moreConsumedThanRemaining = this.commandHead >= remaining;
      if (!thresholdReached && !moreConsumedThanRemaining) {
        return;
      }
    }
    if (remaining > 0) {
      this._commands.splice(0, this.commandHead);
    } else {
      this._commands.length = 0;
    }
    this.commandHead = 0;
  }

  _processCommand(world, command, options = {}) {
    if (!command) {
      return;
    }
    const { recordHistory = this.recordHistory, emitEvents = true } = options;
    const needClone = recordHistory || (emitEvents && this.onCommandExecuted);
    const recordedCommand = needClone ? { ...command } : null;
    if (recordHistory) {
      this.history.push(recordedCommand);
    }
    if (emitEvents && this.onCommandExecuted) {
      try {
        this.onCommandExecuted(recordedCommand);
      } catch (err) {
        console.warn('RemoteSpoolSystem: command listener threw', err);
      }
    }

    const commandType = command?.type || '';
    const touchedMachines = new Set();
    const colorByMachine = new Map();
    const globalMachineColors = world.getResource('machineColors');
    const machineStore = world.getComponentStore ? world.getComponentStore(MachineTagComponent) : null;
    const renderStore = world.getComponentStore ? world.getComponentStore(RenderableComponent) : null;
    const stepperStore = world.getComponentStore ? world.getComponentStore(StepperMotorComponent) : null;

    if (commandType === 'SetTorqueMode' || commandType === 'SetPositionMode') {
      const axis = command.axis;
      const mapping = this.axisToEntity[axis];
      const entityIds = Array.isArray(mapping) ? mapping : (mapping !== undefined ? [mapping] : []);
      for (const entityId of entityIds) {
        if (commandType === 'SetTorqueMode') {
          setStepperTorqueMode(world, entityId, command.torqueNm || 0);
        } else {
          setStepperPositionMode(world, entityId, command.holdReferenceRad);
        }
      }
      return;
    }

    if (commandType === 'Rebase reference') {
      // The sender's current angle per axis (zero unless named) is the motor's current
      // target: its next Move moves by its full amount.
      for (const [axis, entityIds] of Object.entries(this.axisToEntity)) {
        const angle = command[axis] ?? 0;
        for (const entityId of [entityIds].flat()) {
          const stepperComp = world.getComponent(entityId, StepperMotorComponent);
          if (stepperComp) {
            stepperComp.deltaAngle += angle - stepperComp.commandedAngle;
            stepperComp.commandedAngle = angle;
          }
        }
      }
      return;
    }

    for (const axis of Object.keys(this.axisToEntity)) {
      const axisValue = command[axis] ?? (command.axes ? command.axes[axis] : undefined);
      if (axisValue === undefined) {
        continue;
      }
      const mapping = this.axisToEntity[axis];
      if (!mapping || (Array.isArray(mapping) && mapping.length === 0)) {
        continue;
      }
      const entityIds = Array.isArray(mapping) ? mapping : [mapping];
      for (const entityId of entityIds) {
        if (entityId == null) {
          continue;
        }
        const machineTag = machineStore ? machineStore.get(entityId) : world.getComponent(entityId, MachineTagComponent);
        const machineId = machineTag?.id || null;
        if (!machineId) {
          continue;
        }
        touchedMachines.add(machineId);
        if (!colorByMachine.has(machineId)) {
          let chosenColor = null;
          if (globalMachineColors && typeof globalMachineColors.get === 'function') {
            const record = globalMachineColors.get(machineId);
            if (record && typeof record.extrusionColor === 'string' && record.extrusionColor.length > 0) {
              chosenColor = record.extrusionColor;
            }
          }
          if (!chosenColor) {
            const renderComp = renderStore ? renderStore.get(entityId) : world.getComponent(entityId, RenderableComponent);
            if (renderComp?.color) {
              chosenColor = renderComp.color;
            }
          }
          if (chosenColor) {
            colorByMachine.set(machineId, chosenColor);
          }
        }

        if (commandType === 'Move') {
          const stepperComp = stepperStore ? stepperStore.get(entityId) : world.getComponent(entityId, StepperMotorComponent);
          if (stepperComp != null) {
            if (stepperComp.torqueMode) {
              continue;
            }
            stepperComp.commandedAngle = axisValue;
            if (world.getResource(STEPPER_KINEMATIC_RESOURCE) === true) {
              applyKinematicSpoolAngle(world, entityId, stepperComp.commandedAngle - stepperComp.deltaAngle);
            }
          }
        }
        if (commandType === 'Add to reference') {
          const stepperComp = stepperStore ? stepperStore.get(entityId) : world.getComponent(entityId, StepperMotorComponent);
          if (stepperComp) {
            stepperComp.deltaAngle += axisValue;
          }
        }
      }
    }

    const touchedList = Array.from(touchedMachines);
    if (recordHistory && touchedList.length > 0) {
      recordedCommand.__touchedMachines = touchedList;
    }

    if (command.E !== undefined && command.E > 0.0) {
      const extruderStore = world.getComponentStore ? world.getComponentStore(ExtruderComponent) : null;
      let extruderComp = null;
      if (extruderStore && extruderStore.size > 0) {
        const iter = extruderStore.values();
        const first = iter.next();
        if (!first.done) {
          extruderComp = first.value;
        }
      } else {
        for (const e of world.query([ExtruderComponent])) {
          extruderComp = world.getComponent(e, ExtruderComponent);
          break;
        }
      }
      if (extruderComp != null) {
        const recordedMachines = Array.isArray(command.__touchedMachines)
          ? command.__touchedMachines
          : null;
        let machineIds = touchedMachines.size > 0 ? Array.from(touchedMachines) : [];
        if (machineIds.length === 0 && recordedMachines && recordedMachines.length > 0) {
          machineIds = recordedMachines.slice();
        }

        const machineTips = extruderComp.machineTips || {};
        const machineCenters = extruderComp.machineCenters || {};
        const tipKeys = Object.keys(machineTips);
        const centerKeys = Object.keys(machineCenters);

        if (machineIds.length === 0 && tipKeys.length === 1) {
          machineIds = [tipKeys[0]];
        } else if (machineIds.length === 0 && centerKeys.length === 1) {
          machineIds = [centerKeys[0]];
        }

        for (const machineId of machineIds) {
          if (!machineId) {
            continue;
          }
          let tip = machineTips[machineId];
          if (!tip) {
            tip = machineCenters[machineId];
          }
          if (!tip) {
            if (tipKeys.length === 0 && centerKeys.length === 0 && extruderComp.tipPos) {
              tip = extruderComp.tipPos;
            } else if (centerKeys.length === 0 && extruderComp.centerPos) {
              tip = extruderComp.centerPos;
            } else {
              continue;
            }
          }
          let color = colorByMachine.get(machineId) || null;
          if (!color && globalMachineColors && typeof globalMachineColors.get === 'function') {
            const record = globalMachineColors.get(machineId);
            if (record && typeof record.extrusionColor === 'string' && record.extrusionColor.length > 0) {
              color = record.extrusionColor;
            }
          }
          if (!tip) {
            continue;
          }
          const extrusionEvent = {
            pos: [tip.x, tip.y, Number.isFinite(tip.z) ? tip.z : 0],
            length: command.E,
            step: world.getResource('researchClock')?.step,
            machineId,
            color,
          };
          world.getResource('printContact')?.deposit(extrusionEvent, world.getResource('collisionsEnabled') !== false);
          extruderComp.extrusions.push(extrusionEvent);
          if (emitEvents && this.onExtrusion) {
            try {
              this.onExtrusion(extrusionEvent);
            } catch (err) {
              console.warn('RemoteSpoolSystem: extrusion listener threw', err);
            }
          }
        }
      }
    }
  }

  // Called on every update, and by the runner when the mode changes, so a
  // paused simulation still switches its workers' pacing.
  syncPlaybackMode(world) {
    for (const stream of this.streams) {
      stream._syncStreamPlaybackMode(world);
    }
  }

  _syncStreamPlaybackMode(world) {
    const playbackState = world.getResource(SIMULATION_PLAYBACK_RESOURCE) || null;
    const desiredPlaybackMode = playbackState?.mode === 'asap' ? 'asap' : 'linear';
    if (desiredPlaybackMode === this.playbackMode) {
      return;
    }
    this.playbackMode = desiredPlaybackMode;
    this.asapModeActive = desiredPlaybackMode === 'asap';
    if (this.worker) {
      try {
        this.worker.postMessage({ type: 'set_asap_mode', enable: this.asapModeActive });
      } catch (err) {
        console.warn('RemoteSpoolSystem: unable to toggle ASAP mode on worker.', err);
      }
    }
  }

  isWaitingForWorker() {
    return Boolean(this.worker && this.waitForWorker && this.getQueueLength() === 0);
  }

  syncWorkers(world) {
    for (const stream of this.streams) {
      stream._syncStreamWorker(world);
    }
  }

  // Use the same backpressure as a full queue. Once stepping resumes, each
  // worker restarts only when its stream actually needs more commands.
  pauseWorkers() {
    for (const stream of this.streams) {
      if (stream.worker && !stream.wasPaused) {
        stream.worker.postMessage({ type: 'pause' });
        stream.wasPaused = true;
      }
    }
  }

  readyForStep(world = null) {
    if (world) {
      this.syncWorkers(world);
    }
    return this.streams.every((stream) => !stream.isWaitingForWorker());
  }

  update(world) {
    if (!this.readyForStep(world)) {
      return;
    }
    for (const stream of this.streams) {
      stream._stepStream(world);
    }
  }

  _syncStreamWorker(world) {
    this._syncStreamPlaybackMode(world);

    // Size the queue for at most twice the speed physics last reached: a target the
    // machine cannot reach would otherwise flood the main thread with worker messages.
    const timeScale = Number(world.getResource('timeScale')) || 1;
    const achieved = Number(world.getResource('achievedTimeScale'));
    const scaleFactor = Math.max(1, achieved > 0 ? Math.min(timeScale, 2 * achieved) : timeScale);
    const targetHigh = Math.max(this.baseHighWaterMark, Math.ceil(this.baseHighWaterMark * scaleFactor));
    const targetLow = Math.max(this.baseLowWaterMark, Math.ceil(this.baseLowWaterMark * scaleFactor * 0.75));
    if (targetHigh !== this.highWaterMark || targetLow !== this.lowWaterMark) {
      this.highWaterMark = targetHigh;
      this.lowWaterMark = Math.min(targetHigh - 1, targetLow);
    }

    const queueSize = this.getQueueLength();
    if (this.worker) {
      // An ASAP worker is unpaced, so fast mode does not apply to it.
      if (this.asapModeActive) {
        if (this.fastModeActive) {
          this.worker.postMessage({ type: 'set_fast_mode', enable: false });
          this.fastModeActive = false;
        }
      } else if (!this.fastModeActive && queueSize < this.lowWaterMark) {
        this.worker.postMessage({ type: 'set_fast_mode', enable: true });
        this.fastModeActive = true;
      } else if (this.fastModeActive && queueSize >= Math.max(this.lowWaterMark, Math.floor(this.highWaterMark * 0.7))) {
        this.worker.postMessage({ type: 'set_fast_mode', enable: false });
        this.fastModeActive = false;
      }
      // Both modes bound the queue, so an unpaced worker cannot fill memory.
      if (queueSize > this.highWaterMark && !this.wasPaused) {
        this.worker.postMessage({ type: 'pause' });
        this.wasPaused = true;
      } else if (queueSize < this.lowWaterMark && this.wasPaused) {
        this.worker.postMessage({ type: 'resume' });
        this.wasPaused = false;
      }
    }
  }

  _stepStream(world) {
    this._ensureAxisMapping(world);

    while (this.commandHead < this._commands.length) {
      const command = this._commands[this.commandHead];
      if (command === undefined) {
        this._compactCommands(true);
        return;
      }
      if (command.type === 'Idle') {
        const steps = commandSteps(command);
        if (steps === 0) {
          this._commands[this.commandHead] = undefined;
          this.commandHead += 1;
          this._idleExtraSteps += 1;
          this._compactCommands();
          continue;
        }
        if (this._headIdleSteps + 1 < steps) {
          this._headIdleSteps += 1;
          this._idleExtraSteps -= 1;
        } else {
          this._commands[this.commandHead] = undefined;
          this.commandHead += 1;
          this._headIdleSteps = 0;
          this._compactCommands();
        }
        this.commandStepPending = true;
        return;
      }
      this._commands[this.commandHead] = undefined;
      this.commandHead += 1;
      this.commandStepPending = true;
      this._compactCommands();
      if (command.type === 'Frame') {
        if (Array.isArray(command.commands)) {
          for (const subCommand of command.commands) {
            this._processCommand(world, subCommand, { recordHistory: this.recordHistory, emitEvents: true });
          }
        }
        return;
      }
      this._processCommand(world, command, { recordHistory: this.recordHistory, emitEvents: true });
      return;
    }
    this._compactCommands(true);
  }

  // Consume up to `maxSteps` consecutive idle steps (either empty queue or head Idle entry)
  // so a headless runner can advance physics in one Rust batch call.
  consumeIdleRun(maxSteps) {
    if (maxSteps <= 0 || this.extraStreams.length > 0 || this.worker || this.onWorkerDrained) {
      return 0;
    }
    while (this.commandHead < this._commands.length) {
      const command = this._commands[this.commandHead];
      if (command === undefined) {
        this._compactCommands(true);
        return maxSteps;
      }
      if (command.type !== 'Idle') {
        return 0;
      }
      const steps = commandSteps(command);
      if (steps === 0) {
        this._commands[this.commandHead] = undefined;
        this.commandHead += 1;
        this._idleExtraSteps += 1;
        this._compactCommands();
        continue;
      }
      const available = steps - this._headIdleSteps;
      const take = Math.min(maxSteps, available);
      if (take < available) {
        this._headIdleSteps += take;
        this._idleExtraSteps -= take;
      } else {
        this._commands[this.commandHead] = undefined;
        this.commandHead += 1;
        this._headIdleSteps = 0;
        this._idleExtraSteps -= (available - 1);
        this._compactCommands();
      }
      this.commandStepPending = false;
      return take;
    }
    this._compactCommands(true);
    return maxSteps;
  }
}
