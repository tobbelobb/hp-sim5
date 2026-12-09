import { randomUUID } from 'node:crypto';
import { parseEncoderReply } from './encoder_utils.mjs';

// Encoder motion below this since the last row is noise, not winding. Dropping it moves the
// replayed storage by under 0.0001 mm on the archived HP5r runs (0.05 deg is 0.013 mm of line).
const MOTION_TOLERANCE_DEG = 0.05;

// RRF (MIN_TORQUE_N) and Klipper (MIN_FORCE_MODE_THRESHOLD_N) select position mode below this |T|.
export const MIN_FORCE_MODE_N = 0.001;

// Firmware outcome of each driver in an M569.4 reply. Both firmwares answer "<torque> Nm" or
// "pos_mode" per driver, in P order; RRF stops at the first failing driver and reports an error.
// "rejected" drivers kept their previous setpoint. "unreported" means the reply does not say.
// Neither reply is driver feedback, so the drive's actual mode stays unobserved.
export function forceModeOutcomes(reply, count) {
  const text = typeof reply === 'string' ? reply.trim() : '';
  const error = /^error\b/i.test(text);
  const tokens = text.replace(/^(error|warning):\s*/i, '').replace(/^M569\.4:\s*/i, '')
    .split(',').map(token => token.trim()).filter(Boolean);
  const outcomes = [];
  let stopped = false;
  for (let i = 0; i < count; i += 1) {
    const token = stopped ? '' : tokens[i] ?? '';
    if (/^pos_mode$/i.test(token)) outcomes.push('position');
    else if (/^-?\d+(\.\d+)?(e[-+]?\d+)?\s*Nm$/i.test(token)) outcomes.push('torque');
    else {
      stopped = true;
      outcomes.push(error ? 'rejected' : 'unreported');
    }
  }
  return outcomes;
}

export const SNAPSHOT_INSTRUMENT = 'hp-sim cable solver, forceObservation v1 proximal strands';

// Autocal winds one tension per drum. A drum with parallel paths has one proximal strand per path.
const STRAND_MEAN_INFERENCE = {
  raw_quantity: 'proximal strand tension of each parallel path on the drum',
  raw_unit: 'N',
  conversion: 'arithmetic mean over locations[axis].strands (the value itself for one strand); '
    + 'the per-strand values are in strand_values_n',
  assumptions: [
    'every parallel strand on the drum winds the same length',
    'drum storage density is linear in strand tension across the spread between the strands',
  ],
};

// The proximal strands of every trace axis in a simulator snapshot (physics/force_observation.md).
// `encoder_channels` lists the read's drivers in reply order, which is the P order of `readAxes`.
// Membership is the set of proximal strand identities on the axis's one motor, whatever their
// tensions; an axis whose channel maps to no motor or to several, or whose strand identities are
// missing, non-integer or repeated, has no membership. `tensions` follow membership order and are
// available only when every member has a finite tension.
function proximalStrands(observation, readAxes) {
  if (observation?.version !== 1 || observation.source !== 'simulator' || !Number.isInteger(observation.generation)
    || !Number.isFinite(observation.step) || !Array.isArray(observation.motors)
    || observation.encoder_channels?.length !== readAxes.length) return null;
  const byAxis = new Map();
  readAxes.forEach((traceAxis, i) => {
    const simAxis = observation.encoder_channels[i]?.axis;
    const motors = observation.motors.filter(motor => motor?.axis === simAxis);
    if (simAxis == null || motors.length !== 1 || !Number.isInteger(motors[0].entity)) return;
    const strands = (Array.isArray(motors[0].strands) ? motors[0].strands : [])
      .filter(strand => strand?.proximal === true);
    const keys = strands.map(({ path, segment }) => `${path}:${segment}`);
    if (!strands.length || strands.some(({ path, segment }) => !Number.isInteger(path) || !Number.isInteger(segment))
      || new Set(keys).size !== keys.length) return;
    strands.sort((a, b) => a.path - b.path || a.segment - b.segment);
    const tensions = strands.map(strand => strand.tension_n);
    byAxis.set(traceAxis, {
      location: { axis: simAxis, motor_entity: motors[0].entity,
        strands: strands.map(({ path, segment }) => ({ path, segment })) },
      tensions: tensions.every(Number.isFinite) ? tensions : null,
    });
  });
  return byAxis.size ? { generation: observation.generation, step: observation.step, byAxis } : null;
}

// When a read happened and its snapshot was sampled. Only a clock sample taken with the reply itself
// times the read: the reply's own `clock_sample` (or the snapshot's clock) on the trace clock, or a
// trace clock that is stamped by each reply (`replyStamped`). Otherwise `timeMs` may come from a later
// poll, so the snapshot keeps its own clock and Autocal treats it as unaligned.
function readTiming(observation, traceClock, replyStamped, timeMs) {
  const own = { source: observation?.clock, time_ms: observation?.time_ms, generation: observation?.generation };
  const sample = [observation?.clock_sample, own].find(candidate => candidate?.source === traceClock
    && Number.isFinite(candidate.time_ms)
    && (candidate.generation === undefined || candidate.generation === observation.generation));
  if (sample) return { clock: traceClock, readTime: sample.time_ms, sampleTime: sample.time_ms };
  if (replyStamped) return { clock: traceClock, readTime: timeMs, sampleTime: timeMs };
  // Autocal needs a non-blank clock name (spool_trace_readings._text); a blank one is no timing.
  if (typeof observation?.clock === 'string' && observation.clock.trim() && Number.isFinite(observation.time_ms)) {
    return { clock: observation.clock, readTime: timeMs, sampleTime: observation.time_ms };
  }
  return { clock: null, readTime: timeMs, sampleTime: null };
}

// Every encoder read that moved an axis or saw a new force request, so autocal can replay each
// drum's winding history (autocal/flex.py SpoolStack). Columns hold one array per axis.
// `requested_forces_n` is the last M569.4 T as written. `command_outcomes` is the firmware's reply
// to it (see forceModeOutcomes). `forces_n` is the direction-force command in effect: the firmware
// applies |T| and selects position mode (null) below MIN_FORCE_MODE_N; a rejected request leaves
// the previous value. `setpoint_outcomes` is the reply to the request that set that value, so a
// rejection changes `command_outcomes` but not `setpoint_outcomes`. `clock` names the clock of
// `time_ms`. These are commands, never measured tensions (physics/force_observation.md).
// `session_id` names this process's clock and encoder history; `read` numbers every encoder read
// of the session, stored or not, and data points record `read_count` at measurement as their
// place in the history.
// `force_readings` holds the simulator snapshot of each retained read that carried one, as typed
// `proximal_strand_tension` streams (autocal/spool_trace_readings.py), one per scene generation and
// timing clock. The snapshot is part of the reply to that encoder read and was sampled at the
// physics step of its angles (`sample_ids`). When the reply's clock sample is on the trace clock,
// it times both the read and the snapshot (see readTiming); `replyStamped` declares that `timeMs`
// itself comes from the reply. Streams and rows are only ever appended, and a location only goes
// from unknown to known, so every saved snapshot of the session is a prefix of the later ones
// (autocal check_snapshot_extends).
export function createSpoolTrace(motorIds, { clock = 'collector.Date.now', replyStamped = false } = {}) {
  const ids = motorIds.map(Number);
  const forces = ids.map(() => null);
  const requested = ids.map(() => null);
  const outcomes = ids.map(() => null);
  const setpoints = ids.map(() => null);
  const trace = {
    session_id: randomUUID(),
    clock,
    encoder_rezeroed: false,
    read_count: 0,
    read: [],
    time_ms: [],
    angles_deg: ids.map(() => []),
    forces_n: ids.map(() => []),
    requested_forces_n: ids.map(() => []),
    command_outcomes: ids.map(() => []),
    setpoint_outcomes: ids.map(() => []),
    force_readings: [],
  };
  const streams = new Map();
  // One location per axis and scene generation, shared by that generation's streams on every clock.
  const generationLocations = new Map();
  const locationsOf = generation => {
    if (!generationLocations.has(generation)) generationLocations.set(generation, ids.map(() => null));
    return generationLocations.get(generation);
  };
  const blank = () => ids.map(() => trace.read.map(() => null));
  const streamFor = (snapshot, timing) => {
    const key = JSON.stringify([snapshot.generation, timing.clock]);
    if (!streams.has(key)) {
      const stream = {
        quantity: 'proximal_strand_tension', source: 'simulator', instrument: SNAPSHOT_INSTRUMENT,
        clock: timing.clock, alignment_tolerance_ms: 0, generation: snapshot.generation,
        locations: [...locationsOf(snapshot.generation)], inference: STRAND_MEAN_INFERENCE,
        values_n: blank(), sample_time_ms: blank(), sample_ids: blank(), strand_values_n: blank(),
      };
      streams.set(key, stream);
      trace.force_readings.push(stream);
    }
    return streams.get(key);
  };
  // An axis's location is set by the first membership seen in its generation, on any clock, whether
  // or not its tensions were available then. A later membership that differs is not a reading of it.
  const pushReadings = (snapshot, timing) => {
    const current = snapshot && timing.clock && streamFor(snapshot, timing);
    if (current) {
      const locations = locationsOf(snapshot.generation);
      snapshot.byAxis.forEach((reading, axis) => { locations[axis] ??= reading.location; });
      for (const stream of trace.force_readings) {
        if (stream.generation !== snapshot.generation) continue;
        locations.forEach((location, axis) => { stream.locations[axis] ??= location; });
      }
    }
    for (const stream of trace.force_readings) {
      ids.forEach((_, axis) => {
        const reading = stream === current ? snapshot.byAxis.get(axis) : undefined;
        const located = reading && JSON.stringify(reading.location) === JSON.stringify(stream.locations[axis]);
        const tensions = located ? reading.tensions : null;
        stream.values_n[axis].push(tensions && tensions.reduce((sum, value) => sum + value, 0) / tensions.length);
        stream.sample_time_ms[axis].push(tensions && timing.sampleTime);
        stream.sample_ids[axis].push(tensions && snapshot.step);
        stream.strand_values_n[axis].push(tensions);
      });
    }
  };
  const angles = ids.map(() => null);
  let last = null;
  const axes = line => (line.match(/\sP([-\d.:]+)/)?.[1] ?? '').split(':').map(id => ids.indexOf(Number(id)));
  const record = (line, reply, timeMs, observation) => {
    const words = line?.trim?.().split(/\s+/) ?? [];
    if (words[0] === 'M569.4') {
      const values = (line.match(/\sT([-\d.:eE+]+)/)?.[1] ?? '').split(':').map(Number);
      const targets = axes(line);
      const replies = forceModeOutcomes(reply, targets.length);
      targets.forEach((axis, i) => {
        const force = values.length === 1 ? values[0] : values[i];
        if (axis < 0 || !Number.isFinite(force)) return;
        requested[axis] = force;
        outcomes[axis] = replies[i];
        if (replies[i] === 'rejected') return;
        setpoints[axis] = replies[i];
        const position = replies[i] === 'position' || (replies[i] === 'unreported' && Math.abs(force) < MIN_FORCE_MODE_N);
        forces[axis] = position ? null : Math.round(Math.abs(force) * 1000) / 1000;
      });
    } else if (words[0] === 'M569.3' && words.includes('S')) {
      // A new encoder reference breaks the history autocal replays.
      if (trace.read.length) trace.encoder_rezeroed = true;
    } else if (words[0] === 'M569.3') {
      const read = parseEncoderReply(reply);
      const readAxes = axes(line);
      if (read.length !== readAxes.length || readAxes.includes(-1)) return;
      // The snapshot is optional metadata: anything malformed in it is an unavailable sample and
      // never costs the encoder row, so it is read before the trace state changes.
      let snapshot = null;
      let timing;
      try {
        snapshot = proximalStrands(observation, readAxes);
        timing = readTiming(observation, trace.clock, replyStamped, timeMs);
      } catch {
        snapshot = null;
        timing = readTiming(undefined, trace.clock, replyStamped, timeMs);
      }
      trace.read_count += 1;
      readAxes.forEach((axis, i) => { angles[axis] = read[i]; });
      const moved = !last || angles.some((angle, axis) => (
        (angle === null) !== (last.angles[axis] === null) || Math.abs(angle - last.angles[axis]) > MOTION_TOLERANCE_DEG));
      const same = (now, before) => now.every((value, axis) => value === before[axis]);
      if (!moved && same(forces, last.forces) && same(requested, last.requested) && same(outcomes, last.outcomes)
        && same(setpoints, last.setpoints)) return;
      last = { angles: [...angles], forces: [...forces], requested: [...requested], outcomes: [...outcomes],
        setpoints: [...setpoints] };
      pushReadings(snapshot, timing);
      trace.read.push(trace.read_count - 1);
      trace.time_ms.push(timing.readTime);
      angles.forEach((angle, axis) => trace.angles_deg[axis].push(angle));
      forces.forEach((force, axis) => trace.forces_n[axis].push(force));
      requested.forEach((force, axis) => trace.requested_forces_n[axis].push(force));
      outcomes.forEach((outcome, axis) => trace.command_outcomes[axis].push(outcome));
      setpoints.forEach((outcome, axis) => trace.setpoint_outcomes[axis].push(outcome));
    }
  };
  return { trace, record };
}
