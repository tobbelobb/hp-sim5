// Calibrated, then held-out COPacabana (DaRUS-4614) physics score.
//
// Fits 7 machine-instance kinematic/installation nuisance parameters (anisotropic
// anchor frame scale sx/sy/sz, home offset d0, encoder scale s_enc) plus 2
// training-only proximal-sensor friction terms (eta_lo, eta_up) on ONE PlaneA run
// (20_Std_Load13900, P1..P5) directly against the production WASM cable solver,
// leaving all simulator physics parameters (EA, radial flattening, strained storage,
// swivel pulleys, structural compliance, etc.) untouched from copacabana.usda.
//
// Then freezes the fitted 7 kinematic parameters and evaluates the simulator blind on:
//   1. The 7 held-out PlaneA experiments (35 poses across 13.9 & 29.1 kg, STD/APC25/50/75),
//   2. All 8 held-out 100 Hz CircPath trajectories (4,776 samples across 13.9 & 29.1 kg).
//
//   node scripts/reference_data/calibrate_4614_copacabana.mjs
import fs from 'node:fs';
import { pathToFileURL } from 'node:url';
import { findMachine } from '../../machines/catalog.js';
import { OpenText } from '../../src/js/usd/stage.js';
import { serializeUsdaSceneAst } from '../../src/js/usd/cable_scene_baker.js';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { SceneEntityInfoComponent, PositionComponent, EncoderComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { CableJointComponent } from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { cases as circPathCases, contract, readCase, score as scoreCircPath } from './circpath_contract.mjs';
import { applyCalibrationToStage, simulate as simulateCircPath } from './replay_4614_circpath.mjs';

const ROOT = new URL('../../', import.meta.url);
const { axes } = contract;
const XML_HOME_Z = 0.6;
const FORCE_WEIGHT_N = 12.0;

export const TRAIN_EXPERIMENT = '20_Std_Load13900';

// Physical ceilings and one-sided regression limits for the calibrated held-out score.
// Physics improvements lower these numbers; regressions beyond the margin fail CI.
export const CALIBRATED_LIMITS = {
  planeA_held_out_rms_mm: { absolute: 4.0, baseline: 2.32, margin: 0.5 },
  circpath_held_out_mean_rms_mm: { absolute: 10.0, baseline: 6.46, margin: 0.5 },
  planeA_case_rms_mm: 5.0,
  circpath_case_rms_mm: 12.0,
};

const LOWER_BOUNDS = [0.85, 0.85, 0.85, -0.3, -0.3, -0.3, 0.90, 0.0, 0.0];
const UPPER_BOUNDS = [1.15, 1.15, 1.15, 0.3, 0.3, 0.3, 1.10, 0.35, 0.35];

export function loadPlaneAExperiments() {
  const text = fs.readFileSync(new URL('tests/fixtures/reference_data/darus4614_planeA.csv', ROOT), 'utf8');
  const [headerLine, ...lines] = text.trim().split(/\r?\n/);
  const headers = headerLine.split(',');
  const col = name => {
    const idx = headers.indexOf(name);
    if (idx < 0) throw Error(`Missing column ${name} in darus4614_planeA.csv`);
    return idx;
  };
  const byExp = new Map();
  for (const line of lines) {
    if (!line.trim()) continue;
    const cells = line.split(',');
    const exp = cells[col('experiment')];
    if (!byExp.has(exp)) byExp.set(exp, []);
    byExp.get(exp).push({
      pose: cells[col('pose')],
      massKg: Number(cells[col('mass_kg')]),
      mode: cells[col('mode')],
      tar: [Number(cells[col('tar_x')]), Number(cells[col('tar_y')]), Number(cells[col('tar_z')])],
      raw: [Number(cells[col('raw_x')]), Number(cells[col('raw_y')]), Number(cells[col('raw_z')])],
      x: Array.from({ length: 8 }, (_, i) => Number(cells[col(`x${i}`)])),
      f: Array.from({ length: 8 }, (_, i) => Number(cells[col(`f${i}`)])),
    });
  }
  const experiments = [];
  for (const [id, rows] of byExp) {
    rows.sort((a, b) => Number(a.pose.slice(1)) - Number(b.pose.slice(1)));
    const raw0 = rows[0].raw;
    const x0 = rows[0].x;
    experiments.push({
      id,
      massKg: rows[0].massKg,
      mode: rows[0].mode,
      initialWinchForces: rows[0].f,
      poses: rows.slice(1).map((row, index) => ({
        pose: row.pose,
        tar: row.tar,
        dpMeas: row.raw.map((v, k) => v - raw0[k]),
        dxEnc: row.x.map((v, k) => v - x0[k]),
        moveSign: row.x.map((v, k) => Math.sign(v - rows[index].x[k])),
        fLog: row.f,
      })),
    });
  }
  return experiments;
}

function readSceneGeometry(sceneText) {
  const stage = OpenText(sceneText);
  const attr = (name, key) => {
    const prim = stage.GetPrimAtPath('/World/HangprinterScene/' + name);
    const found = prim?.statements.find(item => item.reference === key);
    if (!found) throw Error(`Missing COPacabana scene attribute ${name}.${key}`);
    return found.value;
  };
  const payload = attr('Payload', 'xformOp:translate');
  const refl = attr('Reflector', 'xformOp:translate');
  const xmlZOffset = XML_HOME_Z - payload[2];
  return {
    anchorsXml: axes.map(axis => {
      const p = attr('Anchor' + axis, 'xformOp:translate');
      return [p[0], p[1], p[2] + xmlZOffset];
    }),
    attachesLocal: axes.map(axis => {
      const p = attr('Attach' + axis, 'xformOp:translate');
      return [p[0] - payload[0], p[1] - payload[1], p[2] - payload[2]];
    }),
    swivelAxes: axes.map(axis => attr('Anchor' + axis, 'swivel:axis').slice()),
    pulleyRadii: axes.map(axis => attr('Anchor' + axis, 'radius')),
    reflLocal: [refl[0] - payload[0], refl[1] - payload[1], refl[2] - payload[2]],
    p0Xml: [payload[0], payload[1], payload[2] + xmlZOffset],
    ea: attr('CablePath' + axes[0], 'cablePath:stiffnessPerUnitLength'),
  };
}

function rotMatFromVec(rv) {
  const th = Math.hypot(rv[0], rv[1], rv[2]);
  if (th < 1e-12) return [[1, -rv[2], rv[1]], [rv[2], 1, -rv[0]], [-rv[1], rv[0], 1]];
  const x = rv[0] / th;
  const y = rv[1] / th;
  const z = rv[2] / th;
  const c = Math.cos(th);
  const s = Math.sin(th);
  const t = 1 - c;
  return [
    [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
    [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
    [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
  ];
}

function matVec(R, v) {
  return [
    R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
    R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
    R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
  ];
}

function pulleyIkOne(pos, R, anchor, attachLocal, swivelAxis, radius) {
  const arm = matVec(R, attachLocal);
  const attach = [pos[0] + arm[0], pos[1] + arm[1], pos[2] + arm[2]];
  const dx = attach[0] - anchor[0];
  const dy = attach[1] - anchor[1];
  const dz = attach[2] - anchor[2];
  const axial = dx * swivelAxis[0] + dy * swivelAxis[1] + dz * swivelAxis[2];
  const rx = dx - axial * swivelAxis[0];
  const ry = dy - axial * swivelAxis[1];
  const rz = dz - axial * swivelAxis[2];
  const dist = Math.hypot(rx, ry, rz);
  const dr = dist - radius;
  const thetaT = Math.atan2(axial, dr) + Math.acos(Math.max(-1, Math.min(1, radius / Math.hypot(dr, axial))));
  const beta = Math.PI - thetaT;
  const invD = 1 / dist;
  const ct = 1 + Math.cos(thetaT);
  const st = Math.sin(thetaT);
  const tx = anchor[0] + radius * (ct * rx * invD + st * swivelAxis[0]);
  const ty = anchor[1] + radius * (ct * ry * invD + st * swivelAxis[1]);
  const tz = anchor[2] + radius * (ct * rz * invD + st * swivelAxis[2]);
  const sx = tx - attach[0];
  const sy = ty - attach[1];
  const sz = tz - attach[2];
  const lSpan = Math.hypot(sx, sy, sz);
  return { lTot: lSpan + radius * beta, unit: [sx / lSpan, sy / lSpan, sz / lSpan], arm };
}

function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(M[r][col]) > Math.abs(M[pivot][col])) pivot = r;
    }
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const diag = M[col][col];
    if (Math.abs(diag) < 1e-18) return null;
    for (let c = col; c <= n; c++) M[col][c] /= diag;
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const factor = M[r][col];
      for (let c = col; c <= n; c++) M[r][c] -= factor * M[col][c];
    }
  }
  return M.map(row => row[n]);
}

function solveStaticPoseAnalytic(pInit, l0, anchors, geom, massKg) {
  let q = [pInit[0], pInit[1], pInit[2], 0, 0, 0];
  const gravity = [0, 0, -massKg * 9.81];
  function wrench(qv) {
    const pos = qv.slice(0, 3);
    const R = rotMatFromVec(qv.slice(3));
    const F = [gravity[0], gravity[1], gravity[2]];
    const M = [0, 0, 0];
    const forces = new Array(8);
    for (let i = 0; i < 8; i++) {
      const { lTot, unit, arm } = pulleyIkOne(
        pos, R, anchors[i], geom.attachesLocal[i], geom.swivelAxes[i], geom.pulleyRadii[i],
      );
      const f = geom.ea * Math.max(0, (lTot - l0[i]) / l0[i]);
      forces[i] = f;
      const fx = unit[0] * f;
      const fy = unit[1] * f;
      const fz = unit[2] * f;
      F[0] += fx;
      F[1] += fy;
      F[2] += fz;
      M[0] += arm[1] * fz - arm[2] * fy;
      M[1] += arm[2] * fx - arm[0] * fz;
      M[2] += arm[0] * fy - arm[1] * fx;
    }
    return { w: [...F, ...M], R, forces };
  }
  for (let it = 0; it < 25; it++) {
    const { w } = wrench(q);
    const norm0 = Math.hypot(...w);
    if (norm0 < 1e-8) break;
    const J = Array.from({ length: 6 }, () => new Array(6));
    for (let j = 0; j < 6; j++) {
      const h = 1e-6;
      const qp = q.slice();
      qp[j] += h;
      const wp = wrench(qp).w;
      for (let i = 0; i < 6; i++) J[i][j] = (wp[i] - w[i]) / h;
    }
    const dq = solveLinear(J, w.map(v => -v));
    if (!dq) break;
    let alpha = 1;
    while (alpha > 1e-4) {
      const qn = q.map((v, j) => v + alpha * dq[j]);
      if (Math.hypot(...wrench(qn).w) < norm0) {
        q = qn;
        break;
      }
      alpha *= 0.5;
    }
    if (Math.hypot(...dq) * alpha < 1e-10) break;
  }
  const { R, forces } = wrench(q);
  return { pos: q.slice(0, 3), R, forces };
}

function fitBoundedLM(residualFn, x0, lower, upper, { maxIter, stepSizes, tol }) {
  const n = x0.length;
  let x = x0.slice();
  let r = residualFn(x);
  let cost = 0.5 * r.reduce((s, v) => s + v * v, 0);
  let lambda = 1e-3;
  for (let iter = 0; iter < maxIter; iter++) {
    const m = r.length;
    const J = Array.from({ length: m }, () => new Array(n));
    for (let j = 0; j < n; j++) {
      const h = stepSizes[j];
      const xp = x.slice();
      xp[j] = x[j] + h <= upper[j] ? x[j] + h : x[j] - h;
      const rp = residualFn(xp);
      const span = xp[j] - x[j];
      for (let i = 0; i < m; i++) J[i][j] = (rp[i] - r[i]) / span;
    }
    const JTJ = Array.from({ length: n }, () => new Array(n).fill(0));
    const JTr = new Array(n).fill(0);
    for (let i = 0; i < m; i++) {
      for (let j = 0; j < n; j++) {
        JTr[j] += J[i][j] * r[i];
        for (let k = j; k < n; k++) JTJ[j][k] += J[i][j] * J[i][k];
      }
    }
    for (let j = 0; j < n; j++) {
      for (let k = 0; k < j; k++) JTJ[j][k] = JTJ[k][j];
    }

    let accepted = false;
    for (let tries = 0; tries < 10; tries++) {
      const A = JTJ.map((row, j) => row.map((v, k) => v + (j === k ? lambda * Math.max(v, 1e-6) : 0)));
      const dx = solveLinear(A, JTr.map(v => -v));
      if (!dx) {
        lambda *= 10;
        continue;
      }
      const xNew = x.map((v, j) => Math.max(lower[j], Math.min(upper[j], v + dx[j])));
      const rNew = residualFn(xNew);
      const costNew = 0.5 * rNew.reduce((s, v) => s + v * v, 0);
      if (costNew < cost) {
        const relImprove = (cost - costNew) / Math.max(cost, 1e-12);
        x = xNew;
        r = rNew;
        cost = costNew;
        lambda = Math.max(1e-8, lambda / 3);
        accepted = true;
        if (relImprove < tol) return { x, cost, iterations: iter + 1 };
        break;
      }
      lambda *= 5;
    }
    if (!accepted) break;
  }
  return { x, cost, iterations: maxIter };
}

function analyticWarmStart(trainExp, geom) {
  const x0 = [1, 1, 1, 0, 0, 0, 1, 0.04, 0.12];
  const stepSizes = new Array(9).fill(1e-5);
  const I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  return fitBoundedLM(theta => {
    const [sx, sy, sz, d0x, d0y, d0z, sEnc, etaLo, etaUp] = theta;
    const anchors = geom.anchorsXml.map(a => [a[0] * sx, a[1] * sy, a[2] * sz]);
    const p0 = [geom.p0Xml[0] + d0x, geom.p0Xml[1] + d0y, geom.p0Xml[2] + d0z];
    const lP0 = anchors.map((a, i) => pulleyIkOne(
      p0, I, a, geom.attachesLocal[i], geom.swivelAxes[i], geom.pulleyRadii[i],
    ).lTot);
    const f0 = trainExp.initialWinchForces.map(f => f * Math.SQRT2);
    const l0AtP0 = lP0.map((l, i) => l / (1 + f0[i] / geom.ea));
    const reflP0 = [p0[0] + geom.reflLocal[0], p0[1] + geom.reflLocal[1], p0[2] + geom.reflLocal[2]];
    const out = [];
    for (const pose of trainExp.poses) {
      const l0k = l0AtP0.map((l, i) => l + (sEnc * pose.dxEnc[i]) / (1 + f0[i] / geom.ea));
      const { pos, R, forces } = solveStaticPoseAnalytic(
        [pose.tar[0] + d0x, pose.tar[1] + d0y, pose.tar[2] + d0z], l0k, anchors, geom, trainExp.massKg,
      );
      const rWorld = matVec(R, geom.reflLocal);
      const refl = [pos[0] + rWorld[0], pos[1] + rWorld[1], pos[2] + rWorld[2]];
      for (let k = 0; k < 3; k++) out.push((refl[k] - reflP0[k] - pose.dpMeas[k]) * 1000);
      for (let i = 0; i < 8; i++) {
        const eta = i < 4 ? etaUp : etaLo;
        const factor = pose.moveSign[i] < 0 ? (1 + eta) : (1 / (1 + eta));
        out.push(((forces[i] * factor) / Math.SQRT2 - pose.fLog[i]) / FORCE_WEIGHT_N);
      }
    }
    return out;
  }, x0, LOWER_BOUNDS, UPPER_BOUNDS, { maxIter: 30, stepSizes, tol: 1e-8 });
}

function buildPlaneAScene(sceneText, exp, calibration) {
  const stage = OpenText(sceneText);
  const attribute = applyCalibrationToStage(stage, calibration);
  const homeOffset = calibration?.homeOffsetM ?? [0, 0, 0];
  for (const name of ['Payload', 'Reflector', ...axes.map(axis => 'Attach' + axis)]) {
    const position = attribute(name, 'xformOp:translate');
    position.value = position.value.map((x, i) => x + homeOffset[i]);
  }
  attribute('Payload', 'physics:mass').value = exp.massKg;
  const radii = axes.map(axis => attribute('Spool' + axis, 'radius').value);
  axes.forEach((axis, i) => {
    const force = exp.initialWinchForces[i] * Math.SQRT2;
    for (const field of ['initialTension', 'initialStorageTension']) {
      attribute('CablePath' + axis, 'cablePath:' + field).value = force;
    }
  });
  return { source: serializeUsdaSceneAst(stage.ast), radii };
}

export function evaluatePlaneAExperiment(exp, calibration, context, { moveSteps = 500, settleSteps = 1600 } = {}) {
  const encoderScale = calibration?.encoderScale ?? 1;
  const etaLo = calibration?.routingLossLower ?? 0;
  const etaUp = calibration?.routingLossUpper ?? 0;
  const { source, radii } = buildPlaneAScene(context.sceneText, exp, calibration);
  const backend = new WasmPhysicsEngine(context.wasmModule);
  try {
    const { world, remote, dt } = createHeadlessWorld(source, {
      cableSolverBackend: backend,
      lineLayeringEnabled: context.machine.line_layering,
      kinematicMotors: true,
    });
    const named = new Map(world.query([SceneEntityInfoComponent]).map(id =>
      [world.getComponent(id, SceneEntityInfoComponent).name, id]));
    const pos = world.getComponent(named.get('Reflector'), PositionComponent).pos;
    const encoders = axes.map(axis => world.getComponent(named.get('Spool' + axis), EncoderComponent));
    const joints = axes.map(axis => world.getComponent(named.get(`Joint${axis}_1`), CableJointComponent));
    for (let i = 0; i < 300; i++) world.update(dt);
    const reflP0 = [pos.x, pos.y, pos.z];
    let prevDx = new Array(8).fill(0);
    const posErrsMm = [];
    const platformForcesOverSqrt2 = [];
    const forceErrsLoggedN = [];
    const poseErrors = {};
    let peakMm = 0;

    for (const pose of exp.poses) {
      const targetDx = pose.dxEnc.map(v => v * encoderScale);
      for (let step = 1; step <= moveSteps; step++) {
        const alpha = 0.5 * (1 - Math.cos(Math.PI * step / moveSteps));
        const command = { type: 'Move' };
        axes.forEach((axis, k) => {
          command[axis] = (prevDx[k] + (targetDx[k] - prevDx[k]) * alpha) / radii[k];
        });
        remote.addCommand(command);
        world.update(dt);
        if (encoders.some((enc, k) => !(Math.abs(enc.angle - command[axes[k]]) <= 1e-9))) {
          throw Error(`Encoder drive mismatch on ${exp.id} ${pose.pose}`);
        }
      }
      for (let i = 0; i < settleSteps; i++) world.update(dt);
      if (world.getResource('errorState')?.hasError) {
        throw Error(`Solver failed on ${exp.id} ${pose.pose}`);
      }
      const errMm = [
        (pos.x - reflP0[0] - pose.dpMeas[0]) * 1000,
        (pos.y - reflP0[1] - pose.dpMeas[1]) * 1000,
        (pos.z - reflP0[2] - pose.dpMeas[2]) * 1000,
      ];
      posErrsMm.push(...errMm);
      const normMm = Math.hypot(...errMm);
      peakMm = Math.max(peakMm, normMm);
      poseErrors[pose.pose] = normMm;
      joints.forEach((joint, k) => {
        const fPlat = joint.constraintForceMagnitude / Math.SQRT2;
        platformForcesOverSqrt2.push(fPlat);
        const eta = k < 4 ? etaUp : etaLo;
        const factor = pose.moveSign[k] < 0 ? (1 + eta) : (1 / (1 + eta));
        forceErrsLoggedN.push(fPlat * factor - pose.fLog[k]);
      });
      prevDx = targetDx;
    }

    const poseNorms = Object.values(poseErrors);
    const reflectorRmsMm = Math.sqrt(poseNorms.reduce((s, v) => s + v * v, 0) / poseNorms.length);
    const forceRmsLoggedN = Math.sqrt(
      forceErrsLoggedN.reduce((s, v) => s + v * v, 0) / forceErrsLoggedN.length,
    );
    return {
      case: exp.id,
      reflector_rms_mm: reflectorRmsMm,
      reflector_max_mm: peakMm,
      force_rms_logged_N: forceRmsLoggedN,
      poses: poseErrors,
      posErrsMm,
      platformForcesOverSqrt2,
    };
  } finally {
    backend.dispose();
  }
}

function unpackParams(theta) {
  return {
    anchorScale: [theta[0], theta[1], theta[2]],
    homeOffsetM: [theta[3], theta[4], theta[5]],
    encoderScale: theta[6],
    routingLossLower: theta[7],
    routingLossUpper: theta[8],
  };
}

export function calibrateOnPlaneA(trainExp, context) {
  const geom = readSceneGeometry(context.sceneText);
  const warm = analyticWarmStart(trainExp, geom);
  const stepSizes = [1e-3, 1e-3, 1e-3, 2e-3, 2e-3, 2e-3, 1e-3, 2e-3, 2e-3];
  // Cache WASM output by the 7 geometric parameters so perturbing eta_lo/eta_up needs no extra solve.
  let cacheKey = null;
  let cacheEval = null;
  const residual = theta => {
    const key = theta.slice(0, 7).join(',');
    if (key !== cacheKey) {
      cacheKey = key;
      cacheEval = evaluatePlaneAExperiment(trainExp, unpackParams(theta), context);
    }
    const etaLo = theta[7];
    const etaUp = theta[8];
    const forceRes = [];
    let idx = 0;
    for (const pose of trainExp.poses) {
      for (let k = 0; k < 8; k++) {
        const eta = k < 4 ? etaUp : etaLo;
        const factor = pose.moveSign[k] < 0 ? (1 + eta) : (1 / (1 + eta));
        forceRes.push((cacheEval.platformForcesOverSqrt2[idx] * factor - pose.fLog[k]) / FORCE_WEIGHT_N);
        idx++;
      }
    }
    return [...cacheEval.posErrsMm, ...forceRes];
  };
  const refined = fitBoundedLM(residual, warm.x, LOWER_BOUNDS, UPPER_BOUNDS, {
    maxIter: 8, stepSizes, tol: 1e-4,
  });
  return { calibration: unpackParams(refined.x), wasmIterations: refined.iterations };
}

export function calibratedLimitFailures(summary) {
  const failures = [];
  for (const key of ['planeA_held_out_rms_mm', 'circpath_held_out_mean_rms_mm']) {
    const spec = CALIBRATED_LIMITS[key];
    const limit = Math.min(spec.absolute, spec.baseline + spec.margin);
    const value = key === 'planeA_held_out_rms_mm'
      ? summary.planeA_held_out?.rms_mm
      : summary.circpath_held_out?.mean_rms_mm;
    if (!(value <= limit)) {
      failures.push(`${key} = ${value} exceeds ${limit}`);
    }
  }
  for (const [id, entry] of Object.entries(summary.planeA_held_out?.cases ?? {})) {
    if (!(entry.reflector_rms_mm <= CALIBRATED_LIMITS.planeA_case_rms_mm)) {
      failures.push(`PlaneA held-out ${id}: ${entry.reflector_rms_mm} exceeds ${CALIBRATED_LIMITS.planeA_case_rms_mm}`);
    }
  }
  for (const [id, entry] of Object.entries(summary.circpath_held_out?.cases ?? {})) {
    if (!(entry.reflector_rms_mm <= CALIBRATED_LIMITS.circpath_case_rms_mm)) {
      failures.push(`CircPath held-out ${id}: ${entry.reflector_rms_mm} exceeds ${CALIBRATED_LIMITS.circpath_case_rms_mm}`);
    }
  }
  return failures;
}

export function runCalibratedHoldout() {
  const machine = findMachine(contract.machine);
  const sceneText = fs.readFileSync(new URL(machine.scene, ROOT), 'utf8');
  const wasmModule = new WebAssembly.Module(fs.readFileSync(new URL('public/wasm/cable_solver.wasm', ROOT)));
  const context = { machine, sceneText, wasmModule };
  const experiments = loadPlaneAExperiments();
  const trainExp = experiments.find(exp => exp.id === TRAIN_EXPERIMENT);
  if (!trainExp) throw Error(`Missing training experiment ${TRAIN_EXPERIMENT}`);
  const heldOutExps = experiments.filter(exp => exp.id !== TRAIN_EXPERIMENT);

  const { calibration, wasmIterations } = calibrateOnPlaneA(trainExp, context);
  const trainEval = evaluatePlaneAExperiment(trainExp, calibration, context);

  const planeACases = {};
  const planeASq = [];
  const planeAForceSq = [];
  for (const exp of heldOutExps) {
    const res = evaluatePlaneAExperiment(exp, calibration, context);
    const accepted = res.reflector_rms_mm <= CALIBRATED_LIMITS.planeA_case_rms_mm;
    planeACases[exp.id] = {
      reflector_rms_mm: res.reflector_rms_mm,
      reflector_max_mm: res.reflector_max_mm,
      force_rms_logged_N: res.force_rms_logged_N,
      accepted,
    };
    planeASq.push(res.reflector_rms_mm ** 2);
    planeAForceSq.push(res.force_rms_logged_N ** 2);
  }
  const planeAHeldOutRmsMm = Math.sqrt(planeASq.reduce((s, v) => s + v, 0) / planeASq.length);
  const planeAHeldOutForceRmsN = Math.sqrt(planeAForceSq.reduce((s, v) => s + v, 0) / planeAForceSq.length);

  const circCases = {};
  const circRmsList = [];
  const circCalibration = {
    anchorScale: calibration.anchorScale,
    homeOffsetM: calibration.homeOffsetM,
    encoderScale: calibration.encoderScale,
  };
  for (const spec of circPathCases) {
    const recording = readCase(spec.id);
    const scored = scoreCircPath(recording, simulateCircPath(recording.drive, circCalibration));
    const accepted = scored.reflector_rms_mm <= CALIBRATED_LIMITS.circpath_case_rms_mm;
    circCases[spec.id] = {
      reflector_rms_mm: scored.reflector_rms_mm,
      reflector_max_mm: scored.reflector_max_mm,
      accepted,
    };
    circRmsList.push(scored.reflector_rms_mm);
  }
  const circMeanRmsMm = circRmsList.reduce((s, v) => s + v, 0) / circRmsList.length;

  const summary = {
    train_case: TRAIN_EXPERIMENT,
    wasm_iterations: wasmIterations,
    params: {
      anchor_scale: calibration.anchorScale,
      home_offset_m: calibration.homeOffsetM,
      encoder_scale: calibration.encoderScale,
      routing_loss_lower: calibration.routingLossLower,
      routing_loss_upper: calibration.routingLossUpper,
    },
    train: {
      reflector_rms_mm: trainEval.reflector_rms_mm,
      reflector_max_mm: trainEval.reflector_max_mm,
      force_rms_logged_N: trainEval.force_rms_logged_N,
    },
    planeA_held_out: {
      rms_mm: planeAHeldOutRmsMm,
      force_rms_logged_N: planeAHeldOutForceRmsN,
      accepted: false,
      cases: planeACases,
    },
    circpath_held_out: {
      mean_rms_mm: circMeanRmsMm,
      accepted: false,
      cases: circCases,
    },
  };
  const failures = calibratedLimitFailures(summary);
  const planeALimit = Math.min(
    CALIBRATED_LIMITS.planeA_held_out_rms_mm.absolute,
    CALIBRATED_LIMITS.planeA_held_out_rms_mm.baseline + CALIBRATED_LIMITS.planeA_held_out_rms_mm.margin,
  );
  const circLimit = Math.min(
    CALIBRATED_LIMITS.circpath_held_out_mean_rms_mm.absolute,
    CALIBRATED_LIMITS.circpath_held_out_mean_rms_mm.baseline + CALIBRATED_LIMITS.circpath_held_out_mean_rms_mm.margin,
  );
  summary.planeA_held_out.accepted = planeAHeldOutRmsMm <= planeALimit
    && Object.values(planeACases).every(entry => entry.accepted);
  summary.circpath_held_out.accepted = circMeanRmsMm <= circLimit
    && Object.values(circCases).every(entry => entry.accepted);
  summary.accepted = failures.length === 0;
  return summary;
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const result = runCalibratedHoldout();
  console.log(JSON.stringify(result, null, 2));
  const failures = calibratedLimitFailures(result);
  if (failures.length > 0) {
    throw Error(`Calibrated COPacabana holdout exceeded limits: ${failures.join('; ')}`);
  }
}
