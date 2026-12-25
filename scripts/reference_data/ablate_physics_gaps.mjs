// Reproducible physics-gap ablation suite for hp-sim5.
//
// Measures how much toggling or perturbing each physical effect changes:
//   1. Print accuracy: paired step-by-step 3D nozzle-tip displacement (mm) on
//      HP4 Print Logo (10,000 steps = 20 s of real printing), plus numerical
//      substep noise floor (1 vs 4 substeps).
//   2. Held-out hardware error: COPacabana (DaRUS-4614) calibrated holdout
//      (7 held-out PlaneA runs + 8 held-out 100 Hz CircPath trajectories),
//      re-fitting the 7 machine-instance kinematic nuisances on 20_Std_Load13900
//      for every physics variant so non-absorbable physical effects stand out.
//
// Usage:
//   node scripts/reference_data/ablate_physics_gaps.mjs [--suite print|copacabana|all]
//        [--out path/to/results.json] [--resume]
import fs from 'node:fs';
import path from 'node:path';
import { parseArgs } from 'node:util';
import { pathToFileURL } from 'node:url';
import { findMachine } from '../../machines/catalog.js';
import { OpenText } from '../../src/js/usd/stage.js';
import { bakeCableSceneUsdaSource, serializeUsdaSceneAst } from '../../src/js/usd/cable_scene_baker.js';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { ExtruderComponent } from '../../hp-sim-3d/app/hangprinter_extruder.js';
import { QualityMonitor } from '../../hp-sim-3d/app/quality-monitor.js';
import { parseGcodeText } from '../../hp-sim-3d/app/inspectionToolsController.js';
import { getMachineMotorDiagnostics } from '../../hp-sim-3d/app/motor-diagnostics.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';
import {
  OrientationComponent,
  PositionComponent,
  RigidBodyComponent,
  SceneEntityInfoComponent,
  EncoderComponent,
} from '../../src/js/cable_joints_3d/ecs.js';
import { CableJointComponent } from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { Readable } from 'node:stream';
import { parseRrfMotorAxisMapFromConfigText } from '../../integrations/rrf/rrfFirmwareModel.js';
import { detectFileFormat } from '../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledPrefix } from '../../integrations/shared/scheduledCommands.js';
import { cases as circPathCases, contract, readCase, score as scoreCircPath } from './circpath_contract.mjs';
import { applyCalibrationToStage } from './replay_4614_circpath.mjs';
import {
  TRAIN_EXPERIMENT,
  calibrateOnPlaneA,
  evaluatePlaneAExperiment,
  loadPlaneAExperiments,
} from './calibrate_4614_copacabana.mjs';

const ROOT = new URL('../../', import.meta.url);
const PRINT_STEPS = 10000;
const HP4_LIFT_M = 0.15;

// --- Scene mutation helpers --------------------------------------------------

function setAttrInBlock(sceneText, attrName, valueStr) {
  const re = new RegExp(`(custom\\s+\\w+\\s+${attrName.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}\\s*=\\s*)([^\\n]+)`, 'g');
  let count = 0;
  const out = sceneText.replace(re, (_, prefix) => {
    count++;
    return `${prefix}${valueStr}`;
  });
  return { text: out, count };
}

function removeAttr(sceneText, attrName) {
  const re = new RegExp(`^.*\\b${attrName.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}\\b.*\\n`, 'gm');
  return sceneText.replace(re, '');
}

function insertAfterAttr(sceneText, anchorAttr, lines) {
  const re = new RegExp(`^([ \\t]*)(custom\\s+\\w+\\s+${anchorAttr.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}\\s*=\\s*[^\\n]+)`, 'gm');
  return sceneText.replace(re, (_, indent, line) => `${indent}${line}\n${lines.map(l => `${indent}${l}`).join('\n')}`);
}

function setMaterialFriction(sceneText, materialName, mu) {
  const blockRe = new RegExp(`(def\\s+Material\\s+"${materialName}"[\\s\\S]*?\\{)([\\s\\S]*?)(\\n\\s*\\})`, 'm');
  return sceneText.replace(blockRe, (_, head, body, tail) => {
    const updated = body
      .replace(/(float\s+physics:staticFriction\s*=\s*)([^\n]+)/, `$1${mu}`)
      .replace(/(float\s+physics:dynamicFriction\s*=\s*)([^\n]+)/, `$1${mu}`);
    return `${head}${updated}${tail}`;
  });
}

function addBearingFrictionToWheels(sceneText, torqueNm) {
  // Attach bearing:frictionTorque to every Circle prim whose ecs:tags include "Wheel" or "Swivel".
  return sceneText.replace(
    /(^[ \t]*)(token\[\]\s+ecs:tags\s*=\s*\[[^\]]*"(?:Wheel|Swivel)"[^\]]*\])/gm,
    (_, indent, line) => `${indent}${line}\n${indent}custom double bearing:frictionTorque = ${torqueNm}`,
  );
}

function scaleAttrNumeric(sceneText, attrName, factor) {
  const re = new RegExp(`(custom\\s+\\w+\\s+${attrName.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}\\s*=\\s*)([^\\n]+)`, 'g');
  return sceneText.replace(re, (_, prefix, raw) => {
    const v = Number(raw.trim());
    if (!Number.isFinite(v)) throw new Error(`Non-numeric ${attrName}: ${raw}`);
    return `${prefix}${v * factor}`;
  });
}

function walkPrims(node, fn) {
  if (!node || !Array.isArray(node.statements)) return;
  for (const stmt of node.statements) {
    if (stmt.type === 'definition') {
      fn(stmt);
      walkPrims(stmt, fn);
    }
  }
}

function lowerRaisedHp4(sceneText, liftM = HP4_LIFT_M) {
  // Lower anchors, spools, wheels and effector by liftM, and raise Extruder/Tip local Z by +liftM
  // so nozzle tip remains at Z = 0 at home (exact control described in tool-mechanics.md).
  const stage = OpenText(sceneText);
  const rootPrim = stage.GetPrimAtPath('/World/HangprinterScene');
  let shiftedWorld = 0;
  let shiftedTip = 0;
  walkPrims(rootPrim, prim => {
    for (const stmt of prim.statements ?? []) {
      if (stmt.type === 'declaration' && stmt.reference === 'xformOp:translate' && Array.isArray(stmt.value) && stmt.value.length === 3) {
        if (prim.name === 'Tip') {
          stmt.value = [stmt.value[0], stmt.value[1], stmt.value[2] + liftM];
          shiftedTip++;
        } else if (prim.name !== 'Extruder' && prim.name !== 'ColdEnd') {
          stmt.value = [stmt.value[0], stmt.value[1], stmt.value[2] - liftM];
          shiftedWorld++;
        }
      }
    }
  });
  if (shiftedTip !== 1 || shiftedWorld < 20) {
    throw new Error(`lowerRaisedHp4 mutated unexpected prim counts (tip=${shiftedTip}, world=${shiftedWorld})`);
  }
  return serializeUsdaSceneAst(stage.ast);
}

function applyThermalDriftBaked(sceneText, lineLayeringEnabled, strainDelta) {
  const baked = bakeCableSceneUsdaSource(sceneText, lineLayeringEnabled
    ? {} : { cablePathHalfWidthOverride: 0, deriveAll: true }).source;
  const stage = OpenText(baked);
  const rootPrim = stage.GetPrimAtPath('/World/HangprinterScene');
  let count = 0;
  walkPrims(rootPrim, prim => {
    for (const stmt of prim.statements ?? []) {
      if (stmt.type === 'declaration' && stmt.reference === 'restLength' && typeof stmt.value === 'number') {
        stmt.value = stmt.value * (1 + strainDelta);
        count++;
      }
    }
  });
  if (count < 4) throw new Error(`applyThermalDriftBaked mutated too few restLength joints (${count})`);
  return serializeUsdaSceneAst(stage.ast);
}

// --- Print accuracy harness (HP4 Logo 10,000 steps) --------------------------

let cachedLogoRef = null;
function logoReferenceSegments() {
  if (!cachedLogoRef) {
    const gcodeText = fs.readFileSync(new URL('public/gcode/Hangprinter_logo6.gcode', ROOT), 'utf8');
    cachedLogoRef = parseGcodeText(gcodeText).segments.map(segment => ({
      start: segment.start.map(v => v * 0.001),
      end: segment.end.map(v => v * 0.001),
      extrusion: segment.extrusion,
    }));
  }
  return cachedLogoRef;
}

async function loadHp4LogoCommands(machineId = 'hp4', steps = PRINT_STEPS) {
  const machine = findMachine(machineId);
  const gcode = 'public/gcode/Hangprinter_logo6.gcode';
  const commandPath = machine.compiled_commands[gcode].rrf;
  const commandUrl = new URL(commandPath, ROOT);
  const rrfCfg = fs.readFileSync(new URL(machine.rrf_config, ROOT), 'utf8');
  return scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(commandUrl)), detectFileFormat(commandPath), {
    dt: 0.002,
    driverToAxis: parseRrfMotorAxisMapFromConfigText(rrfCfg),
    maxSteps: steps,
  });
}

function runHp4Print(sceneText, commands, {
  lineLayeringEnabled = false,
  closedLoopMotorsEnabled = false,
  closedLoopServoSpeedup = Infinity,
  physicsSubsteps = 1,
  printContact = false,
  baked = false,
  steps = PRINT_STEPS,
} = {}) {
  const { world, remote, dt } = createHeadlessWorld(sceneText, {
    lineLayeringEnabled,
    closedLoopMotorsEnabled,
    closedLoopServoSpeedup,
    physicsSubsteps,
    printContact,
    baked,
  });
  try {
    const monitor = new QualityMonitor();
    monitor.setReferenceSegments(logoReferenceSegments());
    monitor.setEnabled(false);
    monitor.setMotorDiagnosticsProvider(() => getMachineMotorDiagnostics(world));
    remote.setExtrusionListener(event => monitor.recordExtrusion({ pos: event.pos, length: event.length }));
    remote.commands = scheduledPrefix(commands, steps);

    const body = world.query([RigidBodyComponent])[0];
    const [extruderId] = world.query([ExtruderComponent]);
    const extruder = world.getComponent(extruderId, ExtruderComponent);
    const tipTrace = new Float64Array(steps * 3);
    const bodyTrace = new Float64Array(steps * 3);

    let maxTiltRad = 0;
    let tiltSqSum = 0;
    let rotTipSqSum = 0;
    let rotTipMaxM = 0;
    let slackSteps = 0;
    let totalStrandSamples = 0;
    let slackStrandSamples = 0;

    // Local tip offset in carriage frame (vertical lever arm for tilt check).
    let tipLocalZ = null;

    const jointIds = world.query([CableJointComponent]);
    const started = performance.now();

    for (let step = 0; step < steps; step++) {
      world.update(dt);
      const p = world.getComponent(body, PositionComponent).pos;
      const q = world.getComponent(body, OrientationComponent).quaternion;
      const tip = extruder.tipPos;
      if (tipLocalZ === null) {
        const offsets = Object.values(extruder.tipOffsets ?? {});
        tipLocalZ = offsets.length > 0 && Number.isFinite(offsets[0]?.z) ? offsets[0].z : (tip.z - p.z);
      }
      const base = step * 3;
      tipTrace[base] = tip.x;
      tipTrace[base + 1] = tip.y;
      tipTrace[base + 2] = tip.z;
      bodyTrace[base] = p.x;
      bodyTrace[base + 1] = p.y;
      bodyTrace[base + 2] = p.z;

      const tilt = 2 * Math.asin(Math.min(1, Math.hypot(q.x, q.y)));
      if (tilt > maxTiltRad) maxTiltRad = tilt;
      tiltSqSum += tilt * tilt;
      // Tip shift caused by carriage rotation alone: tip - (bodyPos + local0).
      // Since local0 = (0, 0, tipLocalZ), R*local0 - local0 has magnitude 2*|tipLocalZ|*sin(tilt/2).
      const rotShift = 2 * Math.abs(tipLocalZ) * Math.sin(tilt / 2);
      rotTipSqSum += rotShift * rotShift;
      if (rotShift > rotTipMaxM) rotTipMaxM = rotShift;

      let anySlack = false;
      for (const jid of jointIds) {
        const j = world.getComponent(jid, CableJointComponent);
        if (Number.isFinite(j.tension)) {
          totalStrandSamples++;
          if (j.tension < 0.1) {
            slackStrandSamples++;
            anySlack = true;
          }
        }
      }
      if (anySlack) slackSteps++;
    }

    const wallSeconds = (performance.now() - started) / 1000;
    monitor.setEnabled(true);
    monitor.runFinalCheck();
    const metrics = monitor.getMetrics();
    const motors = getMachineMotorDiagnostics(world);
    return {
      tipTrace,
      bodyTrace,
      wallSeconds,
      trackingRmsMm: (metrics.trackingRms ?? 0) * 1000,
      shapeRmsMm: (metrics.shapeRms ?? 0) * 1000,
      contourMaxMm: (metrics.contourMax ?? 0) * 1000,
      missedSteps: motors.totalMissedSteps ?? 0,
      maxTiltDeg: maxTiltRad * 180 / Math.PI,
      rmsTiltDeg: Math.sqrt(tiltSqSum / steps) * 180 / Math.PI,
      rotTipRmsMm: Math.sqrt(rotTipSqSum / steps) * 1000,
      rotTipMaxMm: rotTipMaxM * 1000,
      slackStepFraction: slackSteps / steps,
      slackStrandFraction: totalStrandSamples > 0 ? slackStrandSamples / totalStrandSamples : 0,
    };
  } finally {
    world.getResource('cableSolverBackend')?.dispose();
  }
}

function compareTracesMm(a, b) {
  const n = Math.min(a.length, b.length) / 3;
  let sq = 0;
  let maxSq = 0;
  for (let i = 0; i < n; i++) {
    const dx = a[i * 3] - b[i * 3];
    const dy = a[i * 3 + 1] - b[i * 3 + 1];
    const dz = a[i * 3 + 2] - b[i * 3 + 2];
    const d2 = dx * dx + dy * dy + dz * dz;
    sq += d2;
    if (d2 > maxSq) maxSq = d2;
  }
  return {
    rms_mm: Math.sqrt(sq / n) * 1000,
    max_mm: Math.sqrt(maxSq) * 1000,
  };
}

async function runPrintSuite(results, save) {
  const machine = findMachine('hp4');
  const baseScene = fs.readFileSync(new URL(machine.scene, ROOT), 'utf8');
  const hp4Commands = await loadHp4LogoCommands('hp4', PRINT_STEPS);
  const layeredCommands = await loadHp4LogoCommands('hp4_w_line_layers', PRINT_STEPS);
  const layered = machine.line_layering; // false for stock hp4
  console.log(`Running print-accuracy baseline (HP4 Logo, open-loop, layering=${layered}, ${PRINT_STEPS} steps)...`);
  const openBase = runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered, physicsSubsteps: 1 });
  console.log(`  open-loop baseline: trackingRms=${openBase.trackingRmsMm.toFixed(4)} mm, shapeRms=${openBase.shapeRmsMm.toFixed(4)} mm, rotTipMax=${openBase.rotTipMaxMm.toFixed(4)} mm (${openBase.wallSeconds.toFixed(2)}s)`);

  console.log('Running print-accuracy closed-loop baseline (perfect tracking)...');
  const closedBase = runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: true, closedLoopServoSpeedup: Infinity, lineLayeringEnabled: layered, physicsSubsteps: 1 });
  console.log(`  closed-loop baseline: trackingRms=${closedBase.trackingRmsMm.toFixed(4)} mm, shapeRms=${closedBase.shapeRmsMm.toFixed(4)} mm (${closedBase.wallSeconds.toFixed(2)}s)`);

  results.print_baselines = {
    open_loop: {
      tracking_rms_mm: openBase.trackingRmsMm,
      shape_rms_mm: openBase.shapeRmsMm,
      contour_max_mm: openBase.contourMaxMm,
      missed_steps: openBase.missedSteps,
      max_tilt_deg: openBase.maxTiltDeg,
      rms_tilt_deg: openBase.rmsTiltDeg,
      rot_tip_rms_mm: openBase.rotTipRmsMm,
      rot_tip_max_mm: openBase.rotTipMaxMm,
      slack_step_fraction: openBase.slackStepFraction,
      slack_strand_fraction: openBase.slackStrandFraction,
    },
    closed_loop_perfect: {
      tracking_rms_mm: closedBase.trackingRmsMm,
      shape_rms_mm: closedBase.shapeRmsMm,
      contour_max_mm: closedBase.contourMaxMm,
    },
  };

  // Record A8 direct observation from stock open-loop print.
  results.print.A8_rotation_and_slack = {
    gap: 'A8',
    description: 'Carriage rotation contribution to tip error and slack strand incidence on current HP4 Logo',
    tip_rms_mm: openBase.rotTipRmsMm,
    tip_max_mm: openBase.rotTipMaxMm,
    max_tilt_deg: openBase.maxTiltDeg,
    slack_step_fraction: openBase.slackStepFraction,
    slack_strand_fraction: openBase.slackStrandFraction,
  };
  save();

  const cases = [
    {
      id: 'noise_substeps_open_loop',
      gap: 'NOISE',
      description: 'Numerical solver noise floor: 1 vs 4 physics substeps (open-loop HP4 Logo)',
      ref: openBase,
      run: () => runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered, physicsSubsteps: 4 }),
    },
    {
      id: 'noise_substeps_closed_loop',
      gap: 'NOISE',
      description: 'Numerical solver noise floor: 1 vs 4 physics substeps (closed-loop perfect HP4 Logo)',
      ref: closedBase,
      run: () => runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: true, closedLoopServoSpeedup: Infinity, lineLayeringEnabled: layered, physicsSubsteps: 4 }),
    },
    {
      id: 'A24_raised_nozzle_contact_off',
      gap: 'A24',
      description: 'Raised carriage (+150 mm) and longer nozzle vs lowered control, contact off',
      ref: openBase,
      run: () => runHp4Print(lowerRaisedHp4(baseScene, HP4_LIFT_M), hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered }),
    },
    {
      id: 'A25_lowered_cable_clearance_contact',
      gap: 'A25',
      description: 'Lowered HP4 (-150 mm, pre-lift cable clearance) vs raised HP4 with bed/line contact on',
      ref: null,
      run: () => {
        const raisedContact = runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered, printContact: true });
        const loweredContact = runHp4Print(lowerRaisedHp4(baseScene, HP4_LIFT_M), hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered, printContact: true });
        return { variant: loweredContact, refOverride: raisedContact };
      },
    },
    {
      id: 'A23_bed_bead_contact',
      gap: 'A23',
      description: 'Bed and deposited-bead contact (E4) on vs off on HP4 Logo',
      ref: openBase,
      run: () => runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered, printContact: true }),
    },
    {
      id: 'A10_windage_zero',
      gap: 'A10',
      description: 'Motor windage (M5) set to 0 vs catalog default on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = insertAfterAttr(baseScene, 'stepper:holdingTorque', ['custom double stepper:windageCoeff = 0.0']);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'A10_pinhole_capstan_mu005',
      gap: 'A10',
      description: 'Guide pinhole capstan friction (B2) mu=0.05 vs stock mu=0 on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = setMaterialFriction(baseScene, 'PinholeMaterial', 0.05);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'EX2_thermal_5K',
      gap: 'EX2',
      description: 'Ambient thermal drift of +5 K (-50 ppm HMPE rest-length change) on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = applyThermalDriftBaked(baseScene, layered, -50e-6);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered, baked: true });
      },
    },
    {
      id: 'EX3_odrive_servo',
      gap: 'EX3',
      description: 'ODrive closed-loop servo (speedup=1) vs perfect tracking on HP4 Logo',
      ref: closedBase,
      run: () => runHp4Print(baseScene, hp4Commands, { closedLoopMotorsEnabled: true, closedLoopServoSpeedup: 1, lineLayeringEnabled: layered }),
    },
    {
      id: 'EX3_stepper_windings',
      gap: 'EX3',
      description: 'Open-loop stepper windings removed (ideal current source) vs catalog windings on HP4 Logo',
      ref: openBase,
      run: () => {
        let s = baseScene;
        for (const attr of ['stepper:driveCurrent', 'stepper:phaseResistance', 'stepper:phaseInductance', 'stepper:supplyVoltage', 'stepper:coreLossResistance']) {
          s = removeAttr(s, attr);
        }
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'A26_stepper_iron_losses',
      gap: 'A26',
      description: 'Open-loop stepper core/iron losses (62 ohm) removed vs catalog on HP4 Logo',
      ref: openBase,
      run: () => runHp4Print(removeAttr(baseScene, 'stepper:coreLossResistance'), hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered }),
    },
    {
      id: 'EX7_motor_losses_catalog',
      gap: 'EX7',
      description: 'Motor friction & cogging (M4/M6) set to 0 vs catalog defaults on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = insertAfterAttr(baseScene, 'stepper:holdingTorque', [
          'custom double stepper:coulombFriction = 0.0',
          'custom double stepper:stictionTorque = 0.0',
          'custom double stepper:coggingTorque = 0.0',
        ]);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'EX7_motor_losses_stress4x',
      gap: 'EX7',
      description: 'Motor friction 4x + catalog cogging (CI stress) vs catalog defaults on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = insertAfterAttr(baseScene, 'stepper:holdingTorque', [
          'custom double stepper:coulombFriction = 0.008',
          'custom double stepper:stictionTorque = 0.012',
          'custom double stepper:coggingTorque = 0.01',
        ]);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'A11_spring_length_2pct',
      gap: 'A11',
      description: '2% rope compliance error (omitted 85.5 mm effector-side reeving on HP5r) on HP4 Logo',
      ref: openBase,
      run: () => runHp4Print(scaleAttrNumeric(baseScene, 'cablePath:stiffnessPerUnitLength', 1.02), hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered }),
    },
    {
      id: 'A5_layered_plus_flattening',
      gap: 'A5',
      description: 'Layered spool (Q>0) with vs without radial flattening K=0.015 (cannot combine in firmware)',
      ref: null,
      run: () => {
        const layeredBase = runHp4Print(baseScene, layeredCommands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: true });
        const s = insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
          'custom double cablePath:spoolRadialFlattening = 5.0e-7',
        ]);
        const layeredFlat = runHp4Print(s, layeredCommands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: true });
        return { variant: layeredFlat, refOverride: layeredBase };
      },
    },
    {
      id: 'A5_layered_plus_prewind_20N',
      gap: 'A5',
      description: 'Layered spool (Q>0) with strained storage prewind 20 N vs 0 N (cannot combine Q and V in firmware)',
      ref: null,
      run: () => {
        const layeredBase = runHp4Print(baseScene, layeredCommands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: true });
        const s = insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
          'custom double cablePath:initialStorageTension = 20.0',
        ]);
        const layeredPrewind = runHp4Print(s, layeredCommands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: true });
        return { variant: layeredPrewind, refOverride: layeredBase };
      },
    },
    {
      id: 'A12_line_hysteresis_035',
      gap: 'A12',
      description: 'Line hysteresis (L6, h=0.35, recovery=90 s) on vs off on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
          'custom double cablePath:hysteresisFraction = 0.35',
          'custom double cablePath:hysteresisRecoveryTime = 90.0',
        ]);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'A15_prewind_20N',
      gap: 'A15',
      description: 'Prewound storage tension (S6) 20 N vs 0 N on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
          'custom double cablePath:initialStorageTension = 20.0',
        ]);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
    {
      id: 'A2_worn_bearings_0002',
      gap: 'A2',
      description: 'Pulley bearing friction (B1, 0.002 N*m on all wheels) vs 0 on open-loop HP4 Logo',
      ref: openBase,
      run: () => runHp4Print(addBearingFrictionToWheels(baseScene, 0.002), hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered }),
    },
    {
      id: 'A9_structural_compliance_01',
      gap: 'A9',
      description: 'Series structural compliance (L3, 0.1 mm/N per path) vs 0 on open-loop HP4 Logo',
      ref: openBase,
      run: () => {
        const s = insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
          'custom double cablePath:seriesCompliance = 0.0001',
        ]);
        return runHp4Print(s, hp4Commands, { closedLoopMotorsEnabled: false, lineLayeringEnabled: layered });
      },
    },
  ];

  for (const spec of cases) {
    if (results.print[spec.id]) {
      console.log(`  [cached] ${spec.id}: tip_rms=${results.print[spec.id].tip_rms_mm.toFixed(4)} mm, tip_max=${results.print[spec.id].tip_max_mm.toFixed(4)} mm`);
      continue;
    }
    const raw = spec.run();
    const variant = raw.variant ?? raw;
    const ref = raw.refOverride ?? spec.ref;
    const tipDelta = compareTracesMm(variant.tipTrace, ref.tipTrace);
    const bodyDelta = compareTracesMm(variant.bodyTrace, ref.bodyTrace);
    results.print[spec.id] = {
      gap: spec.gap,
      description: spec.description,
      tip_rms_mm: tipDelta.rms_mm,
      tip_max_mm: tipDelta.max_mm,
      body_rms_mm: bodyDelta.rms_mm,
      body_max_mm: bodyDelta.max_mm,
      tracking_rms_mm: variant.trackingRmsMm,
      delta_tracking_rms_mm: variant.trackingRmsMm - ref.trackingRmsMm,
      missed_steps: variant.missedSteps,
      wall_s: variant.wallSeconds,
    };
    console.log(`  ${spec.id}: tip_rms=${tipDelta.rms_mm.toFixed(4)} mm, tip_max=${tipDelta.max_mm.toFixed(4)} mm, dTrack=${(variant.trackingRmsMm - ref.trackingRmsMm).toFixed(4)} mm (${variant.wallSeconds.toFixed(2)}s)`);
    save();
  }
}

// --- COPacabana held-out hardware ablation harness ---------------------------

function simulateCircPathFromScene(sceneText, machine, drive, calibration, wasmModule) {
  const { axes } = contract;
  const stage = OpenText(sceneText);
  const attribute = applyCalibrationToStage(stage, calibration);
  const homeOffset = calibration?.homeOffsetM ?? [0, 0, 0];
  for (const name of ['Payload', 'Reflector', ...axes.map(axis => 'Attach' + axis)]) {
    const position = attribute(name, 'xformOp:translate');
    position.value = position.value.map((x, i) => x + drive.initialPosition[i] + homeOffset[i]);
  }
  attribute('Payload', 'physics:mass').value = drive.massKg;
  const radii = axes.map(axis => attribute('Spool' + axis, 'radius').value);
  // Only override initialStorageTension if the scene has it nonzero (so Z=0 ablation stays at 0).
  const keepStorageZero = axes.every(axis => Number(attribute('CablePath' + axis, 'cablePath:initialStorageTension').value) === 0);
  axes.forEach((axis, i) => {
    const force = drive.initialWinchForces[i] * Math.SQRT2;
    attribute('CablePath' + axis, 'cablePath:initialTension').value = force;
    if (!keepStorageZero) {
      attribute('CablePath' + axis, 'cablePath:initialStorageTension').value = force;
    }
  });
  const source = serializeUsdaSceneAst(stage.ast);
  const encoderScale = calibration?.encoderScale ?? 1;
  const backend = new WasmPhysicsEngine(wasmModule);
  try {
    const { world, remote, dt } = createHeadlessWorld(source, {
      cableSolverBackend: backend,
      lineLayeringEnabled: machine.line_layering,
      kinematicMotors: true,
    });
    const named = new Map(world.query([SceneEntityInfoComponent]).map(id =>
      [world.getComponent(id, SceneEntityInfoComponent).name, id]));
    const position = world.getComponent(named.get('Reflector'), PositionComponent).pos;
    const home = [position.x, position.y, position.z].map((x, i) => x - drive.initialPosition[i]);
    const encoders = axes.map(axis => world.getComponent(named.get('Spool' + axis), EncoderComponent));
    const steps = Math.round(0.01 / dt);
    for (let i = 0; i < Math.round(1 / dt); i++) world.update(dt);
    return drive.samples.map((row, i) => {
      if (i > 0) {
        const previous = drive.samples[i - 1];
        for (let step = 1; step <= steps; step++) {
          const command = { type: 'Move' };
          axes.forEach((axis, k) => {
            const start = previous.payout[k] * encoderScale;
            const end = row.payout[k] * encoderScale;
            command[axis] = (start + (end - start) * step / steps) / radii[k];
          });
          remote.addCommand(command);
          world.update(dt);
          if (encoders.some((enc, k) => !(Math.abs(enc.angle - command[axes[k]]) <= 1e-9))) {
            throw Error(`Encoder drive mismatch at ${row.time} s`);
          }
        }
      }
      return [row.time, position.x - home[0], position.y - home[1], position.z - home[2]];
    });
  } finally {
    backend.dispose();
  }
}

function evalCopacabanaHoldout(sceneText, machine, wasmModule, experiments, circRecordings) {
  const started = performance.now();
  const context = { machine, sceneText, wasmModule };
  const trainExp = experiments.find(exp => exp.id === TRAIN_EXPERIMENT);
  const heldOutExps = experiments.filter(exp => exp.id !== TRAIN_EXPERIMENT);
  const { calibration } = calibrateOnPlaneA(trainExp, context);
  const planeASq = [];
  for (const exp of heldOutExps) {
    const res = evaluatePlaneAExperiment(exp, calibration, context);
    planeASq.push(res.reflector_rms_mm ** 2);
  }
  const planeARmsMm = Math.sqrt(planeASq.reduce((s, v) => s + v, 0) / planeASq.length);
  const circCalibration = {
    anchorScale: calibration.anchorScale,
    homeOffsetM: calibration.homeOffsetM,
    encoderScale: calibration.encoderScale,
  };
  const circRmsList = [];
  for (const { recording } of circRecordings) {
    const scored = scoreCircPath(recording, simulateCircPathFromScene(sceneText, machine, recording.drive, circCalibration, wasmModule));
    circRmsList.push(scored.reflector_rms_mm);
  }
  const circMeanRmsMm = circRmsList.reduce((s, v) => s + v, 0) / circRmsList.length;
  return {
    planeA_held_out_rms_mm: planeARmsMm,
    circpath_held_out_mean_rms_mm: circMeanRmsMm,
    wall_s: (performance.now() - started) / 1000,
  };
}

function runCopacabanaSuite(results, save) {
  const machine = findMachine(contract.machine);
  const baseScene = fs.readFileSync(new URL(machine.scene, ROOT), 'utf8');
  const wasmModule = new WebAssembly.Module(fs.readFileSync(new URL('public/wasm/cable_solver.wasm', ROOT)));
  const experiments = loadPlaneAExperiments();
  const circRecordings = circPathCases.map(spec => ({ id: spec.id, recording: readCase(spec.id) }));

  if (!results.copacabana.baseline) {
    console.log('Running COPacabana held-out baseline...');
    results.copacabana.baseline = evalCopacabanaHoldout(baseScene, machine, wasmModule, experiments, circRecordings);
    console.log(`  baseline: PlaneA=${results.copacabana.baseline.planeA_held_out_rms_mm.toFixed(4)} mm, CircPath=${results.copacabana.baseline.circpath_held_out_mean_rms_mm.toFixed(4)} mm (${results.copacabana.baseline.wall_s.toFixed(1)}s)`);
    save();
  }
  const base = results.copacabana.baseline;

  const variants = [
    {
      id: 'L1_rigid_rope_control',
      gap: 'L1',
      description: 'Sanity control: make ropes 1000x stiffer (rigid) on COPacabana held-out benchmark',
      scene: () => scaleAttrNumeric(baseScene, 'cablePath:stiffnessPerUnitLength', 1000),
    },
    {
      id: 'A9_structural_compliance_25um_per_N',
      gap: 'A9',
      description: 'Add L3 series structural compliance (0.025 mm/N per cable, ~1x rope stretch) on COPacabana holdout',
      scene: () => insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
        'custom double cablePath:seriesCompliance = 2.5e-5',
      ]),
    },
    {
      id: 'S3_no_radial_flattening',
      gap: 'S3',
      description: 'Disable S3 radial flattening (K=0 vs 3.06e-7 m/N) on COPacabana holdout',
      scene: () => setAttrInBlock(baseScene, 'cablePath:spoolRadialFlattening', '0.0').text,
    },
    {
      id: 'A15_S6_prewind_zero',
      gap: 'A15',
      description: 'Set S6 initial storage tension Z=0 N (untracked slack-wound drum) vs Z=T on COPacabana holdout',
      scene: () => setAttrInBlock(baseScene, 'cablePath:initialStorageTension', '0.0').text,
    },
    {
      id: 'EX4_no_line_damping',
      gap: 'EX4',
      description: 'Disable L5 viscous line damping (0 vs 5) on COPacabana holdout',
      scene: () => setAttrInBlock(baseScene, 'cablePath:dampingPerUnitLength', '0.0').text,
    },
    {
      id: 'A10_pinhole_friction_zero',
      gap: 'A10',
      description: 'Disable B2 guide pinhole friction (mu=0 vs 0.005) on COPacabana holdout',
      scene: () => setMaterialFriction(baseScene, 'PinholeMaterial', 0.0),
    },
    {
      id: 'A12_line_hysteresis_035',
      gap: 'A12',
      description: 'Inject L6 line hysteresis (h=0.35, recovery=90 s) on COPacabana holdout',
      scene: () => insertAfterAttr(baseScene, 'cablePath:stiffnessPerUnitLength', [
        'custom double cablePath:hysteresisFraction = 0.35',
        'custom double cablePath:hysteresisRecoveryTime = 90.0',
      ]),
    },
  ];

  for (const spec of variants) {
    if (results.copacabana[spec.id]) {
      const r = results.copacabana[spec.id];
      console.log(`  [cached] ${spec.id}: dPlaneA=${r.delta_planeA_mm.toFixed(4)} mm, dCirc=${r.delta_circpath_mm.toFixed(4)} mm`);
      continue;
    }
    const r = evalCopacabanaHoldout(spec.scene(), machine, wasmModule, experiments, circRecordings);
    const dPlaneA = r.planeA_held_out_rms_mm - base.planeA_held_out_rms_mm;
    const dCirc = r.circpath_held_out_mean_rms_mm - base.circpath_held_out_mean_rms_mm;
    results.copacabana[spec.id] = {
      gap: spec.gap,
      description: spec.description,
      ...r,
      delta_planeA_mm: dPlaneA,
      delta_circpath_mm: dCirc,
      abs_impact_mm: Math.max(Math.abs(dPlaneA), Math.abs(dCirc)),
    };
    console.log(`  ${spec.id}: PlaneA=${r.planeA_held_out_rms_mm.toFixed(4)} (${dPlaneA >= 0 ? '+' : ''}${dPlaneA.toFixed(4)} mm), Circ=${r.circpath_held_out_mean_rms_mm.toFixed(4)} (${dCirc >= 0 ? '+' : ''}${dCirc.toFixed(4)} mm) (${r.wall_s.toFixed(1)}s)`);
    save();
  }
}

// --- CLI ---------------------------------------------------------------------

const { values: args } = parseArgs({
  options: {
    suite: { type: 'string', default: 'all' },
    out: { type: 'string', default: '' },
    resume: { type: 'boolean', default: false },
  },
});

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  let results = { print_baselines: {}, print: {}, copacabana: {} };
  if (args.resume && args.out && fs.existsSync(args.out)) {
    results = JSON.parse(fs.readFileSync(args.out, 'utf8'));
    results.print ??= {};
    results.copacabana ??= {};
  }
  const save = () => {
    if (!args.out) return;
    fs.mkdirSync(path.dirname(args.out), { recursive: true });
    fs.writeFileSync(args.out, JSON.stringify(results, null, 2) + '\n');
  };
  if (args.suite === 'print' || args.suite === 'all') {
    await runPrintSuite(results, save);
  }
  if (args.suite === 'copacabana' || args.suite === 'all') {
    runCopacabanaSuite(results, save);
  }
  if (!args.out) {
    console.log(JSON.stringify(results, null, 2));
  }
}
