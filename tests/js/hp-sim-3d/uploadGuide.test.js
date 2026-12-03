import { MACHINES } from '../../../machines/catalog.js';
import {
  REPOSITORY_URL,
  buildUploadGuide,
  classifyGuidedUpload,
  describeGuideMachine,
  shellQuote,
} from '../../../hp-sim-3d/app/uploadGuide.js';
import { findUploadedReference } from '../../../hp-sim-3d/app/uploadPresetConfig.js';

const hp4Layered = describeGuideMachine(MACHINES.find((entry) => entry.nicknames.includes('hp4_w_line_layers')));
const commandsOf = (guide, firmware) => guide.firmwares[firmware].steps.flatMap((step) => step.commands ?? []);

test('G-code and 3D models get a guide; firmware output and scenes play directly', () => {
  expect(classifyGuidedUpload('benchy.gcode')).toBe('gcode');
  expect(classifyGuidedUpload('BENCHY.GC')).toBe('gcode');
  expect(['part.stl', 'part.STL', 'part.3mf', 'part.obj'].map(classifyGuidedUpload)).toEqual(Array(4).fill('model'));
  expect(['print.can', 'print.serial', 'print.csv', 'print.txt', 'scene.usda', null].map(classifyGuidedUpload))
    .toEqual(Array(6).fill(null));
});

test('file names are quoted only when the shell needs it', () => {
  expect(shellQuote('benchy_v2.gcode')).toBe('benchy_v2.gcode');
  expect(shellQuote('my print.gcode')).toBe("'my print.gcode'");
  expect(shellQuote("it's.gcode")).toBe("'it'\\''s.gcode'");
});

test('the G-code guide gives copyable RRF and Klipper commands for the selected machine', () => {
  const guide = buildUploadGuide({ kind: 'gcode', fileName: 'benchy.gcode', machine: hp4Layered });
  expect(guide.firmwares.rrf.output).toBe('benchy.can');
  expect(guide.firmwares.klipper.output).toBe('benchy.serial');
  expect(commandsOf(guide, 'rrf')).toEqual([
    'sudo apt install git cmake build-essential python3',
    `git clone --depth 1 ${REPOSITORY_URL}`,
    'cd hp-sim5',
    'git submodule update --init --depth 1 RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib',
    'cmake -S RRF -B RRF/build',
    'cmake --build RRF/build --target rrf_simulator -j4',
    'python3 scripts/compile_gcode.py ~/Downloads/benchy.gcode --machine hp4_w_line_layers --firmware rrf',
  ]);
  expect(commandsOf(guide, 'klipper')).toContain('git submodule update --init --depth 1 klipper');
  expect(commandsOf(guide, 'klipper').at(-1))
    .toBe('.venv/bin/python scripts/compile_gcode.py ~/Downloads/benchy.gcode --machine hp4_w_line_layers --firmware klipper');
  expect(guide.firmwares.rrf.steps.at(-1).note)
    .toBe('Keep Hangprinter version 4 selected under Machines and Line Layering on in Settings, then press Upload File and pick benchy.can.');
});

test('the model guide starts by slicing and compiles the sliced G-code', () => {
  const guide = buildUploadGuide({ kind: 'model', fileName: 'my part.stl', machine: null });
  for (const firmware of ['rrf', 'klipper']) {
    expect(guide.firmwares[firmware].steps[0].title).toBe('Slice my part.stl into G-code');
    expect(commandsOf(guide, firmware).at(-1)).toContain("~/Downloads/'my part.gcode' --machine hp4 ");
  }
  expect(guide.firmwares.rrf.output).toBe('my part.can');
  expect(guide.firmwares.rrf.steps.at(-2).note).toContain('--list');
});

test('every catalogue machine has the nickname and configs the compile script needs', () => {
  for (const entry of MACHINES) {
    expect(describeGuideMachine(entry)).toMatchObject({ known: true, nickname: expect.stringMatching(/^\w+$/) });
    expect(entry.rrf_config).toMatch(/^RRF\/run\/vsd\/sys\//);
    expect(entry.klipper_config).toMatch(/\.cfg$/);
  }
});

test('a G-code guide offers the file as a reference path; a model guide does not', () => {
  const gcode = buildUploadGuide({ kind: 'gcode', fileName: 'benchy.gcode', machine: hp4Layered });
  expect(gcode.reference).toMatchObject({ setting: 'Show Reference Path', action: 'Draw it now' });
  expect(gcode.reference.before).toContain('benchy.can');
  expect(gcode.reference.after).toContain('benchy.gcode');
  expect(gcode.reference.after).toContain('G2/G3');
  expect(buildUploadGuide({ kind: 'model', fileName: 'part.stl', machine: hp4Layered }).reference).toBeNull();
});

test('firmware uploads find the uploaded G-code their name carries', () => {
  const uploaded = ['benchy.gcode', 'benchy_fast.gcode', 'Logo.gcode'];
  expect(findUploadedReference('benchy.can', uploaded)).toBe('benchy.gcode');
  expect(findUploadedReference('benchy_klipper.serial', uploaded)).toBe('benchy.gcode');
  expect(findUploadedReference('benchy_fast_hp4.can', uploaded)).toBe('benchy_fast.gcode');
  expect(findUploadedReference('LOGO.CAN', uploaded)).toBe('Logo.gcode');
  expect(findUploadedReference('squares.can', uploaded)).toBeNull();
  expect(findUploadedReference('benchy.usda', uploaded)).toBeNull();
  expect(findUploadedReference('benchy.can', [])).toBeNull();
});

test('the guide warns when other selected machines need other firmware configs', () => {
  expect(buildUploadGuide({ kind: 'gcode', fileName: 'a.gcode', machine: hp4Layered }).mixedMachines).toBeNull();
  const one = buildUploadGuide({ kind: 'gcode', fileName: 'a.gcode', machine: hp4Layered, conflicts: ['Hangprinter version 3'] });
  expect(one.mixedMachines).toBe('Hangprinter version 3 is also selected under Machines. An uploaded file drives every '
    + 'selected machine, and these commands fit only Hangprinter version 4, so remove the others before you upload.');
  const two = buildUploadGuide({ kind: 'model', fileName: 'a.stl', machine: hp4Layered, conflicts: ['A', 'B', 'C'] });
  expect(two.mixedMachines).toMatch(/^A, B and C are also selected/);
  // Without a catalogue machine the guide already says to pick the closest one.
  expect(buildUploadGuide({ kind: 'gcode', fileName: 'a.gcode', machine: null, conflicts: ['A'] }).mixedMachines).toBeNull();
});
