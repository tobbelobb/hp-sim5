// Explains how to turn G-code or a 3D model into a print file the simulator plays.
// The simulator only plays real firmware output: ReprapFirmware CAN packets (.can)
// or Klipper MCU serial traffic (.serial), both produced by scripts/compile_gcode.py.
import { FileFormat, detectFileFormat } from '../../integrations/shared/fileFormatUtils.js';
import { SCENES } from '../../machines/catalog.js';

export const REPOSITORY_URL = 'https://github.com/tobbelobb/hp-sim5.git';
const MODEL_EXTENSIONS = ['.stl', '.3mf', '.obj'];
const FALLBACK_MACHINE = Object.freeze({ nickname: 'hp4', name: 'Hangprinter version 4', sceneName: null, lineLayering: null, known: false });
const FIRMWARE_STORAGE_KEY = 'hp-sim-3d.uploadGuideFirmware';

// A catalogue entry from machines/catalog.json, reduced to what the guide shows.
export function describeGuideMachine(entry) {
  return {
    nickname: entry.nicknames[0],
    name: entry.name,
    sceneName: SCENES[entry.scene]?.name ?? entry.name,
    lineLayering: Boolean(entry.line_layering),
    known: true,
  };
}

function uploadNote(machine, output) {
  if (!machine.known) {
    return `Press Upload File and pick ${output}, with the same machine selected under Machines.`;
  }
  return `Keep ${machine.sceneName} selected under Machines and Line Layering `
    + `${machine.lineLayering ? 'on' : 'off'} in Settings, then press Upload File and pick ${output}.`;
}

// 'gcode' and 'model' uploads get a guide; everything else plays or loads directly.
export function classifyGuidedUpload(fileName) {
  if (typeof fileName !== 'string') return null;
  if (detectFileFormat(fileName) === FileFormat.GCODE) return 'gcode';
  const lower = fileName.trim().toLowerCase();
  return MODEL_EXTENSIONS.some((extension) => lower.endsWith(extension)) ? 'model' : null;
}

// Quote a file name for POSIX shells, leaving plain names untouched for readability.
export function shellQuote(text) {
  return /^[\w.,+@%=:-]+$/.test(text) ? text : `'${text.replace(/'/g, `'\\''`)}'`;
}

function replaceExtension(fileName, extension) {
  const dot = fileName.lastIndexOf('.');
  return `${dot > 0 ? fileName.slice(0, dot) : fileName}${extension}`;
}

function firmwareSteps({ firmware, gcodeName, machine }) {
  const output = replaceExtension(gcodeName, firmware === 'rrf' ? '.can' : '.serial');
  const gcodePath = `~/Downloads/${shellQuote(gcodeName)}`;
  const python = firmware === 'rrf' ? 'python3' : '.venv/bin/python';
  const rrf = firmware === 'rrf';
  return {
    output,
    steps: [
      {
        title: 'Install the build tools',
        once: true,
        note: 'Shown for Debian and Ubuntu. On Windows, run everything in WSL.',
        commands: [rrf
          ? 'sudo apt install git cmake build-essential python3'
          : 'sudo apt install git build-essential python3-venv python3-dev libffi-dev'],
      },
      {
        title: `Get hp-sim5 and ${rrf ? 'ReprapFirmware' : 'Klipper'}`,
        once: true,
        note: 'Already have hp-sim5? Update it with git pull and run the remaining steps there.',
        commands: [
          `git clone --depth 1 ${REPOSITORY_URL}`,
          'cd hp-sim5',
          rrf
            ? 'git submodule update --init --depth 1 RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib'
            : 'git submodule update --init --depth 1 klipper',
        ],
      },
      rrf
        ? {
          title: 'Build ReprapFirmware for your computer',
          once: true,
          note: 'Takes a few minutes the first time.',
          commands: ['cmake -S RRF -B RRF/build', 'cmake --build RRF/build --target rrf_simulator -j4'],
        }
        : {
          title: "Install Klipper's Python packages",
          once: true,
          commands: ['python3 -m venv .venv', '.venv/bin/pip install -r klipper/scripts/klippy-requirements.txt'],
        },
      {
        title: `Compile ${gcodeName}`,
        note: (machine.known
          ? `Writes ${output} next to your G-code. Adjust the path if it isn't in Downloads.`
          : `Writes ${output} next to your G-code. Your scene isn't in the machine catalogue: `
            + `swap ${machine.nickname} for the closest machine from --list.`)
          + (rrf ? '' : ' Turn off arc fitting in your slicer. Bundled Klipper configs reject G2/G3 arcs.'),
        commands: [`${python} scripts/compile_gcode.py ${gcodePath} --machine ${machine.nickname} --firmware ${firmware}`],
      },
      {
        title: `Upload ${output}`,
        note: uploadNote(machine, output),
      },
    ],
  };
}

function listNames(names) {
  return names.length <= 1 ? names.join('') : `${names.slice(0, -1).join(', ')} and ${names.at(-1)}`;
}

// An upload drives every selected machine, but its commands fit only one firmware config.
function mixedMachinesWarning(machine, conflicts) {
  if (!machine.known || conflicts.length === 0) return null;
  return `${listNames(conflicts)} ${conflicts.length === 1 ? 'is' : 'are'} also selected under Machines. `
    + `An uploaded file drives every selected machine, and these commands fit only ${machine.sceneName}, `
    + `so remove the others before you upload.`;
}

// Plain data for the guide, so wording and commands are testable without a DOM.
// conflicts: names of selected machines that need other firmware configs than machine.
export function buildUploadGuide({ kind, fileName, machine = null, conflicts = [] }) {
  const target = machine ?? FALLBACK_MACHINE;
  const gcodeName = kind === 'model' ? replaceExtension(fileName, '.gcode') : fileName;
  const slicing = kind === 'model'
    ? {
      title: `Slice ${fileName} into G-code`,
      note: 'Use any slicer, such as PrusaSlicer, OrcaSlicer or Cura. Hangprinter measures from the '
        + `centre of its build plate, so place X0 Y0 at the bed centre. Save the result as ${gcodeName} in Downloads, `
        + 'and upload it here too: the app keeps it as a reference path to compare the simulated print against.',
    }
    : null;
  const firmwares = Object.fromEntries(['rrf', 'klipper'].map((firmware) => {
    const { output, steps } = firmwareSteps({ firmware, gcodeName, machine: target });
    return [firmware, { output, steps: slicing ? [slicing, ...steps] : steps }];
  }));
  firmwares.rrf.label = 'ReprapFirmware';
  firmwares.klipper.label = 'Klipper';
  // Uploaded G-code stays as a reference path for the compiled print with a matching name.
  const reference = kind === 'gcode'
    ? {
      title: 'Kept as a reference path',
      before: `When ${firmwares.rrf.output} or ${firmwares.klipper.output} plays, turn on `,
      setting: 'Show Reference Path',
      after: ` in Settings to compare the print with ${fileName}. Kept until you reload the page. `
        + 'Arcs (G2/G3) are not drawn, so turn off arc fitting in your slicer for an exact path.',
      action: 'Draw it now',
    }
    : null;
  return {
    kind,
    fileName,
    machine: target,
    mixedMachines: mixedMachinesWarning(target, conflicts),
    reference,
    title: kind === 'model' ? 'Slice it, then let real firmware plan it' : 'Let real firmware plan this print',
    lead: kind === 'model'
      ? `${fileName} is a 3D model. The simulator plays what printer firmware sends to the motors, `
        + 'so slice the model into G-code first, then run that through ReprapFirmware or Klipper on your computer.'
      : `${fileName} is G-code, which printer firmware turns into motor moves. The simulator plays those `
        + 'moves, so run the G-code through ReprapFirmware or Klipper on your computer first.',
    firmwares,
  };
}

function el(document, tag, attributes = {}, ...children) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(attributes)) {
    if (value == null || value === false) continue;
    if (key === 'class') node.className = value;
    else if (key === 'text') node.textContent = value;
    else node.setAttribute(key, value === true ? '' : value);
  }
  for (const child of children.flat()) {
    if (child != null) node.append(child);
  }
  return node;
}

const ICONS = {
  gcode: 'M4 5h16M4 10h10M4 15h13M4 20h7',
  model: 'M12 3 4 7.5v9L12 21l8-4.5v-9L12 3Zm0 0v18M4 7.5l8 4.5 8-4.5',
  reference: 'M3 17c3-6 5-6 7-2s4 4 7-3l2-4M17 8h2.5V10.5',
};

function icon(document, kind) {
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('viewBox', '0 0 24 24');
  svg.setAttribute('aria-hidden', 'true');
  const path = document.createElementNS('http://www.w3.org/2000/svg', 'path');
  path.setAttribute('d', ICONS[kind]);
  svg.append(path);
  return svg;
}

async function copyText(window, text) {
  try {
    await window.navigator.clipboard.writeText(text);
    return true;
  } catch {
    // Clipboard API needs a secure context; fall back to a selection copy.
    const area = el(window.document, 'textarea', { class: 'upload-guide-copy-buffer', 'aria-hidden': 'true' });
    area.value = text;
    window.document.body.append(area);
    area.select();
    const copied = window.document.execCommand?.('copy') ?? false;
    area.remove();
    return copied;
  }
}

export function createUploadGuideController({ document = globalThis.document, window = globalThis.window, dialog,
  onChooseFile = () => {}, onPreviewToolpath = null } = {}) {
  let current = null;

  function readFirmwareChoice() {
    try {
      return window?.localStorage?.getItem(FIRMWARE_STORAGE_KEY) === 'klipper' ? 'klipper' : 'rrf';
    } catch {
      return 'rrf';
    }
  }

  function storeFirmwareChoice(firmware) {
    try {
      window?.localStorage?.setItem(FIRMWARE_STORAGE_KEY, firmware);
    } catch {}
  }

  function codeBlock(lines) {
    const text = lines.join('\n');
    const button = el(document, 'button', { type: 'button', class: 'upload-guide-copy', text: 'Copy' });
    let timer = null;
    button.addEventListener('click', async () => {
      const copied = await copyText(window, text);
      button.textContent = copied ? 'Copied' : 'Select and copy';
      button.dataset.copied = String(copied);
      clearTimeout(timer);
      timer = setTimeout(() => {
        button.textContent = 'Copy';
        delete button.dataset.copied;
      }, 1800);
    });
    // One block per command, so a long command wraps with a hanging indent under its own prompt.
    return el(document, 'div', { class: 'upload-guide-code' },
      el(document, 'pre', {}, el(document, 'code', {},
        lines.map((line) => el(document, 'span', { class: 'upload-guide-command', text: line })))), button);
  }

  function stepList(steps) {
    return el(document, 'ol', { class: 'upload-guide-steps' }, steps.map((step) => el(document, 'li', {},
      el(document, 'div', { class: 'upload-guide-step-title' },
        el(document, 'span', { text: step.title }),
        step.once ? el(document, 'span', { class: 'upload-guide-once', text: 'once' }) : null),
      step.note ? el(document, 'p', { class: 'upload-guide-note', text: step.note }) : null,
      step.commands ? codeBlock(step.commands) : null)));
  }

  function render(guide, firmware) {
    const tabs = el(document, 'div', { class: 'upload-guide-tabs', role: 'tablist', 'aria-label': 'Firmware' });
    const panels = [];
    const uploadButton = el(document, 'button', { type: 'button', class: 'upload-guide-primary' });
    function select(name, { focus = false } = {}) {
      for (const tab of tabs.children) {
        const selected = tab.dataset.firmware === name;
        tab.setAttribute('aria-selected', String(selected));
        tab.tabIndex = selected ? 0 : -1;
        if (selected && focus) tab.focus();
      }
      for (const panel of panels) panel.hidden = panel.dataset.firmware !== name;
      uploadButton.textContent = `Upload ${guide.firmwares[name].output}…`;
      storeFirmwareChoice(name);
    }
    for (const [name, entry] of Object.entries(guide.firmwares)) {
      const tabId = `uploadGuideTab-${name}`;
      const panelId = `uploadGuidePanel-${name}`;
      const tab = el(document, 'button', { type: 'button', role: 'tab', id: tabId, 'aria-controls': panelId,
        class: 'upload-guide-tab', 'data-firmware': name },
      el(document, 'span', { text: entry.label }),
      el(document, 'span', { class: 'upload-guide-tab-ext', text: entry.output.slice(entry.output.lastIndexOf('.')) }));
      tab.addEventListener('click', () => select(name));
      tabs.append(tab);
      panels.push(el(document, 'div', { role: 'tabpanel', id: panelId, 'aria-labelledby': tabId, 'data-firmware': name },
        stepList(entry.steps)));
    }
    tabs.addEventListener('keydown', (event) => {
      if (!['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(event.key)) return;
      event.preventDefault();
      const names = Object.keys(guide.firmwares);
      const index = names.indexOf(document.activeElement?.dataset?.firmware);
      const next = event.key === 'Home' ? 0 : event.key === 'End' ? names.length - 1
        : (index + (event.key === 'ArrowRight' ? 1 : -1) + names.length) % names.length;
      select(names[next], { focus: true });
    });
    uploadButton.addEventListener('click', () => {
      dialog.close();
      onChooseFile();
    });

    const closeButton = el(document, 'button', { type: 'button', class: 'upload-guide-close', 'aria-label': 'Close', text: '×' });
    closeButton.addEventListener('click', () => dialog.close());
    const footer = el(document, 'footer', { class: 'upload-guide-footer' }, uploadButton);
    let referenceCard = null;
    if (guide.reference) {
      const { title, before, setting, after, action } = guide.reference;
      const draw = onPreviewToolpath
        ? el(document, 'button', { type: 'button', class: 'upload-guide-secondary', text: action,
          title: 'Close this guide and draw the G-code path in the scene. This resets a running print.' })
        : null;
      draw?.addEventListener('click', () => {
        dialog.close();
        onPreviewToolpath(current.file);
      });
      referenceCard = el(document, 'section', { class: 'upload-guide-reference', 'aria-label': title },
        el(document, 'div', { class: 'upload-guide-reference-icon' }, icon(document, 'reference')),
        el(document, 'div', { class: 'upload-guide-reference-text' },
          el(document, 'p', { class: 'upload-guide-reference-title', text: title }),
          el(document, 'p', {}, before, el(document, 'strong', { text: setting }), after)),
        draw);
    }

    dialog.replaceChildren(
      el(document, 'header', { class: 'upload-guide-header' },
        el(document, 'div', { class: 'upload-guide-icon' }, icon(document, guide.kind)),
        el(document, 'div', { class: 'upload-guide-heading' },
          el(document, 'p', { class: 'upload-guide-file', text: guide.fileName }),
          el(document, 'h2', { id: 'uploadGuideTitle', text: guide.title })),
        closeButton),
      el(document, 'div', { class: 'upload-guide-body' },
        el(document, 'p', { class: 'upload-guide-lead', id: 'uploadGuideLead', text: guide.lead }),
        referenceCard,
        el(document, 'p', { class: 'upload-guide-machine' },
          el(document, 'span', { text: 'Commands are for ' }),
          el(document, 'strong', { text: guide.machine.name }),
          el(document, 'code', { text: guide.machine.nickname })),
        guide.mixedMachines ? el(document, 'p', { class: 'upload-guide-warning', role: 'note', text: guide.mixedMachines }) : null,
        tabs,
        panels),
      footer);
    select(firmware);
  }

  // machine: { nickname, name, known } for the selected catalogue machine, or null.
  // conflicts: names of other selected machines that the commands don't fit.
  function show({ kind, file, machine = null, conflicts = [] }) {
    if (!dialog) return;
    current = { file };
    render(buildUploadGuide({ kind, fileName: file?.name || 'print.gcode', machine, conflicts }), readFirmwareChoice());
    if (dialog.open) dialog.close();
    dialog.showModal();
    // Focus the dialog itself: reading starts at the title, and Tab reaches the controls.
    dialog.tabIndex = -1;
    dialog.focus();
    dialog.querySelector('.upload-guide-body')?.scrollTo?.(0, 0);
  }

  dialog?.addEventListener('click', (event) => {
    // A click on the backdrop lands on the dialog element itself.
    if (event.target === dialog) dialog.close();
  });

  return { show, isOpen: () => Boolean(dialog?.open) };
}
