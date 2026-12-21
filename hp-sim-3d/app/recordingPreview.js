import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import './recordingPreview.css';

async function readFile(file, signal) {
  if (/\.hp5\.json$/i.test(file.name)) return JSON.parse(await file.text());
  if (!import.meta.env.DEV || location.protocol !== 'http:' ||
      !['localhost', '127.0.0.1', '[::1]'].includes(location.hostname)) {
    throw new Error('Open .rrd files on the local Vite server, or convert to .hp5.json with scripts/preview_print_rrd.py.');
  }
  const response = await fetch('/hp-sim5/preview-print-rrd', {
    method: 'POST', body: file, signal, redirect: 'error',
    headers: { 'Content-Type': 'application/x-rerun' },
  });
  if (!response.ok) throw new Error(await response.text());
  return response.json();
}

// Last sample at or before the cursor. Never interpolate an impact.
export function indexAt(rows, time) {
  let lo = 0, hi = rows.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (rows[mid][0] <= time) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}

function trackView(dialog, track, renderer) {
  const { path, deposits, contact } = track;
  const get = selector => dialog.querySelector(selector);
  const canvas = get('canvas');
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(42, 1, .0001, 1000);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  const geometry = rows => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(rows.flatMap(r => r.slice(1)), 3));
    return g;
  };
  const trace = new THREE.Line(geometry(path), new THREE.LineBasicMaterial({
    color: 0x8dd2eb, transparent: true, opacity: .24, depthWrite: false,
  }));
  const bead = new THREE.Points(geometry(deposits), new THREE.PointsMaterial({
    color: 0xff9560, sizeAttenuation: false, size: 2.4,
  }));
  const point = new THREE.Points(geometry([[0, 0, 0, 0]]), new THREE.PointsMaterial({
    color: 0xfff4a1, sizeAttenuation: false, size: 9, depthTest: false,
  }));
  point.renderOrder = 2;
  trace.geometry.computeBoundingSphere();
  const { center, radius } = trace.geometry.boundingSphere;
  const span = Math.max(.02, radius * 2);
  const grid = new THREE.GridHelper(span * 1.5, 24, 0x596672, 0x303b43);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(center.x, center.y, 0);
  scene.add(grid, trace, bead, point);
  controls.target.copy(center);
  camera.position.copy(center).addScaledVector(new THREE.Vector3(.25, -1, 1.15), span);
  controls.update();
  const draw = () => renderer.render(scene, camera);
  controls.addEventListener('change', draw);
  const resize = new ResizeObserver(() => {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
    draw();
  });
  resize.observe(canvas);
  const slider = get('input');
  const play = get('.rr-play');
  const start = path[0][0], end = path.at(-1)[0];
  slider.min = start;
  slider.max = end;
  const subject = track.kind === 'tip' ? 'Nozzle' : 'Effector centre';
  get('.rr-key').textContent = subject + ' path' + (deposits.length
    ? track.inferred ? '   •   Orange shows positive feed at the recorded tip' : '   •   Orange shows recorded deposits'
    : '   •   No deposits recorded') + '   •   Drag to orbit, scroll to zoom';
  const mm = n => (n * 1000).toFixed(3);
  function seek(t) {
    slider.value = t;
    const i = Math.max(0, indexAt(path, t));
    const [time, x, y, z] = path[i];
    const force = contact[indexAt(contact, time)];
    get('output').textContent = time.toFixed(3) + ' s   ·   XYZ ' + [x,y,z].map(mm).join('  ') + ' mm'
      + (force ? '   ·   Bed ' + force[1].toFixed(2) + ' N   ·   Material ' + force[2].toFixed(2) + ' N' : '');
    bead.geometry.setDrawRange(0, indexAt(deposits, t) + 1);
    point.position.set(x, y, z);
    draw();
  }
  const jumps = get('.rr-jumps');
  jumps.replaceChildren();
  function jump(label, row) {
    const button = document.createElement('button');
    button.textContent = label;
    button.onclick = () => { pause(); seek(row[0]); };
    jumps.append(button);
  }
  const lowest = path.reduce((a,b) => a[3] <= b[3] ? a : b);
  jump('Lowest Z  ' + mm(lowest[3]) + ' mm', lowest);
  if (contact.length) {
    for (const axis of [1, 2]) {
      const row = contact.reduce((a,b) => a[axis] >= b[axis] ? a : b);
      jump((axis === 1 ? 'Peak bed  ' : 'Peak material  ') + row[axis].toFixed(2) + ' N', row);
    }
  }
  let frame;
  function pause() {
    cancelAnimationFrame(frame);
    frame = null;
    play.textContent = 'Play';
  }
  pause();
  slider.oninput = () => { pause(); seek(+slider.value); };
  play.onclick = () => {
    if (frame) return pause();
    play.textContent = 'Pause';
    const offset = +slider.value >= end ? start : +slider.value;
    const epoch = performance.now();
    const speed = +get('.rr-speed').value;
    function tick(now) {
      const t = Math.min(end, offset + (now - epoch) * .001 * speed);
      seek(t);
      if (t < end) frame = requestAnimationFrame(tick);
      else pause();
    }
    frame = requestAnimationFrame(tick);
  };
  get('.rr-speed').onchange = () => { if (frame) { pause(); play.click(); } };
  seek(end);
  return () => {
    pause();
    resize.disconnect();
    controls.dispose();
    for (const object of scene.children) {
      object.geometry.dispose();
      object.material.dispose();
    }
  };
}

export async function inspectRecording(file) {
  const dialog = document.createElement('dialog');
  dialog.className = 'rr-preview';
  dialog.setAttribute('aria-label', 'Print recording');
  dialog.innerHTML = `
    <header><strong></strong><select class="rr-track" aria-label="Recorded machine" hidden></select>
      <button class="rr-close">Close</button></header>
    <p role="status">Reading recording locally…</p>
    <section hidden>
      <canvas></canvas>
      <div class="rr-key"></div>
      <output></output>
      <div class="rr-jumps"></div>
      <footer><button class="rr-play">Play</button>
        <input type="range" step="any" aria-label="Recording time">
        <select class="rr-speed" aria-label="Playback speed">
          <option value=".1">0.1×</option><option value="1" selected>1×</option>
          <option value="10">10×</option><option value="100">100×</option>
        </select>
      </footer>
    </section>`;
  dialog.querySelector('strong').textContent = file.name;
  dialog.querySelector('.rr-close').onclick = () => dialog.close();
  const controller = new AbortController();
  let dispose, renderer;
  dialog.onclose = () => {
    controller.abort();
    dispose?.();
    renderer?.forceContextLoss();
    renderer?.dispose();
    renderer = null;
    dialog.remove();
  };
  document.body.append(dialog);
  dialog.showModal();
  const status = dialog.querySelector('p');
  try {
    const { version, tracks } = await readFile(file, controller.signal);
    if (!dialog.open) return;
    if (version !== 1 || !Array.isArray(tracks) || !tracks.length || !tracks.every(track =>
      track.path?.length && ['path','contact','deposits'].every(name =>
        Array.isArray(track[name]) && track[name].every(row => Array.isArray(row)
          && row.length === (name === 'contact' ? 3 : 4) && row.every(Number.isFinite))))) {
      throw new Error('Unsupported recording preview.');
    }
    const canvas = dialog.querySelector('canvas');
    renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.setClearColor(0x171d22);
    renderer.setPixelRatio(Math.min(2, devicePixelRatio));
    const select = dialog.querySelector('.rr-track');
    for (const track of tracks) {
      select.add(new Option(track.machine + (track.generation == null ? '' : ' · Scene ' + track.generation)));
    }
    select.hidden = tracks.length === 1;
    select.onchange = () => {
      dispose?.();
      dispose = trackView(dialog, tracks[select.selectedIndex], renderer);
    };
    dialog.querySelector('section').hidden = false;
    select.onchange();
    status.hidden = true;
  } catch (error) {
    dialog.querySelector('section').hidden = true;
    status.textContent = error.message;
  }
}
