import * as THREE from 'three';
import { LINE_RADIUS } from './print_bed.js';

// Expand a unit tube on the GPU. The two w components are material coordinates
// along the line, so the weave moves with paid-out material even on a fixed span.
const STRIDE = 12;

// Shared by lines and beads. RIBBON draws one quad that faces the viewer (or
// the light, in the shadow map). At a few pixels wide it looks like the tube.
const vertexShader = `
attribute vec4 startPoint, endPoint, pigment;
uniform float pixelScale, ribbon;
uniform vec3 lightRay;
varying vec3 tint, n, eye;
varying vec2 yarn;
void main() {
  vec3 axis = endPoint.xyz - startPoint.xyz;
  float len = length(axis);
  axis /= max(len, 1.e-10);
  float t = position.y + .5;
  vec3 centre = mix(startPoint.xyz, endPoint.xyz, t);
  vec3 facing = abs(axis.z)<.999 ? vec3(0,0,1) : vec3(0,1,0);
  #ifdef BEAD
    if (ribbon > .5) {
      facing = lightRay == vec3(0.) ? cameraPosition - centre : lightRay;
      if (dot(cross(facing,axis),cross(facing,axis)) < 1.e-8 * dot(facing,facing)) facing = vec3(axis.y,axis.z,axis.x);
    }
  #endif
  vec3 side = normalize(cross(axis, facing));
  vec3 up = cross(side,axis);
  float px = -(modelViewMatrix * vec4(centre,1.)).z * pixelScale;
  float radius = max(pigment.w, px);
  vec3 outward = side * position.x + up * position.z;
  #ifdef BEAD
    // Round off joins and flatten the bead in the build direction.
    centre += axis * (t-.5) * min(.4*radius, len*.45);
    if (ribbon > .5) outward = side * sign(position.x);
    else outward.z *= startPoint.w;
  #endif
  vec4 view = modelViewMatrix * vec4(centre + radius*outward, 1.);
  #ifdef BEAD
    // A ribbon's up points at the viewer. Show the face of the bead seen from there.
    n = normalMatrix * (ribbon > .5 ? outward*.55 + .85*normalize(up*vec3(1.,1.,3.)) : outward);
  #else
    n = normalMatrix * outward;
  #endif
  eye = -view.xyz;
  yarn = vec2(mix(startPoint.w, endPoint.w, t), uv.x);
  tint = pigment.rgb;
  gl_Position = projectionMatrix * view;
}`;

const fragmentShader = `
varying vec3 tint, n, eye;
varying vec2 yarn;
void main() {
  vec3 N = normalize(n);
  vec3 L = mat3(viewMatrix)*normalize(vec3(-.6,.45,1.));
  float shine = pow(max(dot(N,normalize(L+normalize(eye))),0.),30.);
  float lit = dot(N,L);
  vec3 c = tint * (.49 + .77*max(lit,0.)) + vec3(.24*shine);
  #ifdef BEAD
    // Darken what turns away from the light, so undersides keep their shape.
    c *= 1. + .3*min(lit,0.);
  #else
    float m = yarn.x;
    float footprint = max(fwidth(m),.000001);
    float weave = sin(6.283185*(m*630.+yarn.y*5.))*sin(6.283185*(m*630.-yarn.y*5.));
    c *= 1. + .24*weave*(1.-smoothstep(.0001,.00085,footprint));
    float band = abs(fract(m/.157+.5)-.5)*.157;
    c *= 1.-.8*(1.-smoothstep(.001,.001+footprint,band))*(1.-smoothstep(.001,.005,footprint));
  #endif
  gl_FragColor = vec4(c,1.);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

const depthFragmentShader = `
  #include <packing>
  void main() { gl_FragColor = packDepthToRGBA(gl_FragCoord.z); }
`;

// One wound turn is one instance: a ring bent on the GPU from a straight tube.
const turnVertexShader = `
attribute vec4 centre, spin, pigment;
uniform float pixelScale;
varying vec3 tint, n, eye;
varying vec2 yarn;
void main() {
  vec3 u = normalize(cross(spin.xyz, abs(spin.z)<.9 ? vec3(0,0,1) : vec3(1,0,0)));
  vec3 v = cross(spin.xyz, u);
  float angle = 6.2831853 * (position.y + .5);
  vec3 radial = u*cos(angle) + v*sin(angle);
  vec3 middle = centre.xyz + radial*centre.w;
  float radius = max(pigment.w, -(modelViewMatrix * vec4(middle,1.)).z * pixelScale);
  vec3 outward = radial*position.x + spin.xyz*position.z;
  vec4 view = modelViewMatrix * vec4(middle + radius*outward, 1.);
  n = normalMatrix * outward;
  eye = -view.xyz;
  // Turns show occupancy. Keep them between two ink marks.
  yarn = vec2(.08, uv.x);
  tint = pigment.rgb;
  gl_Position = projectionMatrix * view;
}`;

// Cross section of an extruded bead: a flat top, two sides that lean out and a
// bottom. A course is 2 high here, so the bottom meets the top of the course
// below and nothing shows through a wall or an overhang.
// The top comes first, so a two-triangle draw range is the ribbon.
function beadGeometry() {
  const top = .66, bottom = top - 2;
  const section = [[-.75,top],[.75,top],[-1,bottom],[1,bottom]];
  const position = [], uv = [];
  for (const y of [-.5,.5]) {
    for (const [x,z] of section) { position.push(x,y,z); uv.push(0,y+.5); }
  }
  const quad = (a,b) => [a,b,b+4, a,b+4,a+4];
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(position,3));
  geometry.setAttribute('uv', new THREE.Float32BufferAttribute(uv,2));
  geometry.setIndex([...quad(0,1), ...quad(2,0), ...quad(1,3), ...quad(3,2)]);
  return geometry;
}
const RIBBON_INDICES = 6;

class Palette {
  constructor() {
    this.color = new THREE.Color();
    this.cache = new Map();
  }

  rgb(color) {
    let rgb = this.cache.get(color);
    if (!rgb) {
      this.color.set(color);
      rgb = [this.color.r, this.color.g, this.color.b];
      this.cache.set(color, rgb);
    }
    return rgb;
  }
}

export class StrandBatch {
  constructor(parent, bead = false) {
    this.parent = parent;
    this.bead = bead;
    const defines = bead ? { BEAD: 1 } : {};
    this.material = new THREE.ShaderMaterial({
      defines, vertexShader, fragmentShader,
      uniforms: { pixelScale: { value: 0 }, ribbon: { value: 0 }, lightRay: { value: new THREE.Vector3() } },
    });
    // Use the same positions for shadow maps without the screen-size floor.
    // A bead's shadow is a ribbon square to the light, at a quarter of the cost.
    this.depth = new THREE.ShaderMaterial({
      defines, vertexShader, fragmentShader: depthFragmentShader,
      uniforms: { pixelScale: { value: 0 }, ribbon: { value: 1 }, lightRay: { value: new THREE.Vector3(-2,1.5,3) } },
    });
    if (bead) this.material.shadowSide = THREE.DoubleSide;
    this.capacity = 4096;
    this.base = bead ? beadGeometry() : new THREE.CylinderGeometry(1, 1, 1, 8, 1, true);
    this.palette = new Palette();
    this.chunks = [];
    this.count = 0;
  }

  // Beads only. Thin on screen, so draw two triangles instead of eight.
  setRibbon(on) { this.material.uniforms.ribbon.value = +on; }

  _chunk() {
    const geometry = new THREE.InstancedBufferGeometry();
    geometry.index = this.base.index;
    geometry.setAttribute('position', this.base.attributes.position);
    geometry.setAttribute('uv', this.base.attributes.uv);
    const buffer = new THREE.InstancedInterleavedBuffer(new Float32Array(this.capacity * STRIDE), STRIDE);
    buffer.setUsage(THREE.DynamicDrawUsage);
    for (const [i, name] of ['startPoint', 'endPoint', 'pigment'].entries()) {
      geometry.setAttribute(name, new THREE.InterleavedBufferAttribute(buffer, 4, i * 4));
    }
    const mesh = new THREE.Mesh(geometry, this.material);
    mesh.customDepthMaterial = this.depth;
    mesh.castShadow = true;
    const chunk = { mesh, buffer, dirty: this.capacity, dirtyEnd: 0 };
    if (this.bead) {
      // Deposits never move, so each chunk can be skipped when out of frame.
      chunk.box = new THREE.Box3();
      geometry.boundingSphere = new THREE.Sphere();
      mesh.onBeforeRender = () => { geometry.drawRange.count = this.material.uniforms.ribbon.value ? RIBBON_INDICES : Infinity; };
      mesh.onBeforeShadow = () => { geometry.drawRange.count = RIBBON_INDICES; };
    } else {
      mesh.frustumCulled = false;
    }
    this.parent.add(mesh);
    this.chunks.push(chunk);
    return chunk;
  }

  _touch(index) {
    const chunk = this.chunks[Math.floor(index / this.capacity)];
    const local = index % this.capacity;
    chunk.dirty = Math.min(chunk.dirty, local);
    chunk.dirtyEnd = Math.max(chunk.dirtyEnd, local + 1);
    return chunk;
  }

  _grow(chunk, x, y, z, radius) {
    const { min, max } = chunk.box;
    min.x = Math.min(min.x, x-radius); min.y = Math.min(min.y, y-radius); min.z = Math.min(min.z, z-radius);
    max.x = Math.max(max.x, x+radius); max.y = Math.max(max.y, y+radius); max.z = Math.max(max.z, z+radius);
  }

  add(x, y, z, s, X, Y, Z, e, radius, color) {
    if (x === X && y === Y && z === Z) return;
    if (this.count === this.chunks.length * this.capacity) this._chunk();
    const chunk = this._touch(this.count);
    const i = (this.count++ % this.capacity) * STRIDE, a = chunk.buffer.array;
    a[i] = x; a[i+1] = y; a[i+2] = z; a[i+3] = s;
    a[i+4] = X; a[i+5] = Y; a[i+6] = Z; a[i+7] = e;
    const rgb = this.palette.rgb(color);
    a[i+8] = rgb[0]; a[i+9] = rgb[1]; a[i+10] = rgb[2];
    a[i+11] = radius;
    if (chunk.box) {
      this._grow(chunk, x, y, z, radius);
      this._grow(chunk, X, Y, Z, radius);
    }
  }

  // Moves the far end of an instance already added.
  _setEnd(index, x, y, z) {
    const chunk = this._touch(index);
    const i = (index % this.capacity) * STRIDE, a = chunk.buffer.array;
    a[i+4] = x; a[i+5] = y; a[i+6] = z;
    if (chunk.box) this._grow(chunk, x, y, z, a[i+11]);
  }

  // `lengths` holds the length of line up to each point, if they are uneven.
  addPolyline(points, count, color, radius, start, end, lengths = null) {
    const scale = (end - start) / (lengths ? lengths[count-1] || 1 : count - 1);
    const at = i => start + scale * (lengths ? lengths[i] : i);
    for (let i = 1; i < count; ++i) {
      const j = i * 3;
      this.add(points[j-3], points[j-2], points[j-1], at(i-1),
        points[j], points[j+1], points[j+2], at(i), radius || LINE_RADIUS, color);
    }
  }

  flush(visible = this.count) {
    for (let i = 0; i < this.chunks.length; ++i) {
      const chunk = this.chunks[i];
      const { mesh, buffer, dirty, dirtyEnd } = chunk;
      const count = Math.min(this.capacity, this.count - i * this.capacity);
      mesh.geometry.instanceCount = Math.max(0, Math.min(count, visible - i * this.capacity));
      mesh.visible = mesh.geometry.instanceCount > 0;
      if (dirtyEnd > dirty) {
        buffer.addUpdateRange(dirty * STRIDE, (dirtyEnd - dirty) * STRIDE);
        buffer.needsUpdate = true;
        chunk.dirty = this.capacity;
        chunk.dirtyEnd = 0;
        if (chunk.box) chunk.box.getBoundingSphere(mesh.geometry.boundingSphere);
      }
    }
  }

  clear() {
    for (const { mesh } of this.chunks) {
      mesh.removeFromParent();
      mesh.geometry.dispose();
    }
    this.chunks.length = this.count = 0;
  }

  dispose() {
    this.clear();
    this.depth.dispose();
    this.base.dispose();
    this.material.dispose();
  }
}

// Complete wound turns. A drum holds tens of turns that would otherwise cost
// 48 line segments each, rebuilt on every frame.
export class TurnBatch {
  constructor(parent, strands) {
    this.parent = parent;
    this.palette = strands.palette;
    this.material = new THREE.ShaderMaterial({
      vertexShader: turnVertexShader, fragmentShader, uniforms: strands.material.uniforms,
    });
    this.depth = new THREE.ShaderMaterial({
      vertexShader: turnVertexShader, fragmentShader: depthFragmentShader, uniforms: strands.depth.uniforms,
    });
    this.base = new THREE.CylinderGeometry(1, 1, 1, 6, 40, true);
    this.count = 0;
    this._allocate(128);
  }

  _allocate(capacity) {
    const array = new Float32Array(capacity * STRIDE);
    if (this.mesh) {
      array.set(this.buffer.array);
      this.mesh.removeFromParent();
      this.mesh.geometry.dispose();
    }
    const geometry = new THREE.InstancedBufferGeometry();
    geometry.index = this.base.index;
    geometry.setAttribute('position', this.base.attributes.position);
    geometry.setAttribute('uv', this.base.attributes.uv);
    this.buffer = new THREE.InstancedInterleavedBuffer(array, STRIDE);
    this.buffer.setUsage(THREE.DynamicDrawUsage);
    for (const [i, name] of ['centre', 'spin', 'pigment'].entries()) {
      geometry.setAttribute(name, new THREE.InterleavedBufferAttribute(this.buffer, 4, i * 4));
    }
    this.capacity = capacity;
    this.mesh = new THREE.Mesh(geometry, this.material);
    this.mesh.customDepthMaterial = this.depth;
    this.mesh.castShadow = true;
    this.mesh.frustumCulled = false;
    this.parent.add(this.mesh);
  }

  begin() {
    this.count = 0;
    this.changed = false;
  }

  add(centre, ringRadius, normal, radius, color) {
    if (this.count === this.capacity) {
      this._allocate(this.capacity * 2);
      this.changed = true;
    }
    const a = this.buffer.array, i = this.count++ * STRIDE;
    const rgb = this.palette.rgb(color);
    const next = [centre.x, centre.y, centre.z, ringRadius, normal.x, normal.y, normal.z, 0, rgb[0], rgb[1], rgb[2], radius || LINE_RADIUS];
    for (let k = 0; k < STRIDE; ++k) {
      const value = Math.fround(next[k]);
      if (a[i+k] !== value) { a[i+k] = value; this.changed = true; }
    }
  }

  // Winches bolted to the building keep the same turns for many frames.
  end() {
    this.mesh.geometry.instanceCount = this.count;
    this.mesh.visible = this.count > 0;
    if (!this.changed) return;
    this.buffer.addUpdateRange(0, this.count * STRIDE);
    this.buffer.needsUpdate = true;
  }

  dispose() {
    this.mesh.removeFromParent();
    this.mesh.geometry.dispose();
    this.base.dispose();
    this.material.dispose();
    this.depth.dispose();
  }
}

// The tool is sampled every physics step, a few hundredths of a millimetre
// apart. A bead grows until a sample strays further than this share of its
// width from the straight line, so visible deflections stay in the print.
const STRAIGHTNESS = .03;
const MAX_CHECKS = 32;

// Keep separate strokes for overlapping machines, and never connect across
// an intervening travel.
export class Deposits extends StrandBatch {
  constructor(parent) {
    super(parent, true);
    this.heads = new Map();
    // Beads started by the end of each event. Seeking never scans the print.
    this.ends = [];
    this.clipped = [];
  }

  append(pt, event, color, bead) {
    const first = pt.z <= (bead?.firstHeight || bead?.height || 0) + .00008;
    const width = event.beadWidth || (first && bead?.firstWidth) || bead?.width || .0008;
    const height = event.beadHeight || (first && bead?.firstHeight) || bead?.height || width*.58;
    const offset = !event.landedPos && bead?.height ? height*.5 : 0;
    let head = this.heads.get(event.machineId);
    if (!head) this.heads.set(event.machineId, head = { open: -1, checks: [], starts: [], stops: [], ids: [] });
    const distance = head.step === undefined ? Infinity : Math.hypot(pt.x-head.x, pt.y-head.y, pt.z-head.z);
    // Sparse positive E pulses can skip ticks on a continuous perimeter.
    const gap = event.step - head.step > 2;
    if (distance > .003 || (gap && distance > Math.min(.0005, width * .4))) {
      head.open = -1;
      head.from = { x:pt.x, y:pt.y, z:pt.z };
      Object.assign(head, { x:pt.x, y:pt.y, z:pt.z });
    } else if (distance > 0) {
      const same = head.color === color && head.width === width && head.height === height && head.offset === offset;
      if (head.open >= 0 && same && this._straight(head, pt, width*STRAIGHTNESS)) {
        this._setEnd(head.open, pt.x, pt.y, pt.z-offset);
        head.stops[head.stops.length-1] = this.ends.length;
      } else if (distance >= Math.min(.0005, width*.4) || head.open < 0) {
        // Start where the last bead stopped.
        const { x, y, z } = head.open >= 0 ? head : head.from;
        head.from = { x, y, z };
        head.checks.length = 0;
        head.open = this.count;
        this.add(x,y,z-offset,height/width, pt.x,pt.y,pt.z-offset,0, width*.5,color);
        Object.assign(head, { color, width, height, offset });
        head.starts.push(this.ends.length);
        head.stops.push(this.ends.length);
        head.ids.push(head.open);
      } else {
        // Too short for a bead of its own. Keep the corner where it is.
        head.step = event.step;
        this.ends.push(this.count);
        return;
      }
      const seen = head.checks.at(-1) ?? head.from;
      if (Math.hypot(pt.x-seen.x, pt.y-seen.y, pt.z-seen.z) >= width*.2) head.checks.push({ x:pt.x, y:pt.y, z:pt.z });
      Object.assign(head, { x:pt.x, y:pt.y, z:pt.z });
    }
    head.step = event.step;
    this.ends.push(this.count);
  }

  // Whether every sample since the bead began lies close to the line to pt.
  _straight({ from, checks }, pt, tolerance) {
    if (checks.length >= MAX_CHECKS) return false;
    const dx = pt.x-from.x, dy = pt.y-from.y, dz = pt.z-from.z;
    const lengthSq = dx*dx + dy*dy + dz*dz;
    if (!(lengthSq > 0)) return false;
    for (const p of checks) {
      const px = p.x-from.x, py = p.y-from.y, pz = p.z-from.z;
      const t = Math.min(1, Math.max(0, (px*dx + py*dy + pz*dz) / lengthSq));
      if ((px-t*dx)**2 + (py-t*dy)**2 + (pz-t*dz)**2 > tolerance**2) return false;
    }
    return true;
  }

  // Draw the print as it was after the first `events` extrusion events.
  showEvents(events) {
    for (const { index, end } of this.clipped) this._setEnd(index, ...end);
    this.clipped.length = 0;
    if (events < this.ends.length) {
      for (const { starts, stops, ids } of this.heads.values()) {
        // The last bead this machine had started by then may be unfinished.
        let low = 0, high = starts.length;
        while (low < high) {
          const middle = (low + high) >> 1;
          if (starts[middle] < events) low = middle + 1; else high = middle;
        }
        const k = low - 1;
        if (k < 0 || stops[k] < events) continue;
        const a = this.chunks[Math.floor(ids[k] / this.capacity)].buffer.array;
        const i = (ids[k] % this.capacity) * STRIDE;
        const share = (events - starts[k]) / (stops[k] - starts[k] + 1);
        this.clipped.push({ index: ids[k], end: [a[i+4], a[i+5], a[i+6]] });
        this._setEnd(ids[k], a[i] + (a[i+4]-a[i])*share, a[i+1] + (a[i+5]-a[i+1])*share, a[i+2] + (a[i+6]-a[i+2])*share);
      }
    }
    this.flush(events > 0 ? this.ends[Math.min(events, this.ends.length) - 1] ?? 0 : 0);
  }

  clear() {
    super.clear();
    this.heads.clear();
    this.ends.length = 0;
    this.clipped.length = 0;
  }
}
