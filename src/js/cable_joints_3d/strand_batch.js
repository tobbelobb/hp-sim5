import * as THREE from 'three';

// Expand a unit tube on the GPU. The two w components are material coordinates
// along the line, so the weave moves with paid-out material even on a fixed span.
const STRIDE = 12;
const vertexShader = `
attribute vec4 startPoint, endPoint, pigment;
uniform float pixelScale;
varying vec3 tint, n, eye;
varying vec2 yarn;
void main() {
  vec3 axis = endPoint.xyz - startPoint.xyz;
  float len = length(axis);
  axis /= max(len, 1.e-10);
  vec3 side = normalize(cross(axis, abs(axis.z)<.999 ? vec3(0,0,1) : vec3(0,1,0)));
  vec3 up = cross(side,axis);
  float t = position.y + .5;
  vec3 centre = mix(startPoint.xyz, endPoint.xyz, t);
  float px = -(modelViewMatrix * vec4(centre,1.)).z * pixelScale;
  float radius = max(pigment.w, px);
  vec3 outward = side * position.x + up * position.z;
  #ifdef BEAD
    // Round off joins and flatten the bead in the build direction.
    centre += axis * (t-.5) * min(.4*radius, len*.45);
    outward.z *= startPoint.w;
  #endif
  vec4 view = modelViewMatrix * vec4(centre + radius*outward, 1.);
  n = normalMatrix * outward;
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
  vec3 c = tint * (.49 + .77*max(dot(N,L),0.)) + vec3(.24*shine);
  #ifndef BEAD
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

export class StrandBatch {
  constructor(parent, bead = false) {
    this.parent = parent;
    this.material = new THREE.ShaderMaterial({
      defines: bead ? { BEAD: 1 } : {}, vertexShader, fragmentShader,
      uniforms: { pixelScale: { value: 0 } },
    });
    // Use the same positions for shadow maps without the screen-size floor.
    this.depth = new THREE.ShaderMaterial({
      defines: this.material.defines, vertexShader,
      uniforms: { pixelScale: { value: 0 } },
      fragmentShader: `
        #include <packing>
        void main() { gl_FragColor = packDepthToRGBA(gl_FragCoord.z); }
      `,
    });
    this.capacity = bead ? 8192 : 4096;
    this.base = new THREE.CylinderGeometry(1, 1, 1, bead ? 6 : 8, 1, true);
    this.color = new THREE.Color();
    this.colorCache = new Map();
    this.chunks = [];
    this.count = 0;
  }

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
    mesh.frustumCulled = false;
    mesh.customDepthMaterial = this.depth;
    mesh.castShadow = true;
    this.parent.add(mesh);
    const chunk = { mesh, buffer, dirty: this.capacity };
    this.chunks.push(chunk);
    return chunk;
  }

  add(x, y, z, s, X, Y, Z, e, radius, color) {
    if (x === X && y === Y && z === Z) return;
    const chunk = this.chunks[Math.floor(this.count / this.capacity)] || this._chunk();
    const local = this.count++ % this.capacity;
    const i = local * STRIDE, a = chunk.buffer.array;
    a[i] = x; a[i+1] = y; a[i+2] = z; a[i+3] = s;
    a[i+4] = X; a[i+5] = Y; a[i+6] = Z; a[i+7] = e;
    let rgb = this.colorCache.get(color);
    if (!rgb) {
      this.color.set(color);
      rgb = [this.color.r, this.color.g, this.color.b];
      this.colorCache.set(color, rgb);
    }
    a[i+8] = rgb[0]; a[i+9] = rgb[1]; a[i+10] = rgb[2];
    a[i+11] = radius;
    chunk.dirty = Math.min(chunk.dirty, local);
  }

  addPolyline(points, count, color, radius, start, end) {
    const step = (end - start) / (count - 1);
    for (let i = 1; i < count; ++i) {
      const j = i * 3;
      this.add(points[j-3], points[j-2], points[j-1], start + (i-1)*step,
        points[j], points[j+1], points[j+2], start + i*step, radius || .00078, color);
    }
  }

  flush(visible = this.count) {
    for (let i = 0; i < this.chunks.length; ++i) {
      const { mesh, buffer, dirty } = this.chunks[i];
      const count = Math.min(this.capacity, this.count - i * this.capacity);
      mesh.geometry.instanceCount = Math.max(0, Math.min(count, visible - i * this.capacity));
      mesh.visible = mesh.geometry.instanceCount > 0;
      if (count > dirty) {
        buffer.addUpdateRange(dirty * STRIDE, (count - dirty) * STRIDE);
        buffer.needsUpdate = true;
        this.chunks[i].dirty = this.capacity;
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

// Keep separate strokes for overlapping machines. Collapse very short
// consecutive feed moves, and never connect across an intervening travel.
export class Deposits extends StrandBatch {
  constructor(parent) {
    super(parent, true);
    this.heads = new Map();
    this.ends = [];
    this.coarseHeads = new Map();
    this.pointEnds = [];
  }

  // Subpixel overview. Keep an index into the shared point renderer so
  // seeking never needs to scan the print, even after clock decimation.
  overview(cloud, pt, event, color, bead) {
    if (pt) {
      const last = this.coarseHeads.get(event.machineId);
      const spacing = Math.min(event.beadWidth || bead?.width || .0008, .0008) * .6;
      if (!last || color !== last.color ||
          (pt.x-last.x)**2 + (pt.y-last.y)**2 + (pt.z-last.z)**2 >= spacing**2) {
        cloud.appendPoint(pt.x, pt.y, pt.z, color);
        this.coarseHeads.set(event.machineId, { x:pt.x, y:pt.y, z:pt.z, color });
      }
    }
    this.pointEnds.push(cloud.totalPoints);
  }

  append(pt, event, color, bead) {
    const first = pt.z <= (bead?.firstHeight || bead?.height || 0) + .00008;
    const width = event.beadWidth || (first && bead?.firstWidth) || bead?.width || .0008;
    const height = event.beadHeight || (first && bead?.firstHeight) || bead?.height || width*.58;
    const offset = !event.landedPos && bead?.height ? height*.5 : 0;
    const key = event.machineId;
    const last = this.heads.get(key);
    const distance = last && Math.hypot(pt.x-last.x, pt.y-last.y, pt.z-last.z);
    // Sparse positive E pulses can skip ticks on a continuous perimeter.
    const gap = last && event.step - last.step > 2;
    if (!last || distance > .003 || (gap && distance > Math.min(.0005, width * .4))) {
      this.heads.set(key, { ...pt, step: event.step });
    } else {
      last.step = event.step;
      if (distance >= Math.min(.0005, width*.4)) {
        this.add(last.x,last.y,last.z-offset,height/width, pt.x,pt.y,pt.z-offset,0, width*.5,color);
        Object.assign(last, pt);
      }
    }
    this.ends.push(this.count);
  }

  clear() {
    super.clear();
    this.coarseHeads.clear();
    this.pointEnds.length = 0;
    this.heads.clear();
    this.ends.length = 0;
  }
}
