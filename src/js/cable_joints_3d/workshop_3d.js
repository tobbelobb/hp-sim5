import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { PositionComponent } from './ecs.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { WorkshopMounts } from './workshop_mounts.js';
import { Deposits, StrandBatch } from './strand_batch.js';

const UP = new THREE.Vector3(0, 1, 0);

// A tileable aggregate texture. Generate it once when entering the workshop.
function stone() {
  const size = 256, data = new Uint8Array(size * size * 4);
  let seed = 43;
  const noise = () => (seed = Math.imul(1664525, seed) + 1013904223 >>> 0) / 4294967296 - .5;
  const field = new Float32Array(size * size);
  for (let n = 4; n <= size; n *= 2) {
    const layer = Float32Array.from({ length: n*n }, noise);
    const at = (x, y) => layer[(y % n)*n + x % n];
    for (let i = 0; i < field.length; ++i) {
      const u = (i % size)*n/size, v = Math.floor(i/size)*n/size;
      const x = Math.floor(u), y = Math.floor(v);
      const row = j => at(x,j)*(1-u+x) + at(x+1,j)*(u-x);
      field[i] += (row(y)*(1-v+y) + row(y+1)*(v-y)) * (n === size ? 56 : 23);
    }
  }
  for (let i = 0; i < field.length; ++i) {
    const c = THREE.MathUtils.clamp(194 + field[i] - (noise() > .494 ? 80 : 0), 0, 255);
    data.fill(c, i*4, i*4+3);
    data[i*4+3] = 255;
  }
  const map = new THREE.DataTexture(data, size, size);
  map.wrapS = map.wrapT = THREE.RepeatWrapping;
  map.generateMipmaps = true;
  map.magFilter = THREE.LinearFilter;
  map.minFilter = THREE.LinearMipmapLinearFilter;
  map.needsUpdate = true;
  return map;
}

// One mesh per rotating part. Colour bands, groove and axle share its transform.
function turned(profile, mark = false) {
  const sides = 28;
  const g = new THREE.LatheGeometry(profile.map(([r,y]) => new THREE.Vector2(r,y)), sides);
  const colors = new THREE.BufferAttribute(new Float32Array(g.attributes.position.count * 3), 3);
  const c = new THREE.Color();
  for (let i = 0; i < colors.count; ++i) {
    const [r,,color] = profile[i % profile.length];
    c.set(mark && r > .72 && Math.floor(i/profile.length) === 3 ? 0xf28038 : color);
    colors.setXYZ(i, c.r, c.g, c.b);
  }
  g.setAttribute('color', colors);
  return g;
}

function wheel() {
  const rubber = 0x27323b, steel = 0xb7bdbe, alloy = 0x707c84;
  const half = [[0,-.68,rubber],[.21,-.68,steel],[.23,-.52,alloy],[.35,-.52,steel],
    [.36,-.45,rubber],[.74,-.45,rubber],[.76,-.5,alloy],[1.14,-.5,steel],
    [1.16,-.39,alloy],[1.03,-.21,alloy],[.96,-.13,rubber]];
  return turned([...half, ...half.slice().reverse().map(([r,y,c]) => [r,-y,c])], true);
}

function nozzle() {
  const brass = 0xe59a42, dark = 0x2a353d, steel = 0xbfc3c5;
  const profile = [[0,0,brass],[.0005,0,brass],[.002,.036,brass],[.002,.07,brass],
    [.004,.08,brass],[.004,.12,brass],[.006,.12,dark],[.006,.16,dark]];
  for (let i = 0; i < 5; ++i) {
    const y = .16 + i*.027;
    profile.push([.008,y,steel],[.008,y+.015,steel],[.006,y+.016,dark],[.006,y+.027,dark]);
  }
  return turned([...profile,[.011,.30,dark],[.011,.34,steel],[.010,.35,steel],
    [.010,.79,steel],[.011,.80,dark],[.011,.87,dark],[.012,.88,steel],
    [.012,.96,steel],[.01,.97,dark],[.01,1,dark],[0,1,dark]]);
}

export class Workshop3D {
  constructor(render) {
    this.render = render;
    const { scene, renderer, stage } = render;
    this.group = new THREE.Group();
    scene.add(this.group);
    stage.group.visible = false;
    render.axes.visible = false;
    render.cableLines.object.visible = false;
    this.lines = new StrandBatch(this.group);
    this.deposits = new Deposits(this.group);
    this.wheel = wheel();
    this.tool = nozzle();
    this.beam = new RoundedBoxGeometry(1,1,1,1,.09);
    this.mounts = new WorkshopMounts(this.group, this.beam);
    this.ceramic = new THREE.MeshStandardMaterial({ color: 0xfff1cf, metalness: .03, roughness: .22 });
    this.ring = new THREE.TorusGeometry(.00278,.00118,14,32);
    this.metal = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .33, metalness: .7 });
    this.aluminium = new THREE.MeshStandardMaterial({ color: 0xb8bec2, metalness: .74, roughness: .37 });
    this.parts = [];
    this.axis = new THREE.Vector3();
    this.texture = stone();
    this.texture.repeat.set(28,28);
    this.bedMap = this.texture.clone();
    this.bedMap.repeat.set(5,5);
    this.bedMap.needsUpdate = true;
    const surface = (color, map, geometry) => {
      const mesh = new THREE.Mesh(geometry, new THREE.MeshLambertMaterial({ color, map }));
      mesh.receiveShadow = true;
      this.group.add(mesh);
      return mesh;
    };
    this.floor = surface(0x928779, this.texture, new THREE.PlaneGeometry(48,48));
    this.bed = surface(0xe4d2b7, this.bedMap, new RoundedBoxGeometry(1,1,.022,2,.002));
    this.bed.position.z = -.011;
    this.bed.castShadow = true;
    // Broad window light on the work surface. Keep it in world coordinates
    // so the pattern stays fixed while orbiting or changing the print bounds.
    for (const surface of [this.floor, this.bed]) {
      surface.material.onBeforeCompile = shader => {
        shader.vertexShader = 'varying vec2 site;\n' + shader.vertexShader.replace(
          '#include <worldpos_vertex>',
          '#include <worldpos_vertex>\nsite = (modelMatrix*vec4(transformed,1.)).xy;');
        shader.fragmentShader = 'varying vec2 site;\n' + shader.fragmentShader.replace(
          '#include <color_fragment>',
          `#include <color_fragment>
           vec2 p = vec2(dot(site,vec2(.89,.46)),dot(site,vec2(-.2,.98)));
           vec2 panes = abs(fract((p+.22)/vec2(1.71,2.38))-.5);
           float light = smoothstep(.015,.083,panes.x)*smoothstep(.01,.054,panes.y);
           diffuseColor.rgb *= mix(vec3(.59,.65,.73),vec3(1.15,1.10,1.03),light);`);
      };
    }
    this.light = new THREE.DirectionalLight(0xffeddb, 2.45);
    const sky = new THREE.HemisphereLight(0xfffaf3,0xb6aaaa,.92);
    sky.position.set(0,0,1);
    this.group.add(this.light, this.light.target, sky);
    // Software rasterizers spend most of their time on the shadow pass.
    this.light.castShadow = stage.floor.visible;
    this.light.shadow.mapSize.set(1024,1024);
    this.light.shadow.bias = -.00012;
    this.light.shadow.normalBias = .00032;
    this.shadows = renderer.shadowMap.enabled;
    renderer.shadowMap.enabled = this.light.castShadow;
    scene.background.set(0xbfb8ab);
  }

  _part(geometry, material, a, b, width) {
    const length = this.axis.subVectors(b,a).length();
    if (length < 1e-6) return;
    let mesh = this.parts[this.used++];
    if (!mesh) {
      mesh = new THREE.Mesh(geometry, material);
      mesh.castShadow = mesh.receiveShadow = true;
      this.group.add(mesh);
      this.parts.push(mesh);
    }
    mesh.geometry = geometry;
    mesh.material = material;
    mesh.visible = true;
    mesh.position.copy(a);
    if (geometry === this.beam) mesh.position.lerp(b,.5);
    mesh.quaternion.setFromUnitVectors(UP,this.axis.divideScalar(length));
    mesh.scale.set(width,length,width);
  }

  update(world) {
    const r = this.render;
    const px = 2 * Math.tan(r.camera.fov*Math.PI/360) / r._viewportHeight();
    this.lines.material.uniforms.pixelScale.value = px*.67;
    this.deposits.material.uniforms.pixelScale.value = px*.92;
    this.lines.count = 0;
    this.floor.position.z = r.stage.floor.position.z - .006;
    this.mounts.update(world,this.floor.position.z);
    const eye = r.machineDetails.pools.eyelet.mesh;
    eye.material = this.ceramic;
    eye.geometry = this.ring;
    const b = r.referenceMetadata?.bounds;
    this.bed.scale.x = b ? Math.max(.38, 2*Math.max(Math.abs(b.maxX),Math.abs(b.minX))+.15) : 1.6;
    this.bed.scale.y = b ? Math.max(.24, 2*Math.max(Math.abs(b.maxY),Math.abs(b.minY))+.15) : 1.6;
    // Keep low floor anchors accessible when inspecting from underneath.
    this.bed.visible = r.camera.position.z > 0;
    this.floor.visible = r.camera.position.z > this.floor.position.z;
    const target = this.light.target.position.copy(r._getViewTarget());
    this.light.position.set(target.x-2, target.y+1.5, target.z+3);
    const size = THREE.MathUtils.clamp(r.camera.position.distanceTo(target)*.68,.22,6);
    if (size !== this.extent) {
      this.extent = size;
      const camera = this.light.shadow.camera;
      Object.assign(camera,{left:-size,right:size,bottom:-size,top:size,near:.01,far:12});
      camera.updateProjectionMatrix();
    }
    this.used = 0;
    const [id] = world.query([ExtruderComponent]);
    const ext = world.getComponent(id, ExtruderComponent);
    for (const [key, tip] of Object.entries(ext?.machineTips || {})) {
      const cold = ext.machineColdEnds[key] || ext.machineCenters[key];
      if (!cold) continue;
      this._part(this.tool,this.metal,tip,cold,1);
      const centre = ext.machineEffectorCenters[key] || cold;
      for (const entity of ext.centerSources[key] || []) {
        const pos = world.getComponent(entity,PositionComponent)?.pos;
        if (pos) this._part(this.beam,this.aluminium,centre,pos,.011);
      }
    }
    for (let i = this.used; i < this.parts.length; ++i) this.parts[i].visible = false;
    for (const {mesh} of Object.values(r.machineDetails.pools)) mesh.castShadow = true;
  }

  dispose() {
    const r = this.render;
    r.renderer.shadowMap.enabled = this.shadows;
    r.stage.group.visible = r.axes.visible = r.cableLines.object.visible = true;
    for (const {mesh} of Object.values(r.machineDetails.pools)) mesh.castShadow = false;
    this.group.removeFromParent();
    const eye = r.machineDetails.pools.eyelet;
    eye.mesh.geometry = eye.geometry;
    eye.mesh.material = eye.material;
    this.ring.dispose();
    this.ceramic.dispose();
    this.mounts.dispose();
    this.lines.dispose();
    this.deposits.dispose();
    this.light.dispose();
    for (const item of [this.wheel,this.tool,this.beam,this.metal,this.aluminium,this.texture,
      this.bedMap,this.floor.geometry,this.bed.geometry,this.floor.material,this.bed.material]) item.dispose();
  }
}
