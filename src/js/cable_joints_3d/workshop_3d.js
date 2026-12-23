import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { PositionComponent } from './ecs.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { WorkshopMounts } from './workshop_mounts.js';
import { Deposits, LINE_RADIUS, StrandBatch, TurnBatch } from './strand_batch.js';
import { MAX_DRAPE_POINTS, writeDrapedCable } from './cable_drape.js';
import { MovingLines } from './loose_line.js';

const UP = new THREE.Vector3(0, 1, 0);
const LIGHT_OFFSET = new THREE.Vector3(-2, 1.5, 3);
const SHADOW_MAP_SIZE = 2048;
// Quiet, neutral surroundings. The lines, the tool and the print carry the colour.
const WORKSHOP_BACKDROP = 0x30363b;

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
    const c = THREE.MathUtils.clamp(205 + field[i]*.7 - (noise() > .497 ? 34 : 0), 0, 255);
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
// The mark is a sector of its own with sharp edges, so rotation is easy to read.
function turned(profile, mark = false) {
  const outline = profile.map(([r,y]) => new THREE.Vector2(r,y));
  const c = new THREE.Color();
  const sector = (sides, from, sweep, marked) => {
    const g = new THREE.LatheGeometry(outline, sides, from, sweep);
    const colors = new THREE.BufferAttribute(new Float32Array(g.attributes.position.count * 3), 3);
    for (let i = 0; i < colors.count; ++i) {
      const [r,,color] = profile[i % profile.length];
      c.set(marked && r > .3 ? 0xf28038 : color);
      colors.setXYZ(i, c.r, c.g, c.b);
    }
    g.setAttribute('color', colors);
    return g;
  };
  if (!mark) return sector(28, 0, Math.PI*2, false);
  const width = Math.PI/14;
  const parts = [sector(27, width, Math.PI*2 - width, false), sector(1, 0, width, true)];
  const merged = mergeGeometries(parts);
  for (const part of parts) part.dispose();
  return merged;
}

function wheel() {
  const rubber = 0x3d4a54, steel = 0xc3c9ca, alloy = 0x87939b;
  const half = [[0,-.68,rubber],[.21,-.68,steel],[.23,-.52,alloy],[.35,-.52,steel],
    [.36,-.45,rubber],[.74,-.45,rubber],[.76,-.5,alloy],[1.14,-.5,steel],
    [1.16,-.39,alloy],[1.03,-.21,alloy],[.96,-.13,rubber]];
  return turned([...half, ...half.slice().reverse().map(([r,y,c]) => [r,-y,c])], true);
}

function nozzle() {
  const brass = 0xe8a552, dark = 0x46535c, steel = 0xc6cacc;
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
    this.backdrop = WORKSHOP_BACKDROP;
    const { scene, renderer, stage } = render;
    this.group = new THREE.Group();
    scene.add(this.group);
    stage.group.visible = false;
    render.axes.visible = false;
    render.cableLines.object.visible = false;
    this.lines = new StrandBatch(this.group);
    this.turns = new TurnBatch(this.group, this.lines);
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
    this.spanPoints = new Float32Array(MAX_DRAPE_POINTS * 3);
    this.spanLengths = new Float32Array(MAX_DRAPE_POINTS);
    this.moving = new MovingLines();
    // Where a line lies: as drawn, and as it moves whatever the camera does.
    this.rest = { floorZ: 0, bed: { z: 0, halfX: 0, halfY: 0 } };
    this.touch = { floorZ: 0, bed: { z: 0, halfX: 0, halfY: 0 } };
    // The same for lines that run beneath the bed
    this.restBelow = { floorZ: 0, bed: null };
    this.touchBelow = { floorZ: 0, bed: null };
    this.copies = new WeakMap();
    this.fresh = null;
    this.texture = stone();
    this.texture.repeat.set(28,28);
    this.texture.anisotropy = 4;
    this.bedMap = this.texture.clone();
    this.bedMap.repeat.set(5,5);
    this.bedMap.needsUpdate = true;
    const surface = (color, map, geometry) => {
      const mesh = new THREE.Mesh(geometry, new THREE.MeshLambertMaterial({ color, map }));
      mesh.receiveShadow = true;
      this.group.add(mesh);
      return mesh;
    };
    this.floor = surface(0x74787a, this.texture, new THREE.PlaneGeometry(48,48));
    this.bed = surface(0xe6dfd2, this.bedMap, new RoundedBoxGeometry(1,1,.022,2,.002));
    this.bed.position.z = -.011;
    this.bed.castShadow = true;
    // The bed stands on something. Set back so its own edge stays readable.
    this.plinth = surface(0x7d868b, null, new THREE.BoxGeometry(1,1,1));
    this.plinth.castShadow = true;
    // A pool of light on the installation that falls off into the backdrop.
    // The eye goes to the machine, and the floor has no visible end.
    this.pool = { reach: { value: new THREE.Vector2(3,8) }, backdrop: { value: new THREE.Color(WORKSHOP_BACKDROP).convertLinearToSRGB() } };
    this.floor.material.onBeforeCompile = shader => {
      Object.assign(shader.uniforms, this.pool);
      shader.vertexShader = 'varying vec2 site;\n' + shader.vertexShader.replace(
        '#include <worldpos_vertex>',
        '#include <worldpos_vertex>\nsite = (modelMatrix*vec4(transformed,1.)).xy;');
      shader.fragmentShader = 'varying vec2 site;\nuniform vec2 reach;\nuniform vec3 backdrop;\n' + shader.fragmentShader.replace(
        '#include <dithering_fragment>',
        `float falloff = smoothstep(reach.x, reach.y, length(site));
         gl_FragColor.rgb = mix(gl_FragColor.rgb, backdrop, falloff);
         #include <dithering_fragment>`);
    };
    this.light = new THREE.DirectionalLight(0xfff1e2, 2.15);
    const sky = new THREE.HemisphereLight(0xf5f8fb,0xb9b7b4,1.35);
    sky.position.set(0,0,1);
    this.group.add(this.light, this.light.target, sky);
    // Software rasterizers spend most of their time on the shadow pass.
    this.light.castShadow = stage.floor.visible;
    this.light.shadow.mapSize.set(SHADOW_MAP_SIZE,SHADOW_MAP_SIZE);
    this.light.shadow.bias = -.00012;
    this.light.shadow.normalBias = .00032;
    this.shadows = renderer.shadowMap.enabled;
    renderer.shadowMap.enabled = this.light.castShadow;
    const ray = LIGHT_OFFSET.clone().normalize();
    this.lightRight = new THREE.Vector3(0,0,1).cross(ray).normalize();
    this.lightUp = ray.clone().cross(this.lightRight);
    scene.background.set(WORKSHOP_BACKDROP);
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

  // Fit the shadow map to the view in steps, and move it by whole texels.
  // Otherwise shadow edges crawl whenever the camera zooms or follows a part.
  _aimShadows(r) {
    const target = this.light.target.position.copy(r._getViewTarget());
    const wanted = THREE.MathUtils.clamp(r.camera.position.distanceTo(target)*.68,.22,6);
    const size = Math.min(6, 2 ** (Math.ceil(Math.log2(wanted)*2)/2));
    if (size !== this.extent) {
      this.extent = size;
      const camera = this.light.shadow.camera;
      Object.assign(camera,{left:-size,right:size,bottom:-size,top:size,near:.01,far:12});
      camera.updateProjectionMatrix();
    }
    const texel = 2*size/SHADOW_MAP_SIZE;
    for (const axis of [this.lightRight, this.lightUp]) {
      const along = target.dot(axis);
      target.addScaledVector(axis, Math.round(along/texel)*texel - along);
    }
    this.light.position.copy(target).add(LIGHT_OFFSET);
  }

  update(world) {
    const r = this.render;
    const px = 2 * Math.tan(r.camera.fov*Math.PI/360) / r._viewportHeight();
    this.lines.material.uniforms.pixelScale.value = px*.67;
    this.deposits.material.uniforms.pixelScale.value = px*.92;
    this.lines.count = 0;
    this.turns.begin();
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
    const height = -.022 - this.floor.position.z;
    this.plinth.visible = this.bed.visible && height > .004;
    if (this.plinth.visible) {
      this.plinth.position.z = this.floor.position.z + height/2;
      this.plinth.scale.set(this.bed.scale.x*.86, this.bed.scale.y*.86, height);
    }
    // Lines are drawn at least a pixel or so wide. Lay them that much higher
    // too, or the surface hides half of a line seen from afar.
    const lift = Math.max(LINE_RADIUS, px*.67*r.camera.position.distanceTo(r._getViewTarget()));
    for (const [surfaces, up] of [[this.rest, lift], [this.touch, LINE_RADIUS]]) {
      surfaces.floorZ = this.floor.position.z + up;
      Object.assign(surfaces.bed, { z: up, halfX: this.bed.scale.x/2 + up, halfY: this.bed.scale.y/2 + up });
    }
    const reach = r.stage.floor.scale.x/6;
    this.pool.reach.value.set(reach*.75, reach*2.6);
    this._aimShadows(r);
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

  // Lines between fixed guides below the surface run around or under the bed.
  _under(joint, surfaces, below) {
    const a = joint.attachmentPointA_world, b = joint.attachmentPointB_world;
    const moving = this.render._stageMovingMembers;
    if (a.z > 0 || b.z > 0 || moving.has(joint.entityA) || moving.has(joint.entityB)) return surfaces;
    below.floorZ = surfaces.floorZ;
    return below;
  }

  // A plain copy of the joint's ends, entities and length, as of now. Reading
  // those of the solver itself again and again is slow. Splitting and merging
  // lines can give a joint other entities, so copy those too.
  _copy(joint) {
    let copy = this.copies.get(joint);
    if (!copy) {
      copy = { attachmentPointA_world: { x: 0, y: 0, z: 0 }, attachmentPointB_world: { x: 0, y: 0, z: 0 }, restLength: 0, entityA: 0, entityB: 0 };
      this.copies.set(joint, copy);
    }
    copy.entityA = joint.entityA;
    copy.entityB = joint.entityB;
    const a = joint.attachmentPointA_world, b = joint.attachmentPointB_world, ca = copy.attachmentPointA_world, cb = copy.attachmentPointB_world;
    ca.x = a.x; ca.y = a.y; ca.z = a.z;
    cb.x = b.x; cb.y = b.y; cb.z = b.z;
    copy.restLength = joint.restLength;
    return copy;
  }

  // Let a line move on to `time`. Call once per picture, before writeSpan.
  // `start` is where on the material the span begins, `stiffness` the line's EA
  // and `force` its tension.
  moveSpan(joint, start, time, stiffness, force) {
    const copy = this._copy(joint);
    this.fresh = joint;
    this.moving.advance(copy, start, time, this._under(copy, this.touch, this.touchBelow), stiffness, force);
  }

  // The free span of a line, resting on the bed and the floor where it reaches
  // them. Fills spanLengths to match, and returns the number of points.
  writeSpan(joint, points = this.spanPoints) {
    const copy = this.fresh === joint ? this.copies.get(joint) : this._copy(joint);
    this.fresh = null;
    const surfaces = this._under(copy, this.rest, this.restBelow), line = this.moving.get(copy);
    if (line) return line.write(points, this.spanLengths, surfaces);
    return writeDrapedCable(points, this.spanLengths, copy.attachmentPointA_world, copy.attachmentPointB_world, copy.restLength, surfaces);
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
    this.turns.dispose();
    this.lines.dispose();
    this.deposits.dispose();
    this.light.dispose();
    for (const item of [this.wheel,this.tool,this.beam,this.metal,this.aluminium,this.texture,
      this.bedMap,this.floor.geometry,this.bed.geometry,this.floor.material,this.bed.material,
      this.plinth.geometry,this.plinth.material]) item.dispose();
  }
}
