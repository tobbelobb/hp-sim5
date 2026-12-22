import * as THREE from 'three';
import {
  OrientationComponent, PositionComponent, RadiusComponent, RigidBodyComponent, SceneEntityInfoComponent,
} from './ecs.js';

import { bearingHolders } from './bearing_holders.js';

// Visual mounting stock, not simulated colliders. Stay within one rigid body
// when finding the corner that carries a wheel or line guide.
export class WorkshopMounts {
  constructor(parent, geometry) {
    this.parent = parent;
    this.geometry = geometry;
    this.material = new THREE.MeshStandardMaterial({ roughness: .48, metalness: .35 });
    this.pose = new THREE.Object3D();
    this.color = new THREE.Color();
    this.holders = new Map();
    this.stock = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .32, metalness: .62 });
  }

  _clearHolders() {
    for (const mesh of this.holders.values()) {
      mesh.removeFromParent();
      mesh.geometry.dispose();
    }
    this.holders.clear();
  }

  _build(world) {
    this.version = world.getResource('sceneGeneration');
    this.structureVersion = world.structureVersion;
    this.bodyCount = world.query([RigidBodyComponent]).length;
    this._clearHolders();
    this.stations = [];
    const tags = id => world.getComponent(id,SceneEntityInfoComponent)?.tags ?? [];
    const moving = new Set();
    for (const id of world.query([RigidBodyComponent])) {
      const members = world.getComponent(id,RigidBodyComponent).members;
      for (const child of members) moving.add(child);
      const geometry = bearingHolders(world, members);
      if (!geometry) continue;
      const mesh = new THREE.Mesh(geometry, this.stock);
      mesh.name = 'Bearing holders';
      mesh.castShadow = mesh.receiveShadow = true;
      this.holders.set(id, mesh);
      this.parent.add(mesh);
    }
    for (const i of world.query([SceneEntityInfoComponent,PositionComponent])) {
      if (moving.has(i)) continue;
      if (tags(i).includes('Spool')) this.stations.push([i,true]);
      else if (tags(i).includes('Anchor')) this.stations.push([i,false]);
    }
    this.mesh?.removeFromParent();
    this.mesh?.dispose();
    const capacity = this.stations.length*8 + 4;
    this.mesh = new THREE.InstancedMesh(this.geometry,this.material,capacity);
    this.mesh.frustumCulled = false;
    this.mesh.castShadow = this.mesh.receiveShadow = true;
    this.mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.parent.add(this.mesh);
  }

  _box(x,y,z,w,d,h,tint) {
    this.pose.position.set(x,y,z);
    this.pose.scale.set(w,d,h);
    this.pose.quaternion.identity();
    this._add(tint);
  }

  _add(tint) {
    this.pose.updateMatrix();
    this.mesh.setMatrixAt(this.mesh.count,this.pose.matrix);
    this.mesh.setColorAt(this.mesh.count++,this.color.set(tint));
  }

  update(world,floor) {
    if (!this.mesh || this.version !== world.getResource('sceneGeneration')
        || this.structureVersion !== world.structureVersion
        || this.bodyCount !== world.query([RigidBodyComponent]).length) this._build(world);
    this.mesh.count = 0;
    const pos = id => world.getComponent(id,PositionComponent)?.pos;
    for (const [id,mesh] of this.holders) {
      const p = pos(id);
      const q = world.getComponent(id,OrientationComponent)?.quaternion;
      if (!p || !q) continue;
      mesh.position.copy(p);
      mesh.quaternion.copy(q);
    }
    let ceiling = -Infinity;
    for (const [id] of this.stations) ceiling = Math.max(ceiling, (pos(id)?.z ?? -Infinity) + .09);
    for (const [id,spool] of this.stations) {
      const p = pos(id);
      if (!p) continue;
      const h = p.z-floor;
      if (h < .015) continue;
      // High returns hang from the ceiling. A floor stand would cross the work.
      if (h > .6) {
        this._hang(p, ceiling, spool ? world.getComponent(id,RadiusComponent)?.radius || .01 : 0);
        continue;
      }
      const r = world.getComponent(id,RadiusComponent)?.radius || .01;
      const width = spool ? Math.max(.048,1.8*r) : .014;
      const z = p.z - (spool ? r*1.22 : .006);
      if (z > floor) this._box(p.x,p.y,(z+floor)/2,width,width,z-floor,0x4d585f);
      const base = width*2;
      this._box(p.x,p.y,floor+.003,base,base,.006,0xa7aeb0);
      if (spool) {
        this._box(p.x,p.y,p.z-.85*r,.3*r,.3*r,r,0x92999c);
        this._box(p.x,p.y,z+.002,width*1.04,width*1.04,.004,0x838991);
        for (const x of [-1,1]) for (const y of [-1,1]) {
          this._box(p.x+x*base*.39,p.y+y*base*.39,floor+.007,.006,.006,.003,0x454947);
        }
      }
    }
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }

  _hang(p, ceiling, r) {
    const width = r ? Math.max(.048,1.8*r) : .014;
    const z = p.z + (r ? r*1.22 : .006);
    if (ceiling > z) this._box(p.x,p.y,(z+ceiling)/2,width,width,ceiling-z,0x4d585f);
    if (r) this._box(p.x,p.y,p.z+.85*r,.3*r,.3*r,r,0x92999c);
    this._box(p.x,p.y,ceiling+.003,width*2+.03,width*2+.03,.006,0xa7aeb0);
  }

  dispose() {
    this._clearHolders();
    this.stock.dispose();
    this.mesh?.dispose();
    this.material.dispose();
  }
}
