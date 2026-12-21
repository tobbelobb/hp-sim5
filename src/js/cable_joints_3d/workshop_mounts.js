import * as THREE from 'three';
import {
  PositionComponent, RadiusComponent, RigidBodyComponent, SceneEntityInfoComponent,
} from './ecs.js';

const Y = new THREE.Vector3(0,1,0);

// Visual mounting stock, not simulated colliders. Stay within one rigid body
// when finding the corner that carries a wheel or line guide.
export class WorkshopMounts {
  constructor(parent, geometry) {
    this.parent = parent;
    this.geometry = geometry;
    this.material = new THREE.MeshStandardMaterial({ roughness: .41, metalness: .58 });
    this.pose = new THREE.Object3D();
    this.color = new THREE.Color();
    this.dir = new THREE.Vector3();
    this.a = new THREE.Vector3();
    this.b = new THREE.Vector3();
  }

  _build(world) {
    this.version = world.structureVersion;
    this.supports = [];
    this.stations = [];
    const tags = id => world.getComponent(id,SceneEntityInfoComponent)?.tags ?? [];
    const pos = id => world.getComponent(id,PositionComponent)?.pos;
    const moving = new Set();
    for (const id of world.query([RigidBodyComponent])) {
      const members = world.getComponent(id,RigidBodyComponent).members;
      const corners = members.filter(i => tags(i).includes('Attachment') && pos(i));
      for (const i of members) {
        moving.add(i);
        const point = pos(i);
        if (!point || !tags(i).some(t => t === 'Wheel' || t === 'Pinhole')) continue;
        let best = .12, owner;
        for (const j of corners) {
          const dist = point.distanceTo(pos(j));
          if (dist < best) { best = dist; owner = j; }
        }
        if (owner != null) this.supports.push([i,owner]);
      }
    }
    for (const i of world.query([SceneEntityInfoComponent,PositionComponent])) {
      if (moving.has(i)) continue;
      if (tags(i).includes('Spool')) this.stations.push([i,true]);
      else if (tags(i).includes('Anchor')) this.stations.push([i,false]);
    }
    this.mesh?.removeFromParent();
    this.mesh?.dispose();
    const capacity = this.supports.length*2 + this.stations.length*8 + 4;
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

  _bar(a,b,width,tint) {
    const length = this.dir.subVectors(b,a).length();
    if (length < 1e-6) return;
    this.pose.quaternion.setFromUnitVectors(Y,this.dir.divideScalar(length));
    this.pose.position.addVectors(a,b).multiplyScalar(.5);
    this.pose.scale.set(width,length,width);
    this._add(tint);
  }

  update(world,render,floor) {
    if (!this.mesh || this.version !== world.structureVersion) this._build(world);
    this.mesh.count = 0;
    const pos = id => world.getComponent(id,PositionComponent).pos;
    for (const [id,corner] of this.supports) {
      const p = pos(id), c = pos(corner), wheel = render.circleMeshes.get(id);
      this.a.copy(p);
      if (wheel?.geometry === render.workshop.wheel) {
        this.dir.copy(Y).applyQuaternion(wheel.quaternion);
        this.b.subVectors(c,p);
        this.a.addScaledVector(this.dir, (this.dir.dot(this.b)<0 ? -1 : 1) * (wheel.scale.y*.7+.0025));
        this._bar(p,this.a,.002,0xb5b6b2);
      } else {
        this.a.lerp(c, Math.min(1,.0035/Math.max(.00001,this.a.distanceTo(c))));
      }
      this._bar(this.a,c,wheel ? .0038 : .002,0x354352);
    }
    for (const [id,spool] of this.stations) {
      const p = pos(id), h = p.z-floor;
      // Leave high returns unobstructed. A floor stand would cross the work.
      if (h < .015 || h > .6) continue;
      const r = world.getComponent(id,RadiusComponent)?.radius || .01;
      const width = spool ? Math.max(.048,1.8*r) : .014;
      const z = p.z - (spool ? r*1.22 : .006);
      if (z > floor) this._box(p.x,p.y,(z+floor)/2,width,width,z-floor,0x2a3339);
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

  dispose() {
    this.mesh?.dispose();
    this.material.dispose();
  }
}
