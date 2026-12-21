import * as THREE from 'three';
import { RigidBodyMemberComponent, RenderableComponent, SceneEntityInfoComponent } from './ecs.js';

const sheet = 0x7f909c, edge = 0xb4bdc3, steel = 0xe2e4e6, socket = 0x1d232b;
const Z = new THREE.Vector3(0, 0, 1);

// The stamping and fasteners are part of the frame. Bake their vertices
// once in carrier coordinates so spinning a bearing cannot move its holder.
export function bearingHolders(world, members) {
  const tags = id => world.getComponent(id, SceneEntityInfoComponent)?.tags ?? [];
  const member = id => world.getComponent(id, RigidBodyMemberComponent);
  const local = id => new THREE.Vector3().copy(member(id).localPosition);
  const corners = members.filter(id => tags(id).includes('Attachment')).map(local);
  if (!corners.length) return null;
  const wheels = members.filter(id => tags(id).includes('Wheel')).map(id => ({
    center: local(id), axis: Z.clone().applyQuaternion(member(id).localOrientation).normalize(),
    half: (world.getComponent(id, RenderableComponent)?.height || .004) / 2,
  }));
  if (!wheels.length) return null;

  const positions = [], normals = [], colors = [], indices = [];
  function add(geometry, tint, transform) {
    geometry.applyMatrix4(transform);
    const color = new THREE.Color(tint);
    const first = positions.length / 3;
    const { position, normal } = geometry.attributes;
    for (let i = 0; i < position.count; i++) {
      positions.push(position.getX(i), position.getY(i), position.getZ(i));
      normals.push(normal.getX(i), normal.getY(i), normal.getZ(i));
      colors.push(color.r, color.g, color.b);
    }
    const index = geometry.index;
    for (let i = 0; i < (index?.count ?? position.count); i++) {
      indices.push(first + (index ? index.getX(i) : i));
    }
    geometry.dispose();
  }

  function fastener(frame, side, face) {
    const basis = frame.clone().multiply(new THREE.Matrix4().makeRotationX(side < 0 ? Math.PI : 0));
    const disk = (r, h, start, tint, n = 20) => {
      const g = new THREE.CylinderGeometry(r, r, h, n).rotateX(Math.PI/2);
      add(g.translate(0, 0, start + h/2), tint, basis);
    };
    disk(.00315, .00042, face, edge);
    if (side > 0) {
      // M3 socket cap with chamfer and a recessed hexagonal drive.
      const shape = new THREE.Shape();
      shape.absarc(0, 0, .00264, 0, Math.PI*2);
      const hex = new THREE.Path();
      for (let i = 0; i < 6; ++i) {
        const a = i * Math.PI/3;
        hex[i ? 'lineTo' : 'moveTo'](.0014*Math.cos(a), .0014*Math.sin(a));
      }
      hex.closePath();
      shape.holes.push(hex);
      const cap = new THREE.ExtrudeGeometry(shape, {
        depth: .00245, bevelThickness: .00014, bevelSize: .00011, bevelSegments: 2, curveSegments: 12,
      });
      add(cap.translate(0, 0, face + .00055), steel, basis);
      disk(.00148, .00018, face + .0013, socket, 6);
    } else {
      disk(.00305, .0022, face + .00042, steel, 6);
      disk(.00148, .00055, face + .00262, edge);
    }
  }

  // A pair of rounded cheeks folds around the bearing and turns back
  // toward the corner. Keep the two faces outside the rotating rim.
  for (const { center, axis, half } of wheels) {
    const corner = corners.reduce((a,b) => center.distanceToSquared(a) < center.distanceToSquared(b) ? a : b);
    const toCorner = corner.clone().sub(center);
    if (toCorner.length() > .12) continue;
    const radial = toCorner.clone().projectOnPlane(axis);
    const reach = radial.length();
    // Adjacent coaxial lift sheaves share a through bolt. Only fit
    // hardware on the exposed faces.
    if (reach < .001) radial.copy(center).negate().projectOnPlane(axis);
    if (radial.lengthSq() < 1e-12) radial.copy(Math.abs(axis.z) < .9 ? Z : new THREE.Vector3(1,0,0)).projectOnPlane(axis);
    radial.normalize();
    const frame = new THREE.Matrix4().makeBasis(radial, new THREE.Vector3().crossVectors(axis, radial), axis).setPosition(center);
    for (const side of [-1, 1]) {
      const inside = wheels.some(other => {
        if (other.center === center) return false;
        const delta = other.center.clone().sub(center);
        const d = side * delta.dot(axis);
        return d > 0 && d < half + other.half + .005 && delta.projectOnPlane(axis).length() < .001;
      });
      if (inside) continue;
      const outside = half + .0022;
      const run = reach > .012 ? reach : .012;
      const fold = Math.max(.009, run - .006);
      const profile = new THREE.Shape();
      const f = side * outside;
      const end = reach > .012 ? toCorner.dot(axis) + side*.001 : f;
      profile.moveTo(-.0038, f);
      profile.lineTo(fold, f);
      profile.quadraticCurveTo(fold + .0015, f, run, end);
      profile.lineTo(run, end - side*.00115);
      profile.quadraticCurveTo(fold + .0015, f - side*.00115, fold, f - side*.00115);
      profile.lineTo(-.0038, f - side*.00115);
      profile.closePath();
      const cheek = new THREE.ExtrudeGeometry(profile, {
        depth: .0075, bevelThickness: .00017, bevelSize: .00012, bevelSegments: 2, curveSegments: 4,
      }).translate(0,0,-.00375).rotateX(Math.PI/2);
      add(cheek, sheet, frame);
      const boss = new THREE.CylinderGeometry(.0039,.0039,.0015,24).rotateX(Math.PI/2);
      add(boss.translate(0,0,side*(outside-.00052)), edge, frame);
      fastener(frame, side, outside+.00023);
    }
  }

  // A narrow return from each ceramic ferrule to the nearest axle cheek.
  for (const id of members) {
    if (!tags(id).includes('Pinhole')) continue;
    const eye = local(id);
    const wheel = wheels.reduce((a,b) => eye.distanceToSquared(a.center) < eye.distanceToSquared(b.center) ? a : b);
    if (eye.distanceTo(wheel.center) > .055) continue;
    const { center, axis, half } = wheel;
    for (const side of [-1, 1]) {
      const start = center.clone().addScaledVector(axis, side*(half+.00155));
      const end = eye.clone().addScaledVector(axis, side*.0036);
      const dir = end.clone().sub(start);
      const len = dir.length();
      if (len < .005) continue;
      dir.normalize();
      const normal = axis.clone().projectOnPlane(dir).normalize();
      const frame = new THREE.Matrix4().makeBasis(dir, new THREE.Vector3().crossVectors(normal,dir), normal);
      frame.setPosition(start.lerp(end,.5));
      add(new THREE.BoxGeometry(len, .004, .0011), sheet, frame);
    }
  }
  if (!positions.length) return null;
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  geometry.setIndex(indices);
  return geometry;
}
