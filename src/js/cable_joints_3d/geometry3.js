import Vector3 from './vector3.js';

const EPSILON = 1e-9;

export function buildPlaneBasis(planeNormal) {
  const n = (planeNormal ?? new Vector3(0, 0, 1)).clone();
  if (n.lengthSq() <= EPSILON) {
    return { n: new Vector3(0, 0, 1), u: new Vector3(1, 0, 0), v: new Vector3(0, 1, 0) };
  }
  n.normalize();
  let ref = Math.abs(n.x) < 0.9 ? new Vector3(1, 0, 0) : new Vector3(0, 1, 0);
  let u = ref.clone().subtract(n, n.dot(ref));
  if (u.lengthSq() <= EPSILON) {
    ref = new Vector3(0, 0, 1);
    u = ref.clone().subtract(n, n.dot(ref));
  }
  u.normalize();
  return { n, u, v: n.cross(u) };
}

function project2D(point, origin, basis) {
  const dx = point.x - origin.x;
  const dy = point.y - origin.y;
  const dz = point.z - origin.z;
  return {
    x: dx * basis.u.x + dy * basis.u.y + dz * basis.u.z,
    y: dx * basis.v.x + dy * basis.v.y + dz * basis.v.z,
  };
}

function lift2D(x, y, origin, basis) {
  return origin.clone().add(basis.u, x).add(basis.v, y);
}

export function closestPointOnSegment(p, a, b) {
  const ab = new Vector3().subtractVectors(b, a);
  const ap = new Vector3().subtractVectors(p, a);
  const t = ap.dot(ab);
  if (t <= 0.0) return a.clone();
  const denom = ab.dot(ab);
  if (t >= denom) return b.clone();
  return a.clone().add(ab, t / denom);
}

export function lineSegmentSphereIntersection(p1, p2, center, radius, isAPierceAnIntersection = false) {
  if (p1.distanceTo(center) <= radius || p2.distanceTo(center) <= radius) {
    return isAPierceAnIntersection;
  }
  const d = new Vector3().subtractVectors(p2, p1);
  const lc = new Vector3().subtractVectors(center, p1);
  const dLenSq = d.lengthSq();
  const t = dLenSq > EPSILON ? lc.dot(d) / dLenSq : lc.dot(d);
  if (t < 0.0 || t > 1.0) return false;
  return p1.clone().add(d, t).distanceTo(center) <= radius;
}

export function _tangentPointSphere(p_attach, p_sphere, r_sphere, planeNormal, cw, pointIsFirst) {
  const basis = buildPlaneBasis(planeNormal);
  const pA = project2D(p_attach, p_sphere, basis);
  const dx = -pA.x;
  const dy = -pA.y;
  const dSq = dx * dx + dy * dy;

  let tx, ty;
  if (dSq <= r_sphere * r_sphere + EPSILON) {
    const d = Math.sqrt(dSq);
    const ux = d > EPSILON ? dx / d : 1;
    const uy = d > EPSILON ? dy / d : 0;
    tx = -ux * r_sphere;
    ty = -uy * r_sphere;
  } else {
    const d = Math.sqrt(dSq);
    const alpha = Math.atan2(dy, dx);
    const phi = Math.asin(r_sphere / d);
    const angle = ((cw && pointIsFirst) || (!cw && !pointIsFirst))
      ? alpha + phi + Math.PI / 2
      : alpha - phi - Math.PI / 2;
    tx = r_sphere * Math.cos(angle);
    ty = r_sphere * Math.sin(angle);
  }
  return { a_attach: p_attach.clone(), a_sphere: lift2D(tx, ty, p_sphere, basis) };
}

export function tangentFromPointToSphere(p_attach, p_sphere, r_sphere, planeNormal, cw) {
  return _tangentPointSphere(p_attach, p_sphere, r_sphere, planeNormal, cw, true);
}

export function tangentFromSphereToPoint(p_attach, p_sphere, r_sphere, planeNormal, cw) {
  return _tangentPointSphere(p_attach, p_sphere, r_sphere, planeNormal, cw, false);
}

export function tangentFromSphereToSphere(posA, radiusA, cwA, posB, radiusB, cwB, planeNormal) {
  const basis = buildPlaneBasis(planeNormal);
  const b2 = project2D(posB, posA, basis);
  const planeOffsetB = new Vector3().subtractVectors(posB, posA).dot(basis.n);
  const d = Math.hypot(b2.x, b2.y);

  let ax, ay, bx, by;
  if (d < EPSILON) {
    ax = radiusA; ay = 0;
    bx = b2.x + radiusB; by = b2.y;
  } else {
    const isCwA = Boolean(cwA);
    const isCwB = Boolean(cwB);
    const r = isCwA === isCwB ? (radiusB - radiusA) : (radiusA + radiusB);
    const alpha = Math.atan2(b2.y, b2.x);
    const phi = Math.asin(Math.max(-1, Math.min(1, r / d)));
    let angleA, angleB;
    if (isCwA !== isCwB) {
      angleA = isCwA ? alpha + Math.PI / 2 - phi : alpha - Math.PI / 2 + phi;
      angleB = isCwA ? alpha - Math.PI / 2 - phi : alpha + Math.PI / 2 + phi;
    } else {
      angleA = isCwA ? alpha + Math.PI / 2 + phi : alpha - Math.PI / 2 - phi;
      angleB = angleA;
    }
    ax = radiusA * Math.cos(angleA);
    ay = radiusA * Math.sin(angleA);
    bx = b2.x + radiusB * Math.cos(angleB);
    by = b2.y + radiusB * Math.sin(angleB);
  }
  return {
    a_sphere: lift2D(ax, ay, posA, basis),
    b_sphere: lift2D(bx, by, posA, basis).add(basis.n, planeOffsetB),
  };
}

export function signedArcLengthOnWheel(prevPoint, currPoint, center, radius, clockwisePreference, planeNormal, force_positive = false) {
  const basis = buildPlaneBasis(planeNormal);
  const prev2 = project2D(prevPoint, center, basis);
  const curr2 = project2D(currPoint, center, basis);
  let angle = Math.atan2(curr2.y, curr2.x) - Math.atan2(prev2.y, prev2.x);
  if (angle > Math.PI) angle -= 2 * Math.PI;
  if (angle < -Math.PI) angle += 2 * Math.PI;
  if (clockwisePreference) angle *= -1;
  if (force_positive) while (angle < 0.0) angle += 2 * Math.PI;
  return radius * angle;
}

export function rightOfPlane(x, p0, p1, planeNormal) {
  const basis = buildPlaneBasis(planeNormal);
  const x2 = project2D(x, p0, basis);
  const p12 = project2D(p1, p0, basis);
  return p12.x * x2.y - p12.y * x2.x < 0.0;
}
