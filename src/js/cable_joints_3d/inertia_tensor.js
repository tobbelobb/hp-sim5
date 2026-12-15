import Vector3 from './vector3.js';

const EPSILON = 1e-12;
const DEFAULT_AXIS = new Vector3(0.0, 0.0, 1.0);

const finiteNumber = (v, fallback = 0.0) => (Number.isFinite(Number(v)) ? Number(v) : fallback);
const zeroMatrix3 = () => [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]];
const diagonalMatrix3 = (x, y = x, z = x) => [[x, 0.0, 0.0], [0.0, y, 0.0], [0.0, 0.0, z]];

export function cloneMatrix3(matrix) {
  return [0, 1, 2].map((r) => [0, 1, 2].map((c) => finiteNumber(matrix?.[r]?.[c])));
}

export function normalizeInertiaTensor(value) {
  if (typeof value === 'number') {
    return diagonalMatrix3(Number.isFinite(value) && value > 0.0 ? value : 0.0);
  }
  const t = value?.inertiaTensor ?? value?.tensor ?? value;
  if (Array.isArray(t)) {
    if (t.length >= 3 && Array.isArray(t[0]) && Array.isArray(t[1]) && Array.isArray(t[2])) {
      return cloneMatrix3(t);
    }
    if (t.length >= 9) {
      return [0, 1, 2].map((r) => [0, 1, 2].map((c) => finiteNumber(t[r * 3 + c])));
    }
  }
  return zeroMatrix3();
}

function symmetricInverse(matrix, scale) {
  // Jacobi eigendecomposition of a scaled symmetric tensor to preserve supported PSD directions.
  const m = matrix.map((row) => row.map((v) => v / scale));
  const vectors = diagonalMatrix3(1.0);
  for (let sweep = 0; sweep < 32; sweep += 1) {
    let p = 0, q = 1;
    for (const [a, b] of [[0, 2], [1, 2]]) {
      if (Math.abs(m[a][b]) > Math.abs(m[p][q])) [p, q] = [a, b];
    }
    if (Math.abs(m[p][q]) <= Number.EPSILON) break;
    const tau = (m[q][q] - m[p][p]) / (2 * m[p][q]);
    const t = (tau >= 0 ? 1 : -1) / (Math.abs(tau) + Math.hypot(1, tau));
    const c = 1 / Math.hypot(1, t), s = t * c;
    const off = m[p][q];
    m[p][p] -= t * off;
    m[q][q] += t * off;
    m[p][q] = m[q][p] = 0;
    for (let k = 0; k < 3; k += 1) {
      if (k !== p && k !== q) {
        const kp = m[k][p], kq = m[k][q];
        m[k][p] = m[p][k] = c * kp - s * kq;
        m[k][q] = m[q][k] = s * kp + c * kq;
      }
      const vp = vectors[k][p], vq = vectors[k][q];
      vectors[k][p] = c * vp - s * vq;
      vectors[k][q] = s * vp + c * vq;
    }
  }
  const tol = Number.EPSILON * 3 * Math.max(...m.map((row, k) => Math.abs(row[k])));
  const result = zeroMatrix3();
  for (let k = 0; k < 3; k += 1) {
    const inv = m[k][k] > tol ? 1 / (m[k][k] * scale) : 0;
    for (let r = 0; r < 3; r += 1) {
      for (let c = 0; c < 3; c += 1) result[r][c] += vectors[r][k] * inv * vectors[c][k];
    }
  }
  return result;
}

export function invertMatrix3(matrix) {
  const tensor = cloneMatrix3(matrix);
  const scale = Math.max(...tensor.flat().map(Math.abs));
  if (!(scale > 0)) return zeroMatrix3();
  const symmetric = [[0, 1], [0, 2], [1, 2]].every(([a, b]) => (
    Math.abs(tensor[a][b] - tensor[b][a]) <= 1e-12 * Math.max(Math.abs(tensor[a][b]), Math.abs(tensor[b][a]))
  ));
  if (symmetric) return symmetricInverse(tensor, scale);

  const [[a, b, c], [d, e, f], [g, h, i]] = tensor.map((row) => row.map((v) => v / scale));
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (!Number.isFinite(det) || det === 0) return zeroMatrix3();
  const inv = 1.0 / (det * scale);
  return [
    [(e * i - f * h) * inv, (c * h - b * i) * inv, (b * f - c * e) * inv],
    [(f * g - d * i) * inv, (a * i - c * g) * inv, (c * d - a * f) * inv],
    [(d * h - e * g) * inv, (b * g - a * h) * inv, (a * e - b * d) * inv],
  ];
}

function multiplyMatrix3Vector(matrix, v) {
  const m = matrix || zeroMatrix3();
  return new Vector3(
    finiteNumber(m[0]?.[0]) * v.x + finiteNumber(m[0]?.[1]) * v.y + finiteNumber(m[0]?.[2]) * v.z,
    finiteNumber(m[1]?.[0]) * v.x + finiteNumber(m[1]?.[1]) * v.y + finiteNumber(m[1]?.[2]) * v.z,
    finiteNumber(m[2]?.[0]) * v.x + finiteNumber(m[2]?.[1]) * v.y + finiteNumber(m[2]?.[2]) * v.z,
  );
}

export function addMatrix3(a, b) {
  return [0, 1, 2].map((r) => [0, 1, 2].map((c) => finiteNumber(a?.[r]?.[c]) + finiteNumber(b?.[r]?.[c])));
}

function multiplyMatrix3(a, b) {
  return [0, 1, 2].map((r) => [0, 1, 2].map((c) => (
    finiteNumber(a?.[r]?.[0]) * finiteNumber(b?.[0]?.[c])
    + finiteNumber(a?.[r]?.[1]) * finiteNumber(b?.[1]?.[c])
    + finiteNumber(a?.[r]?.[2]) * finiteNumber(b?.[2]?.[c])
  )));
}

function transposeMatrix3(m) {
  return [0, 1, 2].map((r) => [0, 1, 2].map((c) => finiteNumber(m?.[c]?.[r])));
}

export function rotationMatrixFromQuaternion(quaternion) {
  const q = quaternion?.clone?.();
  if (!q) return diagonalMatrix3(1.0);
  q.normalize();
  const { x, y, z, w } = q;
  const x2 = x + x, y2 = y + y, z2 = z + z;
  const xx = x * x2, xy = x * y2, xz = x * z2;
  const yy = y * y2, yz = y * z2, zz = z * z2;
  const wx = w * x2, wy = w * y2, wz = w * z2;
  return [
    [1.0 - yy - zz, xy - wz, xz + wy],
    [xy + wz, 1.0 - xx - zz, yz - wx],
    [xz - wy, yz + wx, 1.0 - xx - yy],
  ];
}

export function transformInertiaTensorToWorld(tensor, orientation) {
  const r = rotationMatrixFromQuaternion(orientation);
  return multiplyMatrix3(multiplyMatrix3(r, tensor), transposeMatrix3(r));
}

export function parallelAxisTensor(mass, offset) {
  if (!(Number.isFinite(mass) && mass > 0.0) || !offset) return zeroMatrix3();
  const x = finiteNumber(offset.x), y = finiteNumber(offset.y), z = finiteNumber(offset.z);
  const rr = x * x + y * y + z * z;
  return [
    [mass * (rr - x * x), -mass * x * y, -mass * x * z],
    [-mass * y * x, mass * (rr - y * y), -mass * y * z],
    [-mass * z * x, -mass * z * y, mass * (rr - z * z)],
  ];
}

export function effectiveInertiaAboutLocalAxis(momentOfInertia, axisLocal = DEFAULT_AXIS) {
  if (!momentOfInertia) return 0.0;
  const axis = axisLocal?.clone?.() ?? DEFAULT_AXIS.clone();
  if (axis.lengthSq() <= EPSILON) axis.set(DEFAULT_AXIS);
  else axis.normalize();
  const tensor = momentOfInertia.inertiaTensor ?? momentOfInertia.tensor ?? zeroMatrix3();
  const inertia = axis.dot(multiplyMatrix3Vector(tensor, axis));
  return Number.isFinite(inertia) && inertia > EPSILON ? inertia : 0.0;
}

export function applyWorldInverseInertia(momentOfInertia, orientation, vectorWorld) {
  if (!momentOfInertia || !vectorWorld) return new Vector3();
  const invTensor = momentOfInertia.invInertiaTensor
    ?? momentOfInertia.inverseInertiaTensor
    ?? diagonalMatrix3(momentOfInertia.invInertia ?? 0.0);
  const localVec = orientation?.clone
    ? orientation.clone().conjugate().normalize().transformVector(vectorWorld)
    : vectorWorld.clone();
  const localResult = multiplyMatrix3Vector(invTensor, localVec);
  return orientation?.clone
    ? orientation.clone().normalize().transformVector(localResult)
    : localResult;
}

export class MomentOfInertiaComponent {
  constructor(inertia = 1.0, options = {}) {
    this.inertiaTensor = normalizeInertiaTensor(inertia);
    this.tensor = this.inertiaTensor;
    this.invInertiaTensor = invertMatrix3(this.inertiaTensor);
    this.inverseInertiaTensor = this.invInertiaTensor;
    this.inertia = effectiveInertiaAboutLocalAxis(this, options?.axisLocal ?? options?.axis ?? DEFAULT_AXIS);
    this.invInertia = this.inertia > EPSILON ? 1.0 / this.inertia : 0.0;
  }
}
