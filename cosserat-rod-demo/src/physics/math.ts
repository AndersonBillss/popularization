// 3次元ベクトル/四元数の基本演算
// Float32Array上で読み書きする関数群（オフセット指定でin-place処理）。
// 四元数表記は (x, y, z, w) で、wがスカラー成分。Three.jsと同じ規約。

export type Vec3 = { x: number; y: number; z: number }
export type Quat = { x: number; y: number; z: number; w: number }

export const v3 = (x = 0, y = 0, z = 0): Vec3 => ({ x, y, z })
export const q4 = (x = 0, y = 0, z = 0, w = 1): Quat => ({ x, y, z, w })

// ---- Vec3 ----
export function vGet(arr: Float32Array, i: number, out: Vec3): Vec3 {
  out.x = arr[i * 3]; out.y = arr[i * 3 + 1]; out.z = arr[i * 3 + 2]
  return out
}
export function vSet(arr: Float32Array, i: number, x: number, y: number, z: number) {
  arr[i * 3] = x; arr[i * 3 + 1] = y; arr[i * 3 + 2] = z
}
export function vAddTo(arr: Float32Array, i: number, x: number, y: number, z: number) {
  arr[i * 3] += x; arr[i * 3 + 1] += y; arr[i * 3 + 2] += z
}
export function vLen(x: number, y: number, z: number): number {
  return Math.sqrt(x * x + y * y + z * z)
}

// ---- Quat ----
export function qGet(arr: Float32Array, i: number, out: Quat): Quat {
  out.x = arr[i * 4]; out.y = arr[i * 4 + 1]; out.z = arr[i * 4 + 2]; out.w = arr[i * 4 + 3]
  return out
}
export function qSet(arr: Float32Array, i: number, x: number, y: number, z: number, w: number) {
  arr[i * 4] = x; arr[i * 4 + 1] = y; arr[i * 4 + 2] = z; arr[i * 4 + 3] = w
}

// q1 * q2 (Hamilton積)
export function qMul(a: Quat, b: Quat, out: Quat): Quat {
  const ax = a.x, ay = a.y, az = a.z, aw = a.w
  const bx = b.x, by = b.y, bz = b.z, bw = b.w
  out.x = aw * bx + ax * bw + ay * bz - az * by
  out.y = aw * by - ax * bz + ay * bw + az * bx
  out.z = aw * bz + ax * by - ay * bx + az * bw
  out.w = aw * bw - ax * bx - ay * by - az * bz
  return out
}

// 共役（単位四元数なら逆元）
export function qConj(a: Quat, out: Quat): Quat {
  out.x = -a.x; out.y = -a.y; out.z = -a.z; out.w = a.w
  return out
}

export function qNormSq(a: Quat): number {
  return a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w
}
export function qNorm(a: Quat): number { return Math.sqrt(qNormSq(a)) }

export function qNormalize(a: Quat): Quat {
  const n = qNorm(a)
  if (n < 1e-20) { a.x = 0; a.y = 0; a.z = 0; a.w = 1; return a }
  const inv = 1 / n
  a.x *= inv; a.y *= inv; a.z *= inv; a.w *= inv
  return a
}

// q による v=(0,0,1) の回転 = 第3列ベクトル d3
// d3 = q * (0,0,1,0) * conj(q) のベクトル部
export function qApplyE3(q: Quat, out: Vec3): Vec3 {
  // ロドリゲス展開を直接書き下す（高速）
  const x = q.x, y = q.y, z = q.z, w = q.w
  out.x = 2 * (x * z + w * y)
  out.y = 2 * (y * z - w * x)
  out.z = 1 - 2 * (x * x + y * y)
  return out
}

// 内積（実部+虚部の標準内積）
export function qDot(a: Quat, b: Quat): number {
  return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w
}

// 一時バッファ（毎回オブジェクト生成を避ける）
export const TMP_Q1: Quat = q4()
export const TMP_Q2: Quat = q4()
export const TMP_Q3: Quat = q4()
export const TMP_Q4: Quat = q4()
export const TMP_V1: Vec3 = v3()
export const TMP_V2: Vec3 = v3()
export const TMP_V3: Vec3 = v3()
