// Discrete Elastic Rods（簡略版）ソルバ
// 完全な Bergou et al. 2008 のBishopフレーム+ねじり+曲率ベクトルではなく、
// 比較対象として「明示力 + 半陰的Euler サブステップ」で実装：
//   - 軸方向: Hookeanストレッチばね
//   - 曲げ:   Selle (2008) 仮想三角形ばね（隣接3頂点の中点偏差）
//   - 時間: dt を iterations 個のサブステップに分割（多いほど安定だが遅い）
// 「DER ライク」な大域ソルバ感を 明示Euler×サブステップで近似。
// ねじりは省略（位置ベース近似のため）。

import { RodState, StepStats } from './types'

interface DERCache {
  triplets: Int32Array  // 3 * numBends: (a, b, c) where b = shared
  restOffset: Float32Array  // 3 * numBends: rest pose offset = x_b - (x_a+x_c)/2
}

const _cache = new WeakMap<RodState, DERCache>()

function buildCache(rod: RodState): DERCache {
  const cached = _cache.get(rod)
  if (cached) return cached
  const triplets = new Int32Array(rod.numBends * 3)
  const restOffset = new Float32Array(rod.numBends * 3)
  for (let i = 0; i < rod.numBends; i++) {
    const segA = rod.bendingPairs[i * 2]
    const segB = rod.bendingPairs[i * 2 + 1]
    const va0 = rod.segments[segA * 2], va1 = rod.segments[segA * 2 + 1]
    const vb0 = rod.segments[segB * 2], vb1 = rod.segments[segB * 2 + 1]
    let a = -1, b = -1, c = -1
    if (va0 === vb0) { a = va1; b = va0; c = vb1 }
    else if (va0 === vb1) { a = va1; b = va0; c = vb0 }
    else if (va1 === vb0) { a = va0; b = va1; c = vb1 }
    else if (va1 === vb1) { a = va0; b = va1; c = vb0 }
    triplets[i * 3] = a; triplets[i * 3 + 1] = b; triplets[i * 3 + 2] = c
    const ox = rod.positions[b * 3] - (rod.positions[a * 3] + rod.positions[c * 3]) * 0.5
    const oy = rod.positions[b * 3 + 1] - (rod.positions[a * 3 + 1] + rod.positions[c * 3 + 1]) * 0.5
    const oz = rod.positions[b * 3 + 2] - (rod.positions[a * 3 + 2] + rod.positions[c * 3 + 2]) * 0.5
    restOffset[i * 3] = ox; restOffset[i * 3 + 1] = oy; restOffset[i * 3 + 2] = oz
  }
  const data = { triplets, restOffset }
  _cache.set(rod, data)
  return data
}

export function stepDER(
  rod: RodState,
  dt: number,
  iterations: number,
  damping: number = 0.999,
): StepStats {
  const cache = buildCache(rod)
  const t0 = performance.now()
  const N = rod.numVerts
  const M = rod.numSegs
  const B = rod.numBends

  // サブステップ
  const dtSub = dt / Math.max(1, iterations)

  // 力の蓄積バッファ
  const force = new Float32Array(N * 3)

  for (let it = 0; it < iterations; it++) {
    force.fill(0)
    // 重力
    for (let i = 0; i < N; i++) {
      const m = rod.masses[i]
      force[i * 3] += rod.gravity[0] * m
      force[i * 3 + 1] += rod.gravity[1] * m
      force[i * 3 + 2] += rod.gravity[2] * m
    }
    // ストレッチばね
    for (let s = 0; s < M; s++) {
      const a = rod.segments[s * 2]
      const b = rod.segments[s * 2 + 1]
      const dx = rod.positions[b * 3] - rod.positions[a * 3]
      const dy = rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1]
      const dz = rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2]
      const len = Math.sqrt(dx * dx + dy * dy + dz * dz)
      if (len < 1e-12) continue
      const ext = len - rod.restLengths[s]
      const k = rod.k_ss
      const fx = k * ext * dx / len
      const fy = k * ext * dy / len
      const fz = k * ext * dz / len
      force[a * 3] += fx; force[a * 3 + 1] += fy; force[a * 3 + 2] += fz
      force[b * 3] -= fx; force[b * 3 + 1] -= fy; force[b * 3 + 2] -= fz
    }
    // 曲げ仮想三角形ばね（Selle）
    for (let i = 0; i < B; i++) {
      const a = cache.triplets[i * 3]
      const b = cache.triplets[i * 3 + 1]
      const c = cache.triplets[i * 3 + 2]
      // expected_b = (x_a + x_c)/2 + restOffset
      const ex = (rod.positions[a * 3] + rod.positions[c * 3]) * 0.5 + cache.restOffset[i * 3]
      const ey = (rod.positions[a * 3 + 1] + rod.positions[c * 3 + 1]) * 0.5 + cache.restOffset[i * 3 + 1]
      const ez = (rod.positions[a * 3 + 2] + rod.positions[c * 3 + 2]) * 0.5 + cache.restOffset[i * 3 + 2]
      const dx = ex - rod.positions[b * 3]
      const dy = ey - rod.positions[b * 3 + 1]
      const dz = ez - rod.positions[b * 3 + 2]
      const k = rod.k_bt
      // Newton 第3法則を保つように 1/2 ずつ a, c に逆向き
      force[b * 3] += k * dx
      force[b * 3 + 1] += k * dy
      force[b * 3 + 2] += k * dz
      force[a * 3] -= 0.5 * k * dx
      force[a * 3 + 1] -= 0.5 * k * dy
      force[a * 3 + 2] -= 0.5 * k * dz
      force[c * 3] -= 0.5 * k * dx
      force[c * 3 + 1] -= 0.5 * k * dy
      force[c * 3 + 2] -= 0.5 * k * dz
    }
    // 半陰的Euler積分: v += f/m*dtSub, x += v*dtSub
    for (let i = 0; i < N; i++) {
      if (rod.fixed[i]) {
        rod.velocities[i * 3] = 0
        rod.velocities[i * 3 + 1] = 0
        rod.velocities[i * 3 + 2] = 0
        continue
      }
      const m = rod.masses[i]
      rod.velocities[i * 3] += force[i * 3] / m * dtSub
      rod.velocities[i * 3 + 1] += force[i * 3 + 1] / m * dtSub
      rod.velocities[i * 3 + 2] += force[i * 3 + 2] / m * dtSub
      rod.velocities[i * 3] *= damping
      rod.velocities[i * 3 + 1] *= damping
      rod.velocities[i * 3 + 2] *= damping
      rod.positions[i * 3] += rod.velocities[i * 3] * dtSub
      rod.positions[i * 3 + 1] += rod.velocities[i * 3 + 1] * dtSub
      rod.positions[i * 3 + 2] += rod.velocities[i * 3 + 2] * dtSub
    }
  }

  // 向きをセグメント方向にスナップ（位置ベースのため）
  for (let s = 0; s < M; s++) {
    const a = rod.segments[s * 2]
    const b = rod.segments[s * 2 + 1]
    const dx = rod.positions[b * 3] - rod.positions[a * 3]
    const dy = rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1]
    const dz = rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2]
    const l = Math.hypot(dx, dy, dz)
    if (l < 1e-12) continue
    const ux = dx / l, uy = dy / l, uz = dz / l
    const dot = uz
    let qx = 0, qy = 0, qz = 0, qw = 1
    if (dot > 0.99999) {
      qw = 1
    } else if (dot < -0.99999) {
      qx = 1; qw = 0
    } else {
      const ax = -uy, ay = ux, az = 0
      const al = Math.hypot(ax, ay, az)
      const angle = Math.acos(dot)
      const sn = Math.sin(angle / 2)
      qx = (ax / al) * sn
      qy = (ay / al) * sn
      qz = (az / al) * sn
      qw = Math.cos(angle / 2)
    }
    rod.orientations[s * 4] = qx
    rod.orientations[s * 4 + 1] = qy
    rod.orientations[s * 4 + 2] = qz
    rod.orientations[s * 4 + 3] = qw
  }

  let sumErr = 0
  for (let s = 0; s < M; s++) {
    const qx = rod.orientations[s * 4]
    const qy = rod.orientations[s * 4 + 1]
    const qz = rod.orientations[s * 4 + 2]
    const qw = rod.orientations[s * 4 + 3]
    const n = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    sumErr += (n - 1) * (n - 1)
  }
  const rms = Math.sqrt(sumErr / M)
  const t1 = performance.now()
  return { solveMs: t1 - t0, unitConstraintErr: rms, iterations }
}
