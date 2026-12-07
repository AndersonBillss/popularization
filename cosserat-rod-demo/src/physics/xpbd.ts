// XPBD Cosserat ロッドソルバ
// Kugelstadt & Schömer 2016 風: 距離制約 + 四元数ベース曲げねじり制約
// 各イテレーションで Gauss-Seidel に制約を投影。剛性が高いほど多くの反復が必要。

import { RodState, StepStats } from './types'

// ラグランジュ乗数を保持するための内部キャッシュ
const _multCache = new WeakMap<RodState, {
  lambdaStretch: Float64Array  // 1 per segment
  lambdaBend: Float64Array     // 3 per bend
}>()

function getMults(rod: RodState) {
  let m = _multCache.get(rod)
  if (!m) {
    m = {
      lambdaStretch: new Float64Array(rod.numSegs),
      lambdaBend: new Float64Array(rod.numBends * 3),
    }
    _multCache.set(rod, m)
  }
  return m
}

export function stepXPBD(
  rod: RodState,
  dt: number,
  iterations: number,
  damping: number = 1.0,
): StepStats {
  const t0 = performance.now()
  const N = rod.numVerts
  const M = rod.numSegs
  const B = rod.numBends

  // コンプライアンス（剛性の逆数）。dt²で割って α̃ にする。
  const alphaStretch = (1 / Math.max(rod.k_ss, 1e-12)) / (dt * dt)
  const alphaBend = (1 / Math.max(rod.k_bt, 1e-12)) / (dt * dt)

  const xPrev = new Float32Array(N * 3)
  for (let i = 0; i < N; i++) {
    xPrev[i * 3] = rod.positions[i * 3]
    xPrev[i * 3 + 1] = rod.positions[i * 3 + 1]
    xPrev[i * 3 + 2] = rod.positions[i * 3 + 2]
    if (rod.fixed[i]) continue
    rod.positions[i * 3] += rod.velocities[i * 3] * dt + rod.gravity[0] * dt * dt
    rod.positions[i * 3 + 1] += rod.velocities[i * 3 + 1] * dt + rod.gravity[1] * dt * dt
    rod.positions[i * 3 + 2] += rod.velocities[i * 3 + 2] * dt + rod.gravity[2] * dt * dt
  }

  // 角速度から向きを予測（小角近似: q_pred = q + 0.5 * ω*q * dt）
  // ωは (ωx, ωy, ωz) のグローバル系
  const qPrev = new Float32Array(M * 4)
  for (let s = 0; s < M; s++) {
    qPrev[s * 4] = rod.orientations[s * 4]
    qPrev[s * 4 + 1] = rod.orientations[s * 4 + 1]
    qPrev[s * 4 + 2] = rod.orientations[s * 4 + 2]
    qPrev[s * 4 + 3] = rod.orientations[s * 4 + 3]
    const wx = rod.angularVel[s * 3]
    const wy = rod.angularVel[s * 3 + 1]
    const wz = rod.angularVel[s * 3 + 2]
    const qx = rod.orientations[s * 4]
    const qy = rod.orientations[s * 4 + 1]
    const qz = rod.orientations[s * 4 + 2]
    const qw = rod.orientations[s * 4 + 3]
    // dq = 0.5 * (ω as pure quat) * q * dt
    // (wx,wy,wz,0) * (qx,qy,qz,qw)
    const dx = (wx * qw + wy * qz - wz * qy) * 0.5 * dt
    const dy = (-wx * qz + wy * qw + wz * qx) * 0.5 * dt
    const dz = (wx * qy - wy * qx + wz * qw) * 0.5 * dt
    const dw = (-wx * qx - wy * qy - wz * qz) * 0.5 * dt
    let nx = qx + dx, ny = qy + dy, nz = qz + dz, nw = qw + dw
    const n = Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw)
    if (n > 1e-12) { nx /= n; ny /= n; nz /= n; nw /= n }
    rod.orientations[s * 4] = nx
    rod.orientations[s * 4 + 1] = ny
    rod.orientations[s * 4 + 2] = nz
    rod.orientations[s * 4 + 3] = nw
  }

  // ラグランジュ乗数リセット
  const mults = getMults(rod)
  mults.lambdaStretch.fill(0)
  mults.lambdaBend.fill(0)

  for (let it = 0; it < iterations; it++) {
    // ---- 距離制約: |x_b - x_a| = l_rest ----
    for (let s = 0; s < M; s++) {
      const a = rod.segments[s * 2]
      const b = rod.segments[s * 2 + 1]
      const wa = rod.fixed[a] ? 0 : 1 / rod.masses[a]
      const wb = rod.fixed[b] ? 0 : 1 / rod.masses[b]
      if (wa === 0 && wb === 0) continue
      const dx = rod.positions[b * 3] - rod.positions[a * 3]
      const dy = rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1]
      const dz = rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2]
      const len = Math.sqrt(dx * dx + dy * dy + dz * dz)
      if (len < 1e-12) continue
      const C = len - rod.restLengths[s]
      const denom = wa + wb + alphaStretch
      const dLambda = -(C + alphaStretch * mults.lambdaStretch[s]) / denom
      mults.lambdaStretch[s] += dLambda
      const nx = dx / len, ny = dy / len, nz = dz / len
      if (wa > 0) {
        rod.positions[a * 3] -= wa * nx * dLambda
        rod.positions[a * 3 + 1] -= wa * ny * dLambda
        rod.positions[a * 3 + 2] -= wa * nz * dLambda
      }
      if (wb > 0) {
        rod.positions[b * 3] += wb * nx * dLambda
        rod.positions[b * 3 + 1] += wb * ny * dLambda
        rod.positions[b * 3 + 2] += wb * nz * dLambda
      }
    }

    // ---- 曲げねじり制約: C = (conj(q_a)*q_b).imag - φ*q0.imag ----
    for (let bi = 0; bi < B; bi++) {
      const sA = rod.bendingPairs[bi * 2]
      const sB = rod.bendingPairs[bi * 2 + 1]
      // 固定セグメントは無限慣性（向き更新を受けない）
      const wA = (rod.fixedSegments && rod.fixedSegments[sA]) ? 0 : 1 / rod.inertia[sA]
      const wB = (rod.fixedSegments && rod.fixedSegments[sB]) ? 0 : 1 / rod.inertia[sB]
      if (wA === 0 && wB === 0) continue

      const ax = rod.orientations[sA * 4]
      const ay = rod.orientations[sA * 4 + 1]
      const az = rod.orientations[sA * 4 + 2]
      const aw = rod.orientations[sA * 4 + 3]
      const bx = rod.orientations[sB * 4]
      const by = rod.orientations[sB * 4 + 1]
      const bz = rod.orientations[sB * 4 + 2]
      const bw = rod.orientations[sB * 4 + 3]

      // r = conj(q_a) * q_b
      const rx = aw * bx - ax * bw - ay * bz + az * by
      const ry = aw * by + ax * bz - ay * bw - az * bx
      const rz = aw * bz - ax * by + ay * bx - az * bw
      const rw = aw * bw + ax * bx + ay * by + az * bz

      const q0x = rod.restBends[bi * 4]
      const q0y = rod.restBends[bi * 4 + 1]
      const q0z = rod.restBends[bi * 4 + 2]
      const q0w = rod.restBends[bi * 4 + 3]

      // φ
      const dxs = rx - q0x, dys = ry - q0y, dzs = rz - q0z, dws = rw - q0w
      const axs = rx + q0x, ays = ry + q0y, azs = rz + q0z, aws = rw + q0w
      const minus = dxs * dxs + dys * dys + dzs * dzs + dws * dws
      const plus = axs * axs + ays * ays + azs * azs + aws * aws
      const phi = (minus <= plus) ? 1 : -1

      // 3 つの虚成分制約 C_x, C_y, C_z
      const C: [number, number, number] = [rx - phi * q0x, ry - phi * q0y, rz - phi * q0z]

      // ∂r/∂q_a, ∂r/∂q_b の各成分の Jacobian（4 要素ベクトル）
      // x: ∂r.x/∂q_a = (-bw, -bz, +by, +bx), ∂r.x/∂q_b = (+aw, +az, -ay, -ax)
      // y: ∂r.y/∂q_a = (+bz, -bw, -bx, +by), ∂r.y/∂q_b = (-az, +aw, +ax, -ay)
      // z: ∂r.z/∂q_a = (-by, +bx, -bw, +bz), ∂r.z/∂q_b = (+ay, -ax, +aw, -az)
      const grad_a: [number, number, number, number][] = [
        [-bw, -bz, by, bx],
        [bz, -bw, -bx, by],
        [-by, bx, -bw, bz],
      ]
      const grad_b: [number, number, number, number][] = [
        [aw, az, -ay, -ax],
        [-az, aw, ax, -ay],
        [ay, -ax, aw, -az],
      ]

      let dax = 0, day = 0, daz = 0, daw = 0
      let dbx = 0, dby = 0, dbz = 0, dbw = 0

      for (let k = 0; k < 3; k++) {
        const ga = grad_a[k]
        const gb = grad_b[k]
        const ga2 = ga[0] * ga[0] + ga[1] * ga[1] + ga[2] * ga[2] + ga[3] * ga[3]
        const gb2 = gb[0] * gb[0] + gb[1] * gb[1] + gb[2] * gb[2] + gb[3] * gb[3]
        const denom = wA * ga2 + wB * gb2 + alphaBend
        const lamIdx = bi * 3 + k
        const dLambda = -(C[k] + alphaBend * mults.lambdaBend[lamIdx]) / denom
        mults.lambdaBend[lamIdx] += dLambda
        dax += wA * ga[0] * dLambda
        day += wA * ga[1] * dLambda
        daz += wA * ga[2] * dLambda
        daw += wA * ga[3] * dLambda
        dbx += wB * gb[0] * dLambda
        dby += wB * gb[1] * dLambda
        dbz += wB * gb[2] * dLambda
        dbw += wB * gb[3] * dLambda
      }

      // 適用 + 正規化
      let nax = ax + dax, nay = ay + day, naz = az + daz, naw = aw + daw
      let nbx = bx + dbx, nby = by + dby, nbz = bz + dbz, nbw = bw + dbw
      let nA = Math.sqrt(nax * nax + nay * nay + naz * naz + naw * naw)
      let nB = Math.sqrt(nbx * nbx + nby * nby + nbz * nbz + nbw * nbw)
      if (nA > 1e-12) {
        rod.orientations[sA * 4] = nax / nA
        rod.orientations[sA * 4 + 1] = nay / nA
        rod.orientations[sA * 4 + 2] = naz / nA
        rod.orientations[sA * 4 + 3] = naw / nA
      }
      if (nB > 1e-12) {
        rod.orientations[sB * 4] = nbx / nB
        rod.orientations[sB * 4 + 1] = nby / nB
        rod.orientations[sB * 4 + 2] = nbz / nB
        rod.orientations[sB * 4 + 3] = nbw / nB
      }
    }
  }

  // 速度更新
  for (let i = 0; i < N; i++) {
    if (rod.fixed[i]) {
      rod.velocities[i * 3] = 0
      rod.velocities[i * 3 + 1] = 0
      rod.velocities[i * 3 + 2] = 0
      continue
    }
    rod.velocities[i * 3] = (rod.positions[i * 3] - xPrev[i * 3]) / dt * damping
    rod.velocities[i * 3 + 1] = (rod.positions[i * 3 + 1] - xPrev[i * 3 + 1]) / dt * damping
    rod.velocities[i * 3 + 2] = (rod.positions[i * 3 + 2] - xPrev[i * 3 + 2]) / dt * damping
  }
  // 角速度更新: ω_new such that q_new = q_old + 0.5 * ω*q_old * dt
  // ⇒ 0.5*dt * ω*q_old = q_new - q_old
  // ⇒ ω = 2/dt * (q_new - q_old) * conj(q_old) のベクトル部
  for (let s = 0; s < M; s++) {
    const dxq = rod.orientations[s * 4] - qPrev[s * 4]
    const dyq = rod.orientations[s * 4 + 1] - qPrev[s * 4 + 1]
    const dzq = rod.orientations[s * 4 + 2] - qPrev[s * 4 + 2]
    const dwq = rod.orientations[s * 4 + 3] - qPrev[s * 4 + 3]
    const px = -qPrev[s * 4], py = -qPrev[s * 4 + 1], pz = -qPrev[s * 4 + 2], pw = qPrev[s * 4 + 3]
    // (dq) * conj(q_old)
    const ox = dwq * px + dxq * pw + dyq * pz - dzq * py
    const oy = dwq * py - dxq * pz + dyq * pw + dzq * px
    const oz = dwq * pz + dxq * py - dyq * px + dzq * pw
    const sc = 2 / dt
    rod.angularVel[s * 3] = sc * ox
    rod.angularVel[s * 3 + 1] = sc * oy
    rod.angularVel[s * 3 + 2] = sc * oz
  }

  // メトリクス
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
