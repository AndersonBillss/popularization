// =====================================================================================
//  Stable Cosserat Rods (SIGGRAPH 2025) ソルバ
//  論文: Hsu, Wang, Wu, Yuksel "Stable Cosserat Rods" (SIGGRAPH 2025)
//  公式: https://github.com/jerry060599/YarnBall
//  詳細: ../../ALGORITHM.md
//
//  ----------------------------------------------------------------------------
//  本ソルバの全体像（論文 Algorithm 2）
//  ----------------------------------------------------------------------------
//   (S1) 慣性予測:        y_i = x + h·v + h²·g
//   (S2) for n=1..N:
//        (S2.1) 位置更新:  各頂点で per-vertex Newton (VBD, 対角Hessian)
//        (S2.2) 向き更新:  各セグメントで閉形式 q_new = f(v, b, λ)
//                          v: ストレッチ寄与, b: 曲げねじり寄与
//                          λ ≈ |v| + |b|     (論文 Eq. 22, 近似)
//                          q_new = normalize(v·b·e3 + λ·b)   (論文 Eq. 18)
//   (S3) 速度更新:         v = (x_new - x_old) / h
//
//  論文の核は (S2.2) で、単位四元数制約 |q|=1 を Lagrange 乗数 λ で扱い、
//  λ の閉形式近似により極めて少ない反復数で収束する。
// =====================================================================================

import { RodState, StepStats } from './types'
import {
  Quat, q4, qMul, qConj, qApplyE3,
  TMP_Q1, TMP_Q2, TMP_Q4, TMP_V1,
} from './math'

// -----------------------------------------------------------------------------
// 隣接情報のキャッシュ
// -----------------------------------------------------------------------------
// シーン構築後は不変な「セグメント↔曲げペア」「頂点↔隣接セグメント」の対応表。
// 毎フレーム再構築せずに済むよう、rod インスタンスごとに1度だけ作る。
// -----------------------------------------------------------------------------

interface BendIncidence {
  bendIdx: number       // bendingPairs / restBends 配列での位置
  otherSeg: number      // 相手セグメントのインデックス
  isFirst: boolean      // 自分がペア (sA, sB) の sA(=true) か sB(=false) か
                        // → 4.3.2 で q0 を共役するかを決定する
}

let cachedIncident: BendIncidence[][] | null = null
let cachedAdjSegs: { segIdx: number; isStart: boolean }[][] | null = null
let cachedRodId = -1
let _rodIdCounter = 0
const _rodIdMap = new WeakMap<RodState, number>()

function rodId(rod: RodState): number {
  let id = _rodIdMap.get(rod)
  if (id === undefined) { id = ++_rodIdCounter; _rodIdMap.set(rod, id) }
  return id
}

function buildIncidence(rod: RodState) {
  const id = rodId(rod)
  if (cachedRodId === id && cachedIncident && cachedAdjSegs) return
  cachedRodId = id
  cachedIncident = Array.from({ length: rod.numSegs }, () => [] as BendIncidence[])
  cachedAdjSegs = Array.from({ length: rod.numVerts }, () => [] as { segIdx: number; isStart: boolean }[])
  // 各曲げペア (sA, sB) を「sA から見ると isFirst=true」「sB から見ると isFirst=false」で双方向登録
  for (let i = 0; i < rod.numBends; i++) {
    const sA = rod.bendingPairs[i * 2]
    const sB = rod.bendingPairs[i * 2 + 1]
    cachedIncident[sA].push({ bendIdx: i, otherSeg: sB, isFirst: true })
    cachedIncident[sB].push({ bendIdx: i, otherSeg: sA, isFirst: false })
  }
  // 各頂点が「どのセグメントの始点/終点か」を登録（ストレッチ勾配の符号判定用）
  for (let s = 0; s < rod.numSegs; s++) {
    const a = rod.segments[s * 2]
    const b = rod.segments[s * 2 + 1]
    cachedAdjSegs[a].push({ segIdx: s, isStart: true })
    cachedAdjSegs[b].push({ segIdx: s, isStart: false })
  }
}

// =====================================================================================
//  メインステップ関数
// =====================================================================================

export function stepStableCosserat(
  rod: RodState,
  dt: number,
  iterations: number,
  damping: number = 1.0,
): StepStats {
  buildIncidence(rod)
  const t0 = performance.now()
  const N = rod.numVerts
  const M = rod.numSegs

  // ===========================================================================
  // (S1) 慣性予測: y_i = x_i + dt·v_i + dt²·g
  // ---------------------------------------------------------------------------
  //  「外力(重力等)だけ受けたら次フレームでどこに行くか」を予測。
  //  以後の反復は y を慣性ターゲット、x を実際の収束先として扱う。
  //  最初の x の初期値は y にしておくと反復回数が少なくて済む。
  // ===========================================================================
  const xPrev = new Float32Array(N * 3)
  const yIner = new Float32Array(N * 3)
  for (let i = 0; i < N; i++) {
    xPrev[i * 3] = rod.positions[i * 3]
    xPrev[i * 3 + 1] = rod.positions[i * 3 + 1]
    xPrev[i * 3 + 2] = rod.positions[i * 3 + 2]
    if (rod.fixed[i]) {
      yIner[i * 3] = rod.positions[i * 3]
      yIner[i * 3 + 1] = rod.positions[i * 3 + 1]
      yIner[i * 3 + 2] = rod.positions[i * 3 + 2]
      continue
    }
    yIner[i * 3]     = rod.positions[i * 3]     + rod.velocities[i * 3]     * dt + rod.gravity[0] * dt * dt
    yIner[i * 3 + 1] = rod.positions[i * 3 + 1] + rod.velocities[i * 3 + 1] * dt + rod.gravity[1] * dt * dt
    yIner[i * 3 + 2] = rod.positions[i * 3 + 2] + rod.velocities[i * 3 + 2] * dt + rod.gravity[2] * dt * dt
    rod.positions[i * 3]     = yIner[i * 3]
    rod.positions[i * 3 + 1] = yIner[i * 3 + 1]
    rod.positions[i * 3 + 2] = yIner[i * 3 + 2]
  }

  const incident = cachedIncident!
  const adjSegs = cachedAdjSegs!

  // 一時バッファ（毎ループの GC 回避のため使い回す）
  const d3: { x: number; y: number; z: number } = TMP_V1   // d3(q) = q が回転した z 軸
  const qCur: Quat = q4()
  const qOther: Quat = q4()
  const qRest: Quat = q4()
  const qConjRest: Quat = q4()
  const qSA: Quat = q4()
  const qSB: Quat = q4()
  const qSAconj: Quat = q4()
  const qRel: Quat = TMP_Q1
  const tmp1: Quat = TMP_Q2
  const e3Q: Quat = q4(0, 0, 1, 0)  // 純粋四元数 e3 = (0,0,1, w=0)

  // ===========================================================================
  // (S2) 反復: 位置更新 → 向き更新 を iterations 回
  // ===========================================================================
  for (let it = 0; it < iterations; it++) {

    // -----------------------------------------------------------------------
    // (S2.1) 位置更新 (VBD per-vertex Newton)
    // -----------------------------------------------------------------------
    //  論文 Eq. 29: 向きを準静的に解いた後では、位置のみのエネルギーは2次形式
    //  となり、各頂点の局所Hessianは対角  H_i = (m/h² + Σ k_ss/l²) I_3
    //
    //  per-vertex Newton 更新:
    //    勾配  ∇G_i = (m/h²)·(x_i - y_i)
    //                + Σ_{adj seg} sign · (k_ss/l) · C_ss
    //    ここで C_ss = (x_b - x_a)/l - d3(q_seg) はストレッチ拘束残差,
    //    sign は頂点が seg の始点なら -1, 終点なら +1
    //    更新   x_i ← x_i - H_i⁻¹ · ∇G_i
    //
    //  Gauss-Seidel: 最新の x の値を直ちに使う(配列を直接書き換える)。
    // -----------------------------------------------------------------------
    for (let i = 0; i < N; i++) {
      if (rod.fixed[i]) continue
      const m = rod.masses[i]
      const massOverDt2 = m / (dt * dt)
      let Hdiag = massOverDt2

      // 勾配の慣性成分
      let gx = massOverDt2 * (rod.positions[i * 3]     - yIner[i * 3])
      let gy = massOverDt2 * (rod.positions[i * 3 + 1] - yIner[i * 3 + 1])
      let gz = massOverDt2 * (rod.positions[i * 3 + 2] - yIner[i * 3 + 2])

      // 隣接セグメントのストレッチ寄与を加算
      const adj = adjSegs[i]
      for (let k = 0; k < adj.length; k++) {
        const sIdx = adj[k].segIdx
        const isStart = adj[k].isStart
        const a = rod.segments[sIdx * 2]
        const b = rod.segments[sIdx * 2 + 1]
        const l = rod.restLengths[sIdx]

        // d3(q_seg): 現在の向きが指す軸方向
        qCur.x = rod.orientations[sIdx * 4]
        qCur.y = rod.orientations[sIdx * 4 + 1]
        qCur.z = rod.orientations[sIdx * 4 + 2]
        qCur.w = rod.orientations[sIdx * 4 + 3]
        qApplyE3(qCur, d3)

        // C_ss = (x_b - x_a)/l - d3
        const cx = (rod.positions[b * 3]     - rod.positions[a * 3]) / l - d3.x
        const cy = (rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1]) / l - d3.y
        const cz = (rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2]) / l - d3.z
        const sign = isStart ? -1 : 1
        const k_over_l = rod.k_ss / l
        gx += sign * k_over_l * cx
        gy += sign * k_over_l * cy
        gz += sign * k_over_l * cz
        Hdiag += rod.k_ss / (l * l)   // 論文 Eq. 29
      }
      const invH = 1 / Hdiag
      rod.positions[i * 3]     -= invH * gx
      rod.positions[i * 3 + 1] -= invH * gy
      rod.positions[i * 3 + 2] -= invH * gz
    }

    // -----------------------------------------------------------------------
    // (S2.2) 向き更新 (per-segment 閉形式)
    // -----------------------------------------------------------------------
    //  これが論文の核心。各セグメントで以下を独立に解く（Gauss-Seidel）:
    //
    //   v = -2·k_ss/l · (x_b - x_a)              ← 純粋四元数 (vec, w=0)
    //                                              論文 Eq. 13/15
    //   b = Σ_{隣接ペア} k_bt · φ · q_other · q0_orient
    //                                              論文 Eq. 16/17
    //   λ ≈ |v| + |b|                            論文 Eq. 22 (近似)
    //   q_new = normalize(v·b·e3 + λ·b)         論文 Eq. 18
    //
    //  ・φ ∈ {+1,-1} は四元数の双極性 (q と -q が同じ回転を表す) のうち
    //    休止 q0 に近い側を選ぶ符号 (Eq. 4)
    //  ・q0_orient は自身がペアの先頭なら conj(q0), 末尾なら q0
    //    (詳細は 4.3.2 のコメント; 論文Eq.12 表記の誤植を公式コードと合わせて修正)
    // -----------------------------------------------------------------------
    for (let s = 0; s < M; s++) {
      // クランプ境界 (固定セグメント) は更新しない
      if (rod.fixedSegments && rod.fixedSegments[s]) continue
      const a = rod.segments[s * 2]
      const b = rod.segments[s * 2 + 1]
      const l = rod.restLengths[s]

      // ── (i) ストレッチ寄与 v = -2·k_ss/l · (x_b - x_a)
      const factor = -2 * rod.k_ss / l
      const vx = factor * (rod.positions[b * 3]     - rod.positions[a * 3])
      const vy = factor * (rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1])
      const vz = factor * (rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2])
      const vMag = Math.sqrt(vx * vx + vy * vy + vz * vz)

      // ── (ii) 曲げねじり寄与 b = Σ k_bt · φ · q_other · q0_orient
      let bx = 0, by = 0, bz = 0, bw = 0
      const inc = incident[s]
      for (let k = 0; k < inc.length; k++) {
        const bi = inc[k].bendIdx
        const sA = rod.bendingPairs[bi * 2]
        const sB = rod.bendingPairs[bi * 2 + 1]

        // φ計算用に「現在の相対回転」を作る: r = conj(q_sA) · q_sB
        qSA.x = rod.orientations[sA * 4]; qSA.y = rod.orientations[sA * 4 + 1]
        qSA.z = rod.orientations[sA * 4 + 2]; qSA.w = rod.orientations[sA * 4 + 3]
        qSB.x = rod.orientations[sB * 4]; qSB.y = rod.orientations[sB * 4 + 1]
        qSB.z = rod.orientations[sB * 4 + 2]; qSB.w = rod.orientations[sB * 4 + 3]
        qConj(qSA, qSAconj)
        qMul(qSAconj, qSB, qRel)

        qRest.x = rod.restBends[bi * 4]; qRest.y = rod.restBends[bi * 4 + 1]
        qRest.z = rod.restBends[bi * 4 + 2]; qRest.w = rod.restBends[bi * 4 + 3]

        // φ判定 (論文 Eq. 4): |r - q0|² ≤ |r + q0|² なら +1, そうでなければ -1
        // → 4D ドット dot(r, q0) の符号と等価 (公式実装と同じ動作)
        const dxs = qRel.x - qRest.x, dys = qRel.y - qRest.y, dzs = qRel.z - qRest.z, dws = qRel.w - qRest.w
        const axs = qRel.x + qRest.x, ays = qRel.y + qRest.y, azs = qRel.z + qRest.z, aws = qRel.w + qRest.w
        const minus = dxs * dxs + dys * dys + dzs * dzs + dws * dws
        const plus  = axs * axs + ays * ays + azs * azs + aws * aws
        const phi = (minus <= plus) ? 1 : -1

        // q_other の取得
        const otherIdx = inc[k].otherSeg
        qOther.x = rod.orientations[otherIdx * 4]
        qOther.y = rod.orientations[otherIdx * 4 + 1]
        qOther.z = rod.orientations[otherIdx * 4 + 2]
        qOther.w = rod.orientations[otherIdx * 4 + 3]

        // -- 4.3.2: q0_orient の選択 --
        // C = conj(q_first) · q_second - φ·q0 のグラディエントを4D計算で展開すると
        //   ∂E/∂q_first  ∝ q_first  - φ · q_second · conj(q0)
        //   ∂E/∂q_second ∝ q_second - φ · q_first  · q0           ← 共役なし
        // となる。論文 Eq. 12 / 17 では両方とも conj(q0) と書かれているが、
        // それでは隣接セグメントが異なる初期姿勢の場合（木の枝など）に
        // 休止姿勢が固定点にならない。公式実装 (cosserat.cu L237-249) も
        // 上記の通り「先頭は conj、末尾は素のまま」を使用している。
        if (inc[k].isFirst) {
          qConj(qRest, qConjRest)
          qMul(qOther, qConjRest, tmp1)   // q_other · conj(q0)
        } else {
          qMul(qOther, qRest, tmp1)        // q_other · q0
        }

        const factorB = rod.k_bt * phi
        bx += factorB * tmp1.x
        by += factorB * tmp1.y
        bz += factorB * tmp1.z
        bw += factorB * tmp1.w
      }
      const bMag = Math.sqrt(bx * bx + by * by + bz * bz + bw * bw)
      if (bMag < 1e-20) continue   // 隣接ペアなし → 更新スキップ

      // ── (iii) λ ≈ |v| + |b|   (論文 Eq. 22)
      const lambda = vMag + bMag

      // ── (iv) q_new = normalize(v·b·e3 + λ·b)   (論文 Eq. 18)
      // 計算順序: tmp1 = b · e3 → vb = v · tmp1 → 4D ベクトル和 → 正規化
      const bQ: Quat = TMP_Q4
      bQ.x = bx; bQ.y = by; bQ.z = bz; bQ.w = bw
      qMul(bQ, e3Q, tmp1)   // b · e3

      // v は純粋四元数 (vx, vy, vz, 0) として tmp1 と Hamilton 積を取る
      // (a, b, c, 0) * (px, py, pz, pw) のスカラー部 = -(a·px + b·py + c·pz)
      const vbw = -vx * tmp1.x - vy * tmp1.y - vz * tmp1.z
      // ベクトル部 = w·vec + cross(vec, vec_part) （pure×anyの公式）
      const vbx = vx * tmp1.w + vy * tmp1.z - vz * tmp1.y
      const vby = -vx * tmp1.z + vy * tmp1.w + vz * tmp1.x
      const vbz = vx * tmp1.y - vy * tmp1.x + vz * tmp1.w

      // q_new (正規化前) = vb + λ·b
      const qnx = vbx + lambda * bx
      const qny = vby + lambda * by
      const qnz = vbz + lambda * bz
      const qnw = vbw + lambda * bw
      const qnMag = Math.sqrt(qnx * qnx + qny * qny + qnz * qnz + qnw * qnw)
      if (qnMag < 1e-20) continue
      const inv = 1 / qnMag
      rod.orientations[s * 4]     = qnx * inv
      rod.orientations[s * 4 + 1] = qny * inv
      rod.orientations[s * 4 + 2] = qnz * inv
      rod.orientations[s * 4 + 3] = qnw * inv
    }
  }

  // ===========================================================================
  // (S3) 速度更新: v_new = (x_new - x_old) / dt  + 任意のダンピング
  // ===========================================================================
  for (let i = 0; i < N; i++) {
    if (rod.fixed[i]) {
      rod.velocities[i * 3] = 0
      rod.velocities[i * 3 + 1] = 0
      rod.velocities[i * 3 + 2] = 0
      continue
    }
    rod.velocities[i * 3]     = (rod.positions[i * 3]     - xPrev[i * 3])     / dt * damping
    rod.velocities[i * 3 + 1] = (rod.positions[i * 3 + 1] - xPrev[i * 3 + 1]) / dt * damping
    rod.velocities[i * 3 + 2] = (rod.positions[i * 3 + 2] - xPrev[i * 3 + 2]) / dt * damping
  }

  // メトリクス: 単位四元数制約誤差 RMS(|q|-1)。論文ではλ近似の精度指標。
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

// =====================================================================================
//  単一セグメントの (v, b, λ, d3) を「副作用なしで」計算する検査用関数
//  UI のアルゴリズム説明パネル / 3Dベクトル可視化 から呼ばれる。
// =====================================================================================

export interface InspectResult {
  segIdx: number
  d3: [number, number, number]              // 現在のセグメント方向 (q · e3)
  midpoint: [number, number, number]        // 描画用: セグメント中点
  v: [number, number, number]               // ストレッチ寄与 (純粋四元数のベクトル部)
  vMag: number
  b: [number, number, number, number]       // 曲げねじり寄与 (4D)
  bMag: number
  lambda: number
  segDirActual: [number, number, number]    // (x_b - x_a)/l (実際の方向)
  k_ss: number
  k_bt: number
  numNeighbors: number
}

export function inspectSegment(rod: RodState, s: number): InspectResult | null {
  if (s < 0 || s >= rod.numSegs) return null
  buildIncidence(rod)
  const incident = cachedIncident!

  const a = rod.segments[s * 2]
  const b = rod.segments[s * 2 + 1]
  const l = rod.restLengths[s]

  // 現在の向きと d3
  const qCur: Quat = q4(
    rod.orientations[s * 4], rod.orientations[s * 4 + 1],
    rod.orientations[s * 4 + 2], rod.orientations[s * 4 + 3],
  )
  const d3v = { x: 0, y: 0, z: 0 }
  qApplyE3(qCur, d3v)

  // v = -2·k_ss/l · (x_b - x_a)
  const factor = -2 * rod.k_ss / l
  const vx = factor * (rod.positions[b * 3]     - rod.positions[a * 3])
  const vy = factor * (rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1])
  const vz = factor * (rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2])
  const vMag = Math.sqrt(vx * vx + vy * vy + vz * vz)

  // b = Σ k_bt · φ · q_other · q0_orient
  const inc = incident[s]
  let bx = 0, by = 0, bz = 0, bw = 0
  const qSA: Quat = q4(), qSB: Quat = q4(), qSAconj: Quat = q4()
  const qRel: Quat = q4(), qRest: Quat = q4(), qConjRest: Quat = q4()
  const qOther: Quat = q4(), tmp1: Quat = q4()
  for (let k = 0; k < inc.length; k++) {
    const bi = inc[k].bendIdx
    const sA = rod.bendingPairs[bi * 2]
    const sB = rod.bendingPairs[bi * 2 + 1]
    qSA.x = rod.orientations[sA * 4]; qSA.y = rod.orientations[sA * 4 + 1]
    qSA.z = rod.orientations[sA * 4 + 2]; qSA.w = rod.orientations[sA * 4 + 3]
    qSB.x = rod.orientations[sB * 4]; qSB.y = rod.orientations[sB * 4 + 1]
    qSB.z = rod.orientations[sB * 4 + 2]; qSB.w = rod.orientations[sB * 4 + 3]
    qConj(qSA, qSAconj); qMul(qSAconj, qSB, qRel)
    qRest.x = rod.restBends[bi * 4]; qRest.y = rod.restBends[bi * 4 + 1]
    qRest.z = rod.restBends[bi * 4 + 2]; qRest.w = rod.restBends[bi * 4 + 3]
    const minus = (qRel.x - qRest.x) ** 2 + (qRel.y - qRest.y) ** 2 + (qRel.z - qRest.z) ** 2 + (qRel.w - qRest.w) ** 2
    const plus  = (qRel.x + qRest.x) ** 2 + (qRel.y + qRest.y) ** 2 + (qRel.z + qRest.z) ** 2 + (qRel.w + qRest.w) ** 2
    const phi = (minus <= plus) ? 1 : -1
    const otherIdx = inc[k].otherSeg
    qOther.x = rod.orientations[otherIdx * 4]
    qOther.y = rod.orientations[otherIdx * 4 + 1]
    qOther.z = rod.orientations[otherIdx * 4 + 2]
    qOther.w = rod.orientations[otherIdx * 4 + 3]
    if (inc[k].isFirst) { qConj(qRest, qConjRest); qMul(qOther, qConjRest, tmp1) }
    else { qMul(qOther, qRest, tmp1) }
    const f = rod.k_bt * phi
    bx += f * tmp1.x; by += f * tmp1.y; bz += f * tmp1.z; bw += f * tmp1.w
  }
  const bMag = Math.sqrt(bx * bx + by * by + bz * bz + bw * bw)
  const lambda = vMag + bMag

  const dxR = rod.positions[b * 3]     - rod.positions[a * 3]
  const dyR = rod.positions[b * 3 + 1] - rod.positions[a * 3 + 1]
  const dzR = rod.positions[b * 3 + 2] - rod.positions[a * 3 + 2]
  const lActual = Math.hypot(dxR, dyR, dzR) || 1

  return {
    segIdx: s,
    d3: [d3v.x, d3v.y, d3v.z],
    midpoint: [
      (rod.positions[a * 3]     + rod.positions[b * 3])     * 0.5,
      (rod.positions[a * 3 + 1] + rod.positions[b * 3 + 1]) * 0.5,
      (rod.positions[a * 3 + 2] + rod.positions[b * 3 + 2]) * 0.5,
    ],
    v: [vx, vy, vz], vMag,
    b: [bx, by, bz, bw], bMag,
    lambda,
    segDirActual: [dxR / lActual, dyR / lActual, dzR / lActual],
    k_ss: rod.k_ss, k_bt: rod.k_bt,
    numNeighbors: inc.length,
  }
}
