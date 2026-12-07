// ロッド状態の共通データ構造
// Stable Cosserat / DER / XPBD すべて同じ初期構造で受け取り、
// 内部状態（角速度等）は各ソルバが必要に応じて利用する。

export type SolverType = 'stable' | 'xpbd' | 'der'
export type ScenarioName =
  | 'cantilever' | 'pendulum' | 'slinky' | 'tree'
  | 'grass' | 'hair' | 'branchedTree'

export interface RodState {
  // 頂点
  numVerts: number
  positions: Float32Array  // 3 * numVerts
  velocities: Float32Array // 3 * numVerts
  masses: Float32Array     // numVerts
  fixed: Uint8Array        // numVerts (1=固定)

  // セグメント
  numSegs: number
  segments: Int32Array     // 2 * numSegs (vertA, vertB)
  orientations: Float32Array // 4 * numSegs
  angularVel: Float32Array   // 3 * numSegs（DERでのみ使用）
  inertia: Float32Array      // numSegs
  restLengths: Float32Array  // numSegs
  fixedSegments?: Uint8Array // numSegs（1=向きを更新しない=クランプ境界）
  // φ（共役選択フラグ、bending制約ごと）の符号配列はソルバ内で都度計算

  // 曲げ・ねじり制約（隣接セグメント対）
  numBends: number
  bendingPairs: Int32Array  // 2 * numBends (segA, segB)
  restBends: Float32Array   // 4 * numBends（休止時の conj(qA)*qB）

  // 物性
  k_ss: number  // ストレッチ剛性
  k_bt: number  // 曲げねじり剛性
  gravity: [number, number, number]
}

export interface ScenarioConfig {
  name: ScenarioName
  numSegmentsHint?: number
  k_ss: number
  k_bt: number
  gravity: [number, number, number]
}

export interface StepStats {
  solveMs: number      // 1ステップあたりの計算時間（ms）
  unitConstraintErr: number // 単位四元数制約のRMSE（|q|-1）
  iterations: number
}
