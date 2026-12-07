// 比較用シナリオ生成
// 4種類: cantilever / pendulum / slinky / tree
// すべて RodState を返す

import { RodState, ScenarioConfig, ScenarioName } from './types'
import { qMul, qConj, q4, Quat, qNormalize } from './math'

function makeLinearRod(
  numSegs: number,
  startPos: [number, number, number],
  segDir: [number, number, number],
  segLen: number,
  totalMass: number,
  k_ss: number,
  k_bt: number,
  gravity: [number, number, number],
  fixedFirst = true,
): RodState {
  const numVerts = numSegs + 1

  const positions = new Float32Array(numVerts * 3)
  const velocities = new Float32Array(numVerts * 3)
  const masses = new Float32Array(numVerts)
  const fixed = new Uint8Array(numVerts)

  for (let i = 0; i < numVerts; i++) {
    positions[i * 3] = startPos[0] + segDir[0] * segLen * i
    positions[i * 3 + 1] = startPos[1] + segDir[1] * segLen * i
    positions[i * 3 + 2] = startPos[2] + segDir[2] * segLen * i
    masses[i] = totalMass / numVerts
  }
  if (fixedFirst) fixed[0] = 1

  const segments = new Int32Array(numSegs * 2)
  const orientations = new Float32Array(numSegs * 4)
  const angularVel = new Float32Array(numSegs * 3)
  const inertia = new Float32Array(numSegs)
  const restLengths = new Float32Array(numSegs)

  // セグメントの向き: e3 (=(0,0,1)) が segDir に揃うような四元数を計算
  // segDir を z軸に回すクォータニオン
  const targetDir: [number, number, number] = [segDir[0], segDir[1], segDir[2]]
  const dlen = Math.hypot(targetDir[0], targetDir[1], targetDir[2])
  targetDir[0] /= dlen; targetDir[1] /= dlen; targetDir[2] /= dlen
  // (0,0,1) -> targetDir の最短回転
  // axis = e3 × targetDir, angle = acos(e3·targetDir)
  const dot = targetDir[2]
  let qx = 0, qy = 0, qz = 0, qw = 1
  if (dot > 0.99999) {
    qx = 0; qy = 0; qz = 0; qw = 1
  } else if (dot < -0.99999) {
    // 180度回転: 任意の直交軸（x軸）まわり
    qx = 1; qy = 0; qz = 0; qw = 0
  } else {
    // axis = (0,0,1) × dir = (-dir.y, dir.x, 0)
    const ax = -targetDir[1], ay = targetDir[0], az = 0
    const al = Math.hypot(ax, ay, az)
    const angle = Math.acos(dot)
    const s = Math.sin(angle / 2)
    qx = (ax / al) * s
    qy = (ay / al) * s
    qz = (az / al) * s
    qw = Math.cos(angle / 2)
  }
  for (let i = 0; i < numSegs; i++) {
    segments[i * 2] = i
    segments[i * 2 + 1] = i + 1
    orientations[i * 4] = qx
    orientations[i * 4 + 1] = qy
    orientations[i * 4 + 2] = qz
    orientations[i * 4 + 3] = qw
    inertia[i] = (masses[i] + masses[i + 1]) * segLen * segLen / 12
    restLengths[i] = segLen
  }

  // 曲げ制約（隣接セグメント対）
  const numBends = numSegs - 1
  const bendingPairs = new Int32Array(numBends * 2)
  const restBends = new Float32Array(numBends * 4)
  const tmpA: Quat = q4(), tmpB: Quat = q4(), tmpRest: Quat = q4()
  for (let i = 0; i < numBends; i++) {
    bendingPairs[i * 2] = i
    bendingPairs[i * 2 + 1] = i + 1
    tmpA.x = orientations[i * 4]; tmpA.y = orientations[i * 4 + 1]
    tmpA.z = orientations[i * 4 + 2]; tmpA.w = orientations[i * 4 + 3]
    tmpB.x = orientations[(i + 1) * 4]; tmpB.y = orientations[(i + 1) * 4 + 1]
    tmpB.z = orientations[(i + 1) * 4 + 2]; tmpB.w = orientations[(i + 1) * 4 + 3]
    qConj(tmpA, tmpRest)
    const result: Quat = q4()
    qMul(tmpRest, tmpB, result)
    qNormalize(result)
    restBends[i * 4] = result.x
    restBends[i * 4 + 1] = result.y
    restBends[i * 4 + 2] = result.z
    restBends[i * 4 + 3] = result.w
  }

  // クランプ拘束: 固定頂点側の最初のセグメントの向きを固定し、その先頭頂点も固定
  const fixedSegments = new Uint8Array(numSegs)
  if (fixedFirst && numSegs > 0) {
    fixedSegments[0] = 1
    fixed[1] = 1
  }

  return {
    numVerts, positions, velocities, masses, fixed,
    numSegs, segments, orientations, angularVel, inertia, restLengths, fixedSegments,
    numBends, bendingPairs, restBends,
    k_ss, k_bt, gravity,
  }
}

// --- 個別シナリオ ---

function cantilever(cfg: ScenarioConfig): RodState {
  // 水平な片持ち梁。重力で先端が垂れる
  const n = cfg.numSegmentsHint ?? 30
  return makeLinearRod(n, [0, 0, 0], [1, 0, 0], 1.0 / n, 1.0,
    cfg.k_ss, cfg.k_bt, cfg.gravity, true)
}

function pendulum(cfg: ScenarioConfig): RodState {
  // 鉛直に垂らした鎖。先端に質量集中
  const n = cfg.numSegmentsHint ?? 30
  const rod = makeLinearRod(n, [0, 0, 0], [0, -1, 0], 1.0 / n, 0.5,
    cfg.k_ss, cfg.k_bt, cfg.gravity, true)
  // 先端を重く
  rod.masses[rod.numVerts - 1] *= 5
  // わずかに横に振り出す
  for (let i = 1; i < rod.numVerts; i++) {
    rod.positions[i * 3] += 0.05 * (i / rod.numVerts)
  }
  return rod
}

function slinky(cfg: ScenarioConfig): RodState {
  // 螺旋状ロッド。Cosseratの曲げねじり性能が見えるテスト
  const n = cfg.numSegmentsHint ?? 80
  const turns = 4
  const radius = 0.15
  const height = 0.6

  const numVerts = n + 1
  const positions = new Float32Array(numVerts * 3)
  const velocities = new Float32Array(numVerts * 3)
  const masses = new Float32Array(numVerts)
  const fixed = new Uint8Array(numVerts)
  for (let i = 0; i < numVerts; i++) {
    const t = i / n
    const ang = t * turns * 2 * Math.PI
    positions[i * 3] = Math.cos(ang) * radius
    positions[i * 3 + 1] = -t * height
    positions[i * 3 + 2] = Math.sin(ang) * radius
    masses[i] = 1.0 / numVerts
  }
  fixed[0] = 1

  const segments = new Int32Array(n * 2)
  const orientations = new Float32Array(n * 4)
  const angularVel = new Float32Array(n * 3)
  const inertia = new Float32Array(n)
  const restLengths = new Float32Array(n)

  // 各セグメントの初期向きはセグメント方向(=e3)
  const tmpA: Quat = q4()
  for (let i = 0; i < n; i++) {
    segments[i * 2] = i
    segments[i * 2 + 1] = i + 1
    const dx = positions[(i + 1) * 3] - positions[i * 3]
    const dy = positions[(i + 1) * 3 + 1] - positions[i * 3 + 1]
    const dz = positions[(i + 1) * 3 + 2] - positions[i * 3 + 2]
    const l = Math.hypot(dx, dy, dz)
    restLengths[i] = l
    inertia[i] = (masses[i] + masses[i + 1]) * l * l / 12
    // (0,0,1) -> dir/l
    const ux = dx / l, uy = dy / l, uz = dz / l
    const dot = uz
    if (dot > 0.99999) {
      tmpA.x = 0; tmpA.y = 0; tmpA.z = 0; tmpA.w = 1
    } else if (dot < -0.99999) {
      tmpA.x = 1; tmpA.y = 0; tmpA.z = 0; tmpA.w = 0
    } else {
      const ax = -uy, ay = ux, az = 0
      const al = Math.hypot(ax, ay, az)
      const angle = Math.acos(dot)
      const s = Math.sin(angle / 2)
      tmpA.x = (ax / al) * s; tmpA.y = (ay / al) * s; tmpA.z = (az / al) * s
      tmpA.w = Math.cos(angle / 2)
    }
    qNormalize(tmpA)
    orientations[i * 4] = tmpA.x
    orientations[i * 4 + 1] = tmpA.y
    orientations[i * 4 + 2] = tmpA.z
    orientations[i * 4 + 3] = tmpA.w
  }

  // 曲げ制約
  const numBends = n - 1
  const bendingPairs = new Int32Array(numBends * 2)
  const restBends = new Float32Array(numBends * 4)
  const A: Quat = q4(), B: Quat = q4(), Ac: Quat = q4(), R: Quat = q4()
  for (let i = 0; i < numBends; i++) {
    bendingPairs[i * 2] = i
    bendingPairs[i * 2 + 1] = i + 1
    A.x = orientations[i * 4]; A.y = orientations[i * 4 + 1]
    A.z = orientations[i * 4 + 2]; A.w = orientations[i * 4 + 3]
    B.x = orientations[(i + 1) * 4]; B.y = orientations[(i + 1) * 4 + 1]
    B.z = orientations[(i + 1) * 4 + 2]; B.w = orientations[(i + 1) * 4 + 3]
    qConj(A, Ac); qMul(Ac, B, R); qNormalize(R)
    restBends[i * 4] = R.x; restBends[i * 4 + 1] = R.y
    restBends[i * 4 + 2] = R.z; restBends[i * 4 + 3] = R.w
  }

  const fixedSegments = new Uint8Array(n)
  if (n > 0) { fixedSegments[0] = 1; fixed[1] = 1 }

  return {
    numVerts, positions, velocities, masses, fixed,
    numSegs: n, segments, orientations, angularVel, inertia, restLengths, fixedSegments,
    numBends, bendingPairs, restBends,
    k_ss: cfg.k_ss, k_bt: cfg.k_bt, gravity: cfg.gravity,
  }
}

function tree(cfg: ScenarioConfig): RodState {
  // Y字に分岐する木。3本の枝。
  // trunk: 0..N_trunk, branch1: N_trunk..+N_branch, branch2: 同じ分岐点から +N_branch
  const Nt = Math.max(8, Math.floor((cfg.numSegmentsHint ?? 30) / 2))
  const Nb = Math.max(6, Math.floor(Nt * 0.6))
  const segLen = 1.0 / (Nt + Nb)
  const trunkVerts = Nt + 1
  const numVerts = trunkVerts + Nb * 2  // 分岐点を共有
  const numSegs = Nt + Nb * 2

  const positions = new Float32Array(numVerts * 3)
  const velocities = new Float32Array(numVerts * 3)
  const masses = new Float32Array(numVerts)
  const fixed = new Uint8Array(numVerts)

  // trunk: y方向に上向き
  for (let i = 0; i < trunkVerts; i++) {
    positions[i * 3] = 0
    positions[i * 3 + 1] = i * segLen
    positions[i * 3 + 2] = 0
    masses[i] = 1.0 / numVerts
  }
  fixed[0] = 1
  const branchPoint = Nt  // 頂点番号

  // branch1: x+方向に45度
  const dir1 = [Math.SQRT1_2, Math.SQRT1_2, 0]
  for (let i = 0; i < Nb; i++) {
    const v = trunkVerts + i
    positions[v * 3] = positions[branchPoint * 3] + dir1[0] * segLen * (i + 1)
    positions[v * 3 + 1] = positions[branchPoint * 3 + 1] + dir1[1] * segLen * (i + 1)
    positions[v * 3 + 2] = 0
    masses[v] = 1.0 / numVerts
  }
  // branch2: x-方向に45度
  const dir2 = [-Math.SQRT1_2, Math.SQRT1_2, 0]
  for (let i = 0; i < Nb; i++) {
    const v = trunkVerts + Nb + i
    positions[v * 3] = positions[branchPoint * 3] + dir2[0] * segLen * (i + 1)
    positions[v * 3 + 1] = positions[branchPoint * 3 + 1] + dir2[1] * segLen * (i + 1)
    positions[v * 3 + 2] = 0
    masses[v] = 1.0 / numVerts
  }

  const segments = new Int32Array(numSegs * 2)
  const orientations = new Float32Array(numSegs * 4)
  const angularVel = new Float32Array(numSegs * 3)
  const inertia = new Float32Array(numSegs)
  const restLengths = new Float32Array(numSegs)

  // trunk segments
  for (let i = 0; i < Nt; i++) {
    segments[i * 2] = i
    segments[i * 2 + 1] = i + 1
  }
  // branch1 segments: 最初は branchPoint -> trunkVerts
  segments[Nt * 2] = branchPoint
  segments[Nt * 2 + 1] = trunkVerts
  for (let i = 1; i < Nb; i++) {
    segments[(Nt + i) * 2] = trunkVerts + i - 1
    segments[(Nt + i) * 2 + 1] = trunkVerts + i
  }
  // branch2 segments
  segments[(Nt + Nb) * 2] = branchPoint
  segments[(Nt + Nb) * 2 + 1] = trunkVerts + Nb
  for (let i = 1; i < Nb; i++) {
    segments[(Nt + Nb + i) * 2] = trunkVerts + Nb + i - 1
    segments[(Nt + Nb + i) * 2 + 1] = trunkVerts + Nb + i
  }

  // セグメント方向に揃えた向き
  const tmpA: Quat = q4()
  for (let i = 0; i < numSegs; i++) {
    const a = segments[i * 2], b = segments[i * 2 + 1]
    const dx = positions[b * 3] - positions[a * 3]
    const dy = positions[b * 3 + 1] - positions[a * 3 + 1]
    const dz = positions[b * 3 + 2] - positions[a * 3 + 2]
    const l = Math.hypot(dx, dy, dz)
    restLengths[i] = l
    inertia[i] = (masses[a] + masses[b]) * l * l / 12
    const ux = dx / l, uy = dy / l, uz = dz / l
    const dot = uz
    if (dot > 0.99999) {
      tmpA.x = 0; tmpA.y = 0; tmpA.z = 0; tmpA.w = 1
    } else if (dot < -0.99999) {
      tmpA.x = 1; tmpA.y = 0; tmpA.z = 0; tmpA.w = 0
    } else {
      const ax = -uy, ay = ux, az = 0
      const al = Math.hypot(ax, ay, az)
      const angle = Math.acos(dot)
      const s = Math.sin(angle / 2)
      tmpA.x = (ax / al) * s; tmpA.y = (ay / al) * s; tmpA.z = (az / al) * s
      tmpA.w = Math.cos(angle / 2)
    }
    qNormalize(tmpA)
    orientations[i * 4] = tmpA.x; orientations[i * 4 + 1] = tmpA.y
    orientations[i * 4 + 2] = tmpA.z; orientations[i * 4 + 3] = tmpA.w
  }

  // 曲げ制約: trunk内の隣接 + 分岐点から各branch初段
  const bendList: number[] = []
  for (let i = 0; i < Nt - 1; i++) bendList.push(i, i + 1)
  // trunk最終 -> branch1初段
  bendList.push(Nt - 1, Nt)
  // trunk最終 -> branch2初段
  bendList.push(Nt - 1, Nt + Nb)
  // branch1内
  for (let i = 0; i < Nb - 1; i++) bendList.push(Nt + i, Nt + i + 1)
  // branch2内
  for (let i = 0; i < Nb - 1; i++) bendList.push(Nt + Nb + i, Nt + Nb + i + 1)

  const numBends = bendList.length / 2
  const bendingPairs = new Int32Array(bendList)
  const restBends = new Float32Array(numBends * 4)
  const A: Quat = q4(), B: Quat = q4(), Ac: Quat = q4(), R: Quat = q4()
  for (let i = 0; i < numBends; i++) {
    const sA = bendingPairs[i * 2], sB = bendingPairs[i * 2 + 1]
    A.x = orientations[sA * 4]; A.y = orientations[sA * 4 + 1]
    A.z = orientations[sA * 4 + 2]; A.w = orientations[sA * 4 + 3]
    B.x = orientations[sB * 4]; B.y = orientations[sB * 4 + 1]
    B.z = orientations[sB * 4 + 2]; B.w = orientations[sB * 4 + 3]
    qConj(A, Ac); qMul(Ac, B, R); qNormalize(R)
    restBends[i * 4] = R.x; restBends[i * 4 + 1] = R.y
    restBends[i * 4 + 2] = R.z; restBends[i * 4 + 3] = R.w
  }

  // クランプ: 幹の最初のセグメント
  const fixedSegments = new Uint8Array(numSegs)
  if (numSegs > 0) { fixedSegments[0] = 1; fixed[1] = 1 }

  return {
    numVerts, positions, velocities, masses, fixed,
    numSegs, segments, orientations, angularVel, inertia, restLengths, fixedSegments,
    numBends, bendingPairs, restBends,
    k_ss: cfg.k_ss, k_bt: cfg.k_bt, gravity: cfg.gravity,
  }
}

// ====== マルチロッド向けビルダ ======
// 複数の独立したチェーンを 1 つの RodState にまとめる。
// 「ストランド」= (始点, 方向, セグ数, 質量)。各ストランド内に距離+曲げ制約を作るが、
// ストランド間にはbending制約を作らない（独立に振る舞う）。

interface Strand {
  start: [number, number, number]
  dir: [number, number, number]   // 単位化されていなくてもよい
  segLen: number
  numSegs: number
  totalMass: number
  fixedFirst: boolean
}

function quatFromZTo(dir: [number, number, number], out: Quat): Quat {
  const dlen = Math.hypot(dir[0], dir[1], dir[2])
  const ux = dir[0] / dlen, uy = dir[1] / dlen, uz = dir[2] / dlen
  const dot = uz
  if (dot > 0.99999) {
    out.x = 0; out.y = 0; out.z = 0; out.w = 1
  } else if (dot < -0.99999) {
    out.x = 1; out.y = 0; out.z = 0; out.w = 0
  } else {
    const ax = -uy, ay = ux, az = 0
    const al = Math.hypot(ax, ay, az)
    const angle = Math.acos(dot)
    const s = Math.sin(angle / 2)
    out.x = (ax / al) * s
    out.y = (ay / al) * s
    out.z = (az / al) * s
    out.w = Math.cos(angle / 2)
  }
  qNormalize(out)
  return out
}

function buildMultiRod(
  strands: Strand[],
  k_ss: number, k_bt: number,
  gravity: [number, number, number],
): RodState {
  let totalVerts = 0, totalSegs = 0, totalBends = 0
  for (const s of strands) {
    totalVerts += s.numSegs + 1
    totalSegs += s.numSegs
    totalBends += Math.max(0, s.numSegs - 1)
  }

  const positions = new Float32Array(totalVerts * 3)
  const velocities = new Float32Array(totalVerts * 3)
  const masses = new Float32Array(totalVerts)
  const fixed = new Uint8Array(totalVerts)
  const segments = new Int32Array(totalSegs * 2)
  const orientations = new Float32Array(totalSegs * 4)
  const angularVel = new Float32Array(totalSegs * 3)
  const inertia = new Float32Array(totalSegs)
  const restLengths = new Float32Array(totalSegs)
  const bendingPairs = new Int32Array(totalBends * 2)
  const restBends = new Float32Array(totalBends * 4)

  const fixedSegments = new Uint8Array(totalSegs)
  let vOff = 0, sOff = 0, bOff = 0
  const tmpQ: Quat = q4()
  const A: Quat = q4(), B: Quat = q4(), Ac: Quat = q4(), R: Quat = q4()

  for (const strand of strands) {
    const nv = strand.numSegs + 1
    const ns = strand.numSegs
    quatFromZTo(strand.dir, tmpQ)
    for (let i = 0; i < nv; i++) {
      const t = i * strand.segLen
      positions[(vOff + i) * 3] = strand.start[0] + (strand.dir[0]) * t / Math.hypot(...strand.dir)
      positions[(vOff + i) * 3 + 1] = strand.start[1] + (strand.dir[1]) * t / Math.hypot(...strand.dir)
      positions[(vOff + i) * 3 + 2] = strand.start[2] + (strand.dir[2]) * t / Math.hypot(...strand.dir)
      masses[vOff + i] = strand.totalMass / nv
    }
    if (strand.fixedFirst) {
      fixed[vOff] = 1
      // クランプ拘束: 最初のセグメントの向きを固定 + 2点目の頂点も固定
      if (ns > 0) {
        fixedSegments[sOff] = 1
        fixed[vOff + 1] = 1
      }
    }

    for (let i = 0; i < ns; i++) {
      segments[(sOff + i) * 2] = vOff + i
      segments[(sOff + i) * 2 + 1] = vOff + i + 1
      orientations[(sOff + i) * 4] = tmpQ.x
      orientations[(sOff + i) * 4 + 1] = tmpQ.y
      orientations[(sOff + i) * 4 + 2] = tmpQ.z
      orientations[(sOff + i) * 4 + 3] = tmpQ.w
      inertia[sOff + i] = (masses[vOff + i] + masses[vOff + i + 1]) * strand.segLen * strand.segLen / 12
      restLengths[sOff + i] = strand.segLen
    }

    for (let i = 0; i < ns - 1; i++) {
      bendingPairs[(bOff + i) * 2] = sOff + i
      bendingPairs[(bOff + i) * 2 + 1] = sOff + i + 1
      A.x = orientations[(sOff + i) * 4]; A.y = orientations[(sOff + i) * 4 + 1]
      A.z = orientations[(sOff + i) * 4 + 2]; A.w = orientations[(sOff + i) * 4 + 3]
      B.x = orientations[(sOff + i + 1) * 4]; B.y = orientations[(sOff + i + 1) * 4 + 1]
      B.z = orientations[(sOff + i + 1) * 4 + 2]; B.w = orientations[(sOff + i + 1) * 4 + 3]
      qConj(A, Ac); qMul(Ac, B, R); qNormalize(R)
      restBends[(bOff + i) * 4] = R.x
      restBends[(bOff + i) * 4 + 1] = R.y
      restBends[(bOff + i) * 4 + 2] = R.z
      restBends[(bOff + i) * 4 + 3] = R.w
    }

    vOff += nv
    sOff += ns
    bOff += Math.max(0, ns - 1)
  }

  return {
    numVerts: totalVerts, positions, velocities, masses, fixed,
    numSegs: totalSegs, segments, orientations, angularVel, inertia, restLengths, fixedSegments,
    numBends: totalBends, bendingPairs, restBends,
    k_ss, k_bt, gravity,
  }
}

// --- 草原 ---
function grass(cfg: ScenarioConfig): RodState {
  // 8x8 = 64 株、各々8セグメント。グリッド配置でランダム微傾斜。
  const grid = 8
  const segs = 6
  const bladeH = 0.4
  const spacing = 0.12
  const strands: Strand[] = []
  for (let ix = 0; ix < grid; ix++) {
    for (let iz = 0; iz < grid; iz++) {
      const x = (ix - grid / 2 + 0.5) * spacing
      const z = (iz - grid / 2 + 0.5) * spacing
      // 微小なランダム傾斜
      const tx = (Math.sin(ix * 12.9 + iz * 78.2) * 0.3)
      const tz = (Math.cos(ix * 39.1 + iz * 17.3) * 0.3)
      strands.push({
        start: [x, -1.0, z],
        dir: [tx, 1, tz],
        segLen: bladeH / segs,
        numSegs: segs,
        totalMass: 0.005,
        fixedFirst: true,
      })
    }
  }
  return buildMultiRod(strands, cfg.k_ss, cfg.k_bt, cfg.gravity)
}

// --- 髪の毛 ---
function hair(cfg: ScenarioConfig): RodState {
  // 半球面の頭皮から下方向に毛が垂れ下がる。
  const numStrands = 80
  const segs = 14
  const strandLen = 0.7
  const headRadius = 0.25
  const strands: Strand[] = []
  // フィボナッチ球面分布で均等に
  const phi = Math.PI * (3 - Math.sqrt(5))
  for (let i = 0; i < numStrands; i++) {
    const y = 1 - (i / Math.max(numStrands - 1, 1)) * 0.7  // 上半分主体
    const r = Math.sqrt(Math.max(0, 1 - y * y))
    const theta = phi * i
    const sx = Math.cos(theta) * r
    const sz = Math.sin(theta) * r
    // 開始位置 = 半球面上
    const start: [number, number, number] = [sx * headRadius, y * headRadius, sz * headRadius]
    // 初期方向: 法線方向 + 下向き重力で曲がる前提だが、
    // ここでは「やや外側 + 下方向」
    const downBlend = 0.7  // 0=純法線, 1=純下方向
    const nx = sx
    const ny = y
    const nz = sz
    const dx = nx * (1 - downBlend) + 0 * downBlend
    const dy = ny * (1 - downBlend) + (-1) * downBlend
    const dz = nz * (1 - downBlend) + 0 * downBlend
    strands.push({
      start,
      dir: [dx, dy, dz],
      segLen: strandLen / segs,
      numSegs: segs,
      totalMass: 0.002,
      fixedFirst: true,
    })
  }
  return buildMultiRod(strands, cfg.k_ss, cfg.k_bt, cfg.gravity)
}

// --- もっとたくさん枝分かれしている木 ---
function branchedTree(cfg: ScenarioConfig): RodState {
  // 再帰的なY字分岐。深さ4、各分岐点で2本に分岐。
  // 連結グラフとして1本のロッドに統合（曲げ制約も分岐をまたいで張る）。
  // segments / bendingPairs を直接組み立てる。

  type Node = { x: number; y: number; z: number; vIdx: number }
  type Edge = { from: number; to: number; segIdx: number }  // vIdx ベース

  const nodes: Node[] = []
  const edges: Edge[] = []
  const positions: number[] = []
  const masses: number[] = []
  const fixed: number[] = []
  const segments: number[] = []
  const restLengths: number[] = []
  const orientations: number[] = []
  const inertia: number[] = []
  const bendingPairs: number[] = []  // segIdx ペア
  const tmpQ: Quat = q4()

  function addVert(x: number, y: number, z: number, m: number, fix = false): number {
    const idx = positions.length / 3
    positions.push(x, y, z)
    masses.push(m)
    fixed.push(fix ? 1 : 0)
    return idx
  }
  function addSegment(a: number, b: number): number {
    const segIdx = segments.length / 2
    const dx = positions[b * 3] - positions[a * 3]
    const dy = positions[b * 3 + 1] - positions[a * 3 + 1]
    const dz = positions[b * 3 + 2] - positions[a * 3 + 2]
    const l = Math.hypot(dx, dy, dz)
    segments.push(a, b)
    restLengths.push(l)
    quatFromZTo([dx, dy, dz], tmpQ)
    orientations.push(tmpQ.x, tmpQ.y, tmpQ.z, tmpQ.w)
    inertia.push((masses[a] + masses[b]) * l * l / 12)
    return segIdx
  }

  // 根
  const rootIdx = addVert(0, -1.0, 0, 0.05, true)

  // 再帰的に枝を展開
  function grow(
    parentVertIdx: number,
    parentSegIdx: number | null,  // 親側の最後のセグメント
    pos: [number, number, number],
    dir: [number, number, number],   // 単位化済み
    length: number,
    segsPerEdge: number,
    depth: number,
    maxDepth: number,
  ) {
    // この枝(エッジ集合)を segsPerEdge 個に分割
    let prevVert = parentVertIdx
    let prevSeg = parentSegIdx
    const segLen = length / segsPerEdge
    for (let i = 1; i <= segsPerEdge; i++) {
      const x = pos[0] + dir[0] * segLen * i
      const y = pos[1] + dir[1] * segLen * i
      const z = pos[2] + dir[2] * segLen * i
      const v = addVert(x, y, z, 0.02 / Math.pow(2, depth))
      const s = addSegment(prevVert, v)
      if (prevSeg !== null) {
        bendingPairs.push(prevSeg, s)
      }
      prevVert = v
      prevSeg = s
    }
    if (depth >= maxDepth) return
    // 分岐: 2本（左右に角度を開く）
    const branchAngle = Math.PI / 4  // 45°
    const lengthRatio = 0.7
    const segsRatio = 0.85
    const newLen = length * lengthRatio
    const newSegs = Math.max(2, Math.floor(segsPerEdge * segsRatio))
    // 親方向を中心軸として、適当な直交軸で分岐
    // dir に直交する2つの軸を作る
    let ux = -dir[1], uy = dir[0], uz = 0  // dir × (0,0,1) (簡易)
    const ul = Math.hypot(ux, uy, uz)
    if (ul < 1e-3) { ux = 1; uy = 0; uz = 0 }
    else { ux /= ul; uy /= ul; uz /= ul }
    // depth ごとに分岐軸を90°回転（多方向分岐感を出す）
    if (depth % 2 === 1) {
      // dir × u を使う
      const cx = dir[1] * uz - dir[2] * uy
      const cy = dir[2] * ux - dir[0] * uz
      const cz = dir[0] * uy - dir[1] * ux
      ux = cx; uy = cy; uz = cz
    }
    const tipPos: [number, number, number] = [
      pos[0] + dir[0] * length, pos[1] + dir[1] * length, pos[2] + dir[2] * length,
    ]
    const cosA = Math.cos(branchAngle)
    const sinA = Math.sin(branchAngle)
    const dirL: [number, number, number] = [
      dir[0] * cosA + ux * sinA,
      dir[1] * cosA + uy * sinA,
      dir[2] * cosA + uz * sinA,
    ]
    const dirR: [number, number, number] = [
      dir[0] * cosA - ux * sinA,
      dir[1] * cosA - uy * sinA,
      dir[2] * cosA - uz * sinA,
    ]
    grow(prevVert, prevSeg, tipPos, dirL, newLen, newSegs, depth + 1, maxDepth)
    grow(prevVert, prevSeg, tipPos, dirR, newLen, newSegs, depth + 1, maxDepth)
  }

  grow(rootIdx, null, [0, -1.0, 0], [0, 1, 0], 0.6, 8, 0, 3)

  // 配列を Typed に変換
  const numVerts = positions.length / 3
  const numSegs = segments.length / 2
  const numBends = bendingPairs.length / 2
  const restBends = new Float32Array(numBends * 4)
  const A: Quat = q4(), B: Quat = q4(), Ac: Quat = q4(), R: Quat = q4()
  for (let i = 0; i < numBends; i++) {
    const sA = bendingPairs[i * 2]
    const sB = bendingPairs[i * 2 + 1]
    A.x = orientations[sA * 4]; A.y = orientations[sA * 4 + 1]
    A.z = orientations[sA * 4 + 2]; A.w = orientations[sA * 4 + 3]
    B.x = orientations[sB * 4]; B.y = orientations[sB * 4 + 1]
    B.z = orientations[sB * 4 + 2]; B.w = orientations[sB * 4 + 3]
    qConj(A, Ac); qMul(Ac, B, R); qNormalize(R)
    restBends[i * 4] = R.x; restBends[i * 4 + 1] = R.y
    restBends[i * 4 + 2] = R.z; restBends[i * 4 + 3] = R.w
  }

  // クランプ: 根に接続する最初のセグメント (segIdx=0) と次の頂点 (vIdx=1) を固定
  const fixedSegmentsArr = new Uint8Array(numSegs)
  const fixedArr = new Uint8Array(fixed)
  if (numSegs > 0) {
    fixedSegmentsArr[0] = 1
    fixedArr[1] = 1
  }

  return {
    numVerts,
    positions: new Float32Array(positions),
    velocities: new Float32Array(numVerts * 3),
    masses: new Float32Array(masses),
    fixed: fixedArr,
    numSegs,
    segments: new Int32Array(segments),
    orientations: new Float32Array(orientations),
    angularVel: new Float32Array(numSegs * 3),
    inertia: new Float32Array(inertia),
    restLengths: new Float32Array(restLengths),
    fixedSegments: fixedSegmentsArr,
    numBends,
    bendingPairs: new Int32Array(bendingPairs),
    restBends,
    k_ss: cfg.k_ss, k_bt: cfg.k_bt, gravity: cfg.gravity,
  }
}

export function buildScenario(cfg: ScenarioConfig): RodState {
  switch (cfg.name) {
    case 'cantilever': return cantilever(cfg)
    case 'pendulum': return pendulum(cfg)
    case 'slinky': return slinky(cfg)
    case 'tree': return tree(cfg)
    case 'grass': return grass(cfg)
    case 'hair': return hair(cfg)
    case 'branchedTree': return branchedTree(cfg)
  }
}

export const SCENARIO_NAMES: ScenarioName[] = [
  'cantilever', 'pendulum', 'slinky', 'tree', 'grass', 'hair', 'branchedTree',
]
