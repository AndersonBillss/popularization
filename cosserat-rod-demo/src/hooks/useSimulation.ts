// シミュレーションループのフック
// 指定 solver/scenario/params で物理ステップを実行し、状態を更新する
// 描画用に positions スナップショットを Float32Array で返す

import { useEffect, useRef, useState } from 'react'
import { RodState, ScenarioConfig, ScenarioName, SolverType, StepStats } from '../physics/types'
import { buildScenario } from '../physics/scenarios'
import { stepStableCosserat } from '../physics/stableCosserat'
import { stepXPBD } from '../physics/xpbd'
import { stepDER } from '../physics/der'

export interface SimParams {
  solver: SolverType
  scenario: ScenarioName
  k_ss: number
  k_bt: number
  gravityY: number
  dt: number
  iterations: number
  numSegments: number
  paused: boolean
  damping: number       // 速度減衰係数（毎ステップ乗算、1.0で減衰なし）
  windEnabled: boolean
  windStrength: number  // 横方向(+X) 加速度の振幅 [m/s²]
  windGust: boolean     // sin波で振幅変動させるか
  resetTrigger: number  // インクリメントするとリセット
}

export interface SimSnapshot {
  rod: RodState  // 同じ参照を返す（毎フレーム mutate）
  stats: StepStats
  fps: number
  exploded: boolean
}

export function useSimulation(params: SimParams): SimSnapshot {
  const rodRef = useRef<RodState | null>(null)
  const lastFrameTime = useRef<number>(performance.now())
  const fpsBuffer = useRef<number[]>([])
  const [snapshot, setSnapshot] = useState<SimSnapshot>({
    rod: null as any,
    stats: { solveMs: 0, unitConstraintErr: 0, iterations: 0 },
    fps: 60,
    exploded: false,
  })

  // シナリオ初期化（パラメータ変化時に再構築）
  useEffect(() => {
    const cfg: ScenarioConfig = {
      name: params.scenario,
      numSegmentsHint: params.numSegments,
      k_ss: params.k_ss,
      k_bt: params.k_bt,
      gravity: [0, params.gravityY, 0],
    }
    rodRef.current = buildScenario(cfg)
    setSnapshot(s => ({ ...s, rod: rodRef.current! }))
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [params.scenario, params.numSegments, params.resetTrigger])

  // 剛性はホットリロード（重力/風は毎フレーム合成）
  useEffect(() => {
    if (!rodRef.current) return
    rodRef.current.k_ss = params.k_ss
    rodRef.current.k_bt = params.k_bt
  }, [params.k_ss, params.k_bt])

  useEffect(() => {
    let raf = 0
    let cancelled = false

    const startTime = performance.now()
    const loop = () => {
      if (cancelled) return
      const rod = rodRef.current
      if (rod && !params.paused) {
        // 風: 横方向(+X)に加速度を加える。gust有効時はsin波で揺らぐ。
        let windX = 0
        if (params.windEnabled) {
          const t = (performance.now() - startTime) * 0.001
          const gust = params.windGust ? (0.5 + 0.5 * Math.sin(t * 1.7)) : 1.0
          windX = params.windStrength * gust
        }
        rod.gravity = [windX, params.gravityY, 0]

        let stats: StepStats
        try {
          if (params.solver === 'stable') stats = stepStableCosserat(rod, params.dt, params.iterations, params.damping)
          else if (params.solver === 'xpbd') stats = stepXPBD(rod, params.dt, params.iterations, params.damping)
          else stats = stepDER(rod, params.dt, params.iterations, params.damping)
        } catch (e) {
          stats = { solveMs: 0, unitConstraintErr: NaN, iterations: 0 }
        }
        // 爆発検知
        let exploded = false
        for (let i = 0; i < rod.numVerts; i++) {
          const x = rod.positions[i * 3]
          if (!Number.isFinite(x) || Math.abs(x) > 1e6) { exploded = true; break }
        }

        const now = performance.now()
        const dtFrame = now - lastFrameTime.current
        lastFrameTime.current = now
        const fpsInst = 1000 / Math.max(dtFrame, 0.001)
        fpsBuffer.current.push(fpsInst)
        if (fpsBuffer.current.length > 30) fpsBuffer.current.shift()
        const fps = fpsBuffer.current.reduce((a, b) => a + b, 0) / fpsBuffer.current.length

        setSnapshot({ rod, stats, fps, exploded })
      }
      raf = requestAnimationFrame(loop)
    }
    raf = requestAnimationFrame(loop)
    return () => { cancelled = true; cancelAnimationFrame(raf) }
  }, [params.solver, params.dt, params.iterations, params.paused,
      params.windEnabled, params.windStrength, params.windGust,
      params.gravityY, params.damping])

  return snapshot
}
