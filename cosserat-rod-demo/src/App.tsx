// メインApp: Canvas + コントロールパネル + メトリクス表示
// ソルバ・シナリオ・剛性などを leva で操作

import { useEffect, useMemo, useState } from 'react'
import { Canvas } from '@react-three/fiber'
import { OrbitControls, Grid } from '@react-three/drei'
import { useControls, button, folder } from 'leva'
import { RodMesh } from './components/RodCanvas'
import { MetricsPanel } from './components/MetricsPanel'
import { AlgorithmPanel } from './components/AlgorithmPanel'
import { VectorViz } from './components/VectorViz'
import { useSimulation } from './hooks/useSimulation'
import { SolverType, ScenarioName } from './physics/types'
import { inspectSegment } from './physics/stableCosserat'

export default function App() {
  const [resetTrigger, setResetTrigger] = useState(0)

  const ctrl = useControls({
    Solver: folder({
      solver: {
        value: 'stable' as SolverType,
        options: { 'Stable Cosserat': 'stable', 'XPBD Cosserat': 'xpbd', 'DER (simplified)': 'der' },
      },
      iterations: { value: 4, min: 1, max: 200, step: 1 },
      dt: { value: 0.005, min: 0.0005, max: 0.02, step: 0.0005 },
      paused: false,
    }),
    Scenario: folder({
      scenario: {
        value: 'cantilever' as ScenarioName,
        options: {
          'Cantilever (片持ち梁)': 'cantilever',
          'Pendulum/Chain (鎖)': 'pendulum',
          'Slinky/Helix (螺旋)': 'slinky',
          'Tree (枝分かれ)': 'tree',
          'Grass (草原)': 'grass',
          'Hair (髪の毛)': 'hair',
          'Branched Tree (深い分岐)': 'branchedTree',
        },
      },
      numSegments: { value: 30, min: 5, max: 200, step: 1 },
      Reset: button(() => setResetTrigger(v => v + 1)),
    }),
    Material: folder({
      k_ss: { value: 5e4, min: 1, max: 1e7, step: 100 },
      k_bt: { value: 5e5, min: 0.001, max: 1e8, step: 100 },
      gravityY: { value: -9.81, min: -30, max: 30, step: 0.1 },
      damping: { value: 0.998, min: 0.9, max: 1.0, step: 0.001 },
    }),
    Wind: folder({
      windEnabled: { value: false, label: 'wind on/off' },
      windStrength: { value: 8, min: 0, max: 100, step: 0.5 },
      windGust: { value: true, label: 'gust (sin変動)' },
    }),
    Inspector: folder({
      showInspector: { value: true, label: 'algorithm panel' },
      showVectors: { value: true, label: '3D vectors (v,b,d3)' },
    }, { collapsed: false }),
  })

  // セグメント選択 (Inspector用)
  const [inspectSeg, setInspectSeg] = useState(0)
  // シナリオ変更時にリセット
  useEffect(() => { setInspectSeg(0) }, [ctrl.scenario, resetTrigger])

  const snapshot = useSimulation({
    solver: ctrl.solver as SolverType,
    scenario: ctrl.scenario as ScenarioName,
    k_ss: ctrl.k_ss,
    k_bt: ctrl.k_bt,
    gravityY: ctrl.gravityY,
    dt: ctrl.dt,
    iterations: ctrl.iterations,
    numSegments: ctrl.numSegments,
    paused: ctrl.paused,
    damping: ctrl.damping,
    windEnabled: ctrl.windEnabled,
    windStrength: ctrl.windStrength,
    windGust: ctrl.windGust,
    resetTrigger,
  })

  // 選択セグメントのライブ値を毎フレーム計算 (副作用なし)
  const inspect = useMemo(() => {
    if (!snapshot.rod || ctrl.solver !== 'stable') return null
    return inspectSegment(snapshot.rod, Math.min(inspectSeg, snapshot.rod.numSegs - 1))
  }, [snapshot, inspectSeg, ctrl.solver])

  return (
    <div style={{ width: '100vw', height: '100vh', position: 'relative' }}>
      <Canvas camera={{ position: [1.2, 0.5, 1.5], fov: 50 }} style={{ background: '#11141a' }}>
        <ambientLight intensity={0.5} />
        <directionalLight position={[3, 5, 2]} intensity={0.7} />
        <Grid
          args={[10, 10]}
          cellColor="#444"
          sectionColor="#666"
          position={[0, -1.2, 0]}
          fadeDistance={6}
          infiniteGrid
        />
        <axesHelper args={[0.3]} />
        {snapshot.rod && <RodMesh rod={snapshot.rod} />}
        {ctrl.showVectors && ctrl.solver === 'stable' && <VectorViz inspect={inspect} />}
        <OrbitControls makeDefault target={[0, -0.3, 0]} />
      </Canvas>
      <MetricsPanel snapshot={snapshot} solver={ctrl.solver} />
      {ctrl.showInspector && ctrl.solver === 'stable' && snapshot.rod && (
        <AlgorithmPanel
          inspect={inspect}
          segIdx={inspectSeg}
          totalSegs={snapshot.rod.numSegs}
          onSegChange={setInspectSeg}
        />
      )}
      <div style={{
        position: 'absolute',
        bottom: 12,
        left: 12,
        padding: '8px 12px',
        background: 'rgba(20,20,30,0.7)',
        color: '#aab',
        borderRadius: 4,
        fontSize: 11,
        fontFamily: 'ui-monospace, monospace',
        maxWidth: 380,
        pointerEvents: 'none',
      }}>
        💡 ヒント: ロッドらしさは <b>k_bt / k_ss 比率</b> で決まる（5〜30推奨）。
        この比率が小さいと「鎖」、大きいと「剛体的なロッド」。
        XPBD/DER は剛性高で反復不足だと爆発、Stable は少iter・大dtでも安定。
        damping は 0.998 程度（自然な減衰）。
      </div>
    </div>
  )
}
