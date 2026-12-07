// メトリクス表示パネル: FPS / 1ステップ計算時間 / 単位四元数制約誤差 / 爆発フラグ

import { SimSnapshot } from '../hooks/useSimulation'

export function MetricsPanel({ snapshot, solver }: { snapshot: SimSnapshot; solver: string }) {
  const { stats, fps, exploded } = snapshot
  const errStr = !Number.isFinite(stats.unitConstraintErr)
    ? 'NaN'
    : stats.unitConstraintErr.toExponential(3)
  return (
    <div style={{
      position: 'absolute',
      top: 12,
      left: 12,
      padding: '10px 14px',
      background: 'rgba(20, 20, 30, 0.85)',
      color: '#dde',
      borderRadius: 6,
      fontFamily: 'ui-monospace, SFMono-Regular, monospace',
      fontSize: 12,
      lineHeight: 1.6,
      minWidth: 220,
      pointerEvents: 'none',
      zIndex: 10,
    }}>
      <div style={{ fontWeight: 'bold', marginBottom: 6, fontSize: 13 }}>
        Solver: <span style={{ color: '#7df' }}>{solver}</span>
      </div>
      <div>FPS: <b style={{ color: fps < 30 ? '#fa5' : '#9f9' }}>{fps.toFixed(1)}</b></div>
      <div>Frame time: <b>{(1000 / Math.max(fps, 0.01)).toFixed(2)}</b> ms (= 1000/FPS)</div>
      <div>Step time: <b>{stats.solveMs.toFixed(2)}</b> ms (物理計算のみ)</div>
      <div>Iterations: <b>{stats.iterations}</b></div>
      <div>|q|−1 RMSE: <b style={{ color: stats.unitConstraintErr > 0.01 ? '#f66' : '#9f9' }}>{errStr}</b></div>
      {exploded && (
        <div style={{ color: '#f44', fontWeight: 'bold', marginTop: 6 }}>
          ⚠ DIVERGED — reset推奨
        </div>
      )}
    </div>
  )
}
