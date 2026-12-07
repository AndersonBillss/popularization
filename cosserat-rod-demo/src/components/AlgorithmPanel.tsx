// アルゴリズム説明パネル
// 論文 Stable Cosserat Rods の Algorithm 2 を擬似コードで表示し、
// 選択中セグメントの (v, b, λ) ライブ値とともに各ステップを示す。
//
// solver='stable' のときのみ表示。

import { InspectResult } from '../physics/stableCosserat'

export function AlgorithmPanel({
  inspect, segIdx, totalSegs, onSegChange,
}: {
  inspect: InspectResult | null
  segIdx: number
  totalSegs: number
  onSegChange: (s: number) => void
}) {
  const fmt = (n: number, d = 3) => Number.isFinite(n) ? n.toExponential(d) : 'NaN'

  const ratio = inspect ? (inspect.bMag / Math.max(inspect.vMag, 1e-30)) : 0
  const ratioColor = ratio > 1 ? '#9f9' : (ratio < 0.2 ? '#f88' : '#ff9')
  const ratioMsg = ratio > 1 ? 'b > v: 剛体的 (ロッド)' : (ratio < 0.2 ? 'v >> b: 鎖化傾向' : '混在')

  return (
    <div style={{
      position: 'absolute',
      top: 12,
      right: 320,  // levaの左
      width: 380,
      maxHeight: 'calc(100vh - 24px)',
      overflowY: 'auto',
      padding: '12px 14px',
      background: 'rgba(20, 22, 32, 0.92)',
      color: '#dde',
      borderRadius: 6,
      fontFamily: 'ui-monospace, SFMono-Regular, monospace',
      fontSize: 11,
      lineHeight: 1.5,
      zIndex: 9,
      pointerEvents: 'auto',
      border: '1px solid #334',
    }}>
      <div style={{ fontSize: 13, fontWeight: 'bold', marginBottom: 8, color: '#7df' }}>
        Stable Cosserat Algorithm
      </div>

      <div style={{ marginBottom: 6 }}>
        <span>検査セグメント: </span>
        <input
          type="range"
          min={0}
          max={Math.max(0, totalSegs - 1)}
          value={segIdx}
          onChange={e => onSegChange(parseInt(e.target.value))}
          style={{ width: 180, verticalAlign: 'middle' }}
        />
        <span style={{ marginLeft: 8, color: '#fb7' }}>#{segIdx} / {totalSegs - 1}</span>
      </div>

      <div style={{ marginTop: 10, paddingTop: 8, borderTop: '1px solid #334' }}>
        <PseudoBlock title="(S1) 慣性予測">
{`y_i = x_i + dt·v_i + dt²·g`}
        </PseudoBlock>

        <PseudoBlock title="(S2.1) 位置更新 [VBD]">
{`for each vertex i:
  ∇G_i = m/dt² · (x_i - y_i)
       + Σ ±(k_ss/l) · C_ss
  H_i  = m/dt² + Σ k_ss/l²    (対角)
  x_i ← x_i - H_i⁻¹ · ∇G_i`}
        </PseudoBlock>

        <PseudoBlock title="(S2.2) 向き更新 [閉形式]" highlight>
{`for each segment s:
  v = -2·k_ss/l · (x_b - x_a)              ← 純粋四元数
  b = Σ k_bt · φ · q_other · q0_orient    ← 4D
       (自分が先頭→conj(q0), 末尾→q0)
  λ = |v| + |b|                            ← 近似 (Eq.22)
  q_new = normalize(v·b·e3 + λ·b)         ← Eq.18`}
        </PseudoBlock>

        <PseudoBlock title="(S3) 速度更新">
{`v_i = (x_new - x_old) / dt · damping`}
        </PseudoBlock>
      </div>

      {inspect && (
        <div style={{ marginTop: 10, paddingTop: 8, borderTop: '1px solid #334' }}>
          <div style={{ fontWeight: 'bold', marginBottom: 6, color: '#7df' }}>
            Live values (segment #{inspect.segIdx})
          </div>
          <div style={{ display: 'grid', gridTemplateColumns: '110px 1fr', gap: '2px 8px' }}>
            <span>|v|</span>          <b style={{ color: '#fdb' }}>{fmt(inspect.vMag, 4)}</b>
            <span>|b|</span>          <b style={{ color: '#bdf' }}>{fmt(inspect.bMag, 4)}</b>
            <span>λ = |v|+|b|</span>  <b>{fmt(inspect.lambda, 4)}</b>
            <span>|b|/|v|</span>      <b style={{ color: ratioColor }}>{ratio.toFixed(3)} ({ratioMsg})</b>
            <span>v vec</span>        <span>{inspect.v.map(x => x.toFixed(2)).join(', ')}</span>
            <span>b vec (xyz)</span>  <span>{inspect.b.slice(0, 3).map(x => x.toFixed(2)).join(', ')}</span>
            <span>b w (scalar)</span> <span>{inspect.b[3].toFixed(2)}</span>
            <span>d3(q)</span>        <span>{inspect.d3.map(x => x.toFixed(2)).join(', ')}</span>
            <span>seg dir 実測</span> <span>{inspect.segDirActual.map(x => x.toFixed(2)).join(', ')}</span>
            <span>隣接ペア数</span>   <b>{inspect.numNeighbors}</b>
            <span>k_ss / k_bt</span>  <span>{inspect.k_ss.toExponential(1)} / {inspect.k_bt.toExponential(1)}</span>
          </div>
          <div style={{ marginTop: 6, color: '#9aa', fontSize: 10 }}>
            💡 |b|/|v| が大きいほど「向きが休止姿勢に固定」=ロッド的、小さいほど「向きが幾何に追従」=鎖的
          </div>
        </div>
      )}

      <div style={{ marginTop: 10, paddingTop: 8, borderTop: '1px solid #334', fontSize: 10, color: '#89a' }}>
        詳細は <code>ALGORITHM.md</code> 参照<br />
        論文: Hsu et al. SIGGRAPH 2025
      </div>
    </div>
  )
}

function PseudoBlock({ title, children, highlight }: {
  title: string; children: string; highlight?: boolean
}) {
  return (
    <div style={{ marginBottom: 10 }}>
      <div style={{
        fontWeight: 'bold',
        color: highlight ? '#fdb' : '#9bd',
        fontSize: 11,
        marginBottom: 2,
      }}>{title}</div>
      <pre style={{
        margin: 0,
        padding: '6px 8px',
        background: highlight ? 'rgba(80, 60, 40, 0.4)' : 'rgba(40, 50, 70, 0.4)',
        borderRadius: 4,
        fontSize: 10.5,
        whiteSpace: 'pre-wrap',
        color: '#cde',
      }}>{children}</pre>
    </div>
  )
}
