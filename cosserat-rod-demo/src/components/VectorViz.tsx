// 選択セグメントに対して v ベクトル / b ベクトル / d3 を 3D 矢印で表示
// Three.js の ArrowHelper を React で使うラッパ

import { useMemo, useRef } from 'react'
import { useFrame } from '@react-three/fiber'
import * as THREE from 'three'
import { Html } from '@react-three/drei'
import { InspectResult } from '../physics/stableCosserat'

export function VectorViz({ inspect }: { inspect: InspectResult | null }) {
  const groupRef = useRef<THREE.Group>(null)

  // 矢印を一度だけ作って各フレームで姿勢/長さを書き換える
  const arrows = useMemo(() => {
    const mk = (color: number) => new THREE.ArrowHelper(
      new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0),
      0.001, color, 0.04, 0.025,
    )
    return {
      v:  mk(0xff8844),  // ストレッチ寄与 (オレンジ)
      b:  mk(0x44aaff),  // 曲げねじり寄与 (青)
      d3: mk(0xffffff),  // セグメント向き d3(q) (白)
      actual: mk(0x88ff88), // 実測方向 (緑)
    }
  }, [])

  useFrame(() => {
    if (!inspect || !groupRef.current) {
      Object.values(arrows).forEach(a => a.visible = false)
      return
    }
    Object.values(arrows).forEach(a => a.visible = true)

    const mid = new THREE.Vector3(...inspect.midpoint)

    // v ベクトル: スケールを正規化して見やすく
    const vScale = 0.15
    const vLen = Math.min(inspect.vMag * vScale / Math.max(inspect.k_ss, 1) * 100, 0.4)
    const vDir = new THREE.Vector3(...inspect.v).normalize()
    arrows.v.position.copy(mid)
    arrows.v.setDirection(vDir)
    arrows.v.setLength(Math.max(vLen, 0.05), 0.04, 0.025)

    // b ベクトル: 4Dなので xyz 部分だけを表示
    const bxyz = new THREE.Vector3(inspect.b[0], inspect.b[1], inspect.b[2])
    const bScale = 0.15
    const bLen = Math.min(inspect.bMag * bScale / Math.max(inspect.k_bt, 1) * 100, 0.4)
    arrows.b.position.copy(mid)
    if (bxyz.lengthSq() > 1e-12) {
      arrows.b.setDirection(bxyz.normalize())
      arrows.b.setLength(Math.max(bLen, 0.05), 0.04, 0.025)
    } else {
      arrows.b.visible = false
    }

    // d3: セグメント方向 (現在のq から計算)
    arrows.d3.position.copy(mid)
    arrows.d3.setDirection(new THREE.Vector3(...inspect.d3).normalize())
    arrows.d3.setLength(0.18, 0.03, 0.018)

    // 実測方向 (緑)
    arrows.actual.position.copy(mid)
    arrows.actual.setDirection(new THREE.Vector3(...inspect.segDirActual).normalize())
    arrows.actual.setLength(0.22, 0.035, 0.02)
  })

  if (!inspect) return null
  return (
    <group ref={groupRef}>
      <primitive object={arrows.v} />
      <primitive object={arrows.b} />
      <primitive object={arrows.d3} />
      <primitive object={arrows.actual} />
      <Html
        position={inspect.midpoint}
        style={{
          pointerEvents: 'none',
          color: '#fff',
          fontSize: 10,
          fontFamily: 'ui-monospace, monospace',
          background: 'rgba(0,0,0,0.6)',
          padding: '2px 5px',
          borderRadius: 3,
          transform: 'translate(8px, -50%)',
          whiteSpace: 'nowrap',
        }}
      >
        seg #{inspect.segIdx}
      </Html>
      <LegendHelper inspect={inspect} />
    </group>
  )
}

// 凡例: 画面の固定位置でなく、シーン内に小さい説明球を置く方式
function LegendHelper({ inspect }: { inspect: InspectResult }) {
  return (
    <Html
      position={[inspect.midpoint[0], inspect.midpoint[1] + 0.32, inspect.midpoint[2]]}
      style={{
        pointerEvents: 'none',
        color: '#dde',
        fontSize: 10,
        fontFamily: 'ui-monospace, monospace',
        background: 'rgba(20,20,30,0.85)',
        padding: '4px 6px',
        borderRadius: 4,
        transform: 'translate(-50%, -100%)',
        whiteSpace: 'nowrap',
        lineHeight: 1.4,
        border: '1px solid #334',
      }}
    >
      <div><span style={{ color: '#ff8844' }}>━</span> v (stretch torque)</div>
      <div><span style={{ color: '#44aaff' }}>━</span> b (bending torque, xyz)</div>
      <div><span style={{ color: '#ffffff' }}>━</span> d3(q) = current q-axis</div>
      <div><span style={{ color: '#88ff88' }}>━</span> actual segment dir</div>
    </Html>
  )
}
