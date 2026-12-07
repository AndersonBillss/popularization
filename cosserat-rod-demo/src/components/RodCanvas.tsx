// Three.js でロッドを描画
// 線分 + 頂点球。固定頂点は赤、その他は白〜青のグラデーション

import { useEffect, useMemo, useRef } from 'react'
import { useFrame } from '@react-three/fiber'
import * as THREE from 'three'
import { RodState } from '../physics/types'

export function RodMesh({ rod }: { rod: RodState }) {
  const lineRef = useRef<THREE.LineSegments>(null)
  const pointsRef = useRef<THREE.Points>(null)

  const lineGeom = useMemo(() => {
    const g = new THREE.BufferGeometry()
    const positions = new Float32Array(rod.numSegs * 2 * 3)
    g.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    return g
  }, [rod])

  const pointGeom = useMemo(() => {
    const g = new THREE.BufferGeometry()
    const positions = new Float32Array(rod.numVerts * 3)
    const colors = new Float32Array(rod.numVerts * 3)
    for (let i = 0; i < rod.numVerts; i++) {
      const fixed = rod.fixed[i]
      colors[i * 3] = fixed ? 1 : 0.4
      colors[i * 3 + 1] = fixed ? 0.2 : 0.7
      colors[i * 3 + 2] = fixed ? 0.2 : 1.0
    }
    g.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    g.setAttribute('color', new THREE.BufferAttribute(colors, 3))
    return g
  }, [rod])

  useFrame(() => {
    if (!rod) return
    // 線分
    const lp = lineGeom.attributes.position.array as Float32Array
    for (let s = 0; s < rod.numSegs; s++) {
      const a = rod.segments[s * 2]
      const b = rod.segments[s * 2 + 1]
      lp[s * 6] = rod.positions[a * 3]
      lp[s * 6 + 1] = rod.positions[a * 3 + 1]
      lp[s * 6 + 2] = rod.positions[a * 3 + 2]
      lp[s * 6 + 3] = rod.positions[b * 3]
      lp[s * 6 + 4] = rod.positions[b * 3 + 1]
      lp[s * 6 + 5] = rod.positions[b * 3 + 2]
    }
    lineGeom.attributes.position.needsUpdate = true
    lineGeom.computeBoundingSphere()
    // 頂点
    const pp = pointGeom.attributes.position.array as Float32Array
    for (let i = 0; i < rod.numVerts; i++) {
      pp[i * 3] = rod.positions[i * 3]
      pp[i * 3 + 1] = rod.positions[i * 3 + 1]
      pp[i * 3 + 2] = rod.positions[i * 3 + 2]
    }
    pointGeom.attributes.position.needsUpdate = true
    pointGeom.computeBoundingSphere()
  })

  return (
    <>
      <lineSegments ref={lineRef} geometry={lineGeom}>
        <lineBasicMaterial color="#88ccff" linewidth={2} />
      </lineSegments>
      <points ref={pointsRef} geometry={pointGeom}>
        <pointsMaterial size={0.025} vertexColors sizeAttenuation />
      </points>
    </>
  )
}
