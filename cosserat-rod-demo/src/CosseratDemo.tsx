import { useEffect, useMemo, useRef, useState } from 'react'
import type { MutableRefObject } from 'react'
import { Canvas, useFrame, useThree } from '@react-three/fiber'
import { Grid } from '@react-three/drei'
import * as THREE from 'three'
import { buildScenario } from './physics/scenarios'
import { stepStableCosserat } from './physics/stableCosserat'
import type { RodState, StepStats } from './physics/types'

const FIXED_DT = 1 / 120
const ROD_SCALE = 4
const GRAB_RADIUS = 0.30

interface DragState {
  rod: RodState
  vertex: number
  wasFixed: number
  start: THREE.Vector3
  target: THREE.Vector3
  offset: THREE.Vector3
  plane: THREE.Plane
  maxReach: number
}

interface Metrics {
  time: number
  fps: number
  solveMs: number
  steps: number
}

interface SimulationProps {
  rod: RodState
  dragRef: MutableRefObject<DragState | null>
  paused: boolean
  gravity: number
  kss: number
  kbt: number
  iterations: number
  damping: number
  wind: boolean
  windStrength: number
  followSpeed: number
  onMetrics: (metrics: Metrics) => void
  onFault: (message: string) => void
}

function Simulation({ rod, dragRef, paused, gravity, kss, kbt, iterations, damping, wind, windStrength, followSpeed, onMetrics, onFault }: SimulationProps) {
  const accumulator = useRef(0)
  const simTime = useRef(0)
  const reportTime = useRef(0)
  const gustClock = useRef(0)
  const lastStats = useRef<StepStats>({ solveMs: 0, unitConstraintErr: 0, iterations })
  const frameTimes = useRef<number[]>([])

  useFrame((_, frameDt) => {
    const clampedDt = Math.min(frameDt, 0.05)
    frameTimes.current.push(clampedDt)
    if (frameTimes.current.length > 30) frameTimes.current.shift()
    if (!paused) {
      accumulator.current = Math.min(accumulator.current + clampedDt, FIXED_DT * 8)
      rod.k_ss = kss
      rod.k_bt = kbt
      let substeps = 0
      try {
        while (accumulator.current >= FIXED_DT && substeps < 8) {
          const drag = dragRef.current
          if (drag?.rod === rod) {
            const i = drag.vertex * 3
            const dx = drag.target.x - rod.positions[i]
            const dy = drag.target.y - rod.positions[i + 1]
            const dz = drag.target.z - rod.positions[i + 2]
            const distance = Math.hypot(dx, dy, dz)
            const stepDistance = Math.min(distance, followSpeed * FIXED_DT)
            if (distance > 1e-8) {
              rod.positions[i] += dx / distance * stepDistance
              rod.positions[i + 1] += dy / distance * stepDistance
              rod.positions[i + 2] += dz / distance * stepDistance
            }
          }
          gustClock.current += FIXED_DT
          const gust = wind ? windStrength * (0.5 + 0.5 * Math.sin(gustClock.current * 1.7)) : 0
          rod.gravity = [gust, -gravity, 0]
          lastStats.current = stepStableCosserat(rod, FIXED_DT, iterations, damping)
          simTime.current += FIXED_DT
          accumulator.current -= FIXED_DT
          substeps++
        }
      } catch (error) {
        onFault(error instanceof Error ? error.message : 'The solver stopped unexpectedly.')
      }
    }

    reportTime.current += clampedDt
    if (reportTime.current >= 0.2) {
      reportTime.current = 0
      const mean = frameTimes.current.reduce((sum, value) => sum + value, 0) / Math.max(1, frameTimes.current.length)
      onMetrics({ time: simTime.current, fps: 1 / Math.max(mean, 0.001), solveMs: lastStats.current.solveMs, steps: rod.numSegs })
    }
  })

  return null
}

function RodInstances({
  rod, dragRef, orbitRef, maxPull, onDragChange,
}: {
  rod: RodState
  dragRef: MutableRefObject<DragState | null>
  orbitRef: MutableRefObject<any>
  maxPull: number
  onDragChange: (active: boolean) => void
}) {
  const meshRef = useRef<THREE.InstancedMesh>(null)
  const dummy = useMemo(() => new THREE.Object3D(), [])
  const raycaster = useMemo(() => new THREE.Raycaster(), [])
  const ndc = useMemo(() => new THREE.Vector2(), [])
  const yAxis = useMemo(() => new THREE.Vector3(0, 1, 0), [])
  const { camera, gl } = useThree()

  useEffect(() => {
    const mesh = meshRef.current
    if (!mesh) return
    const color = new THREE.Color()
    for (let s = 0; s < rod.numSegs; s++) {
      const t = s / Math.max(1, rod.numSegs - 1)
      color.setHSL(0.34 - t * 0.02, 0.34, 0.55 - t * 0.07)
      mesh.setColorAt(s, color)
    }
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true
  }, [rod])

  useFrame(() => {
    const mesh = meshRef.current
    if (!mesh) return
    const p = rod.positions
    for (let s = 0; s < rod.numSegs; s++) {
      const a = rod.segments[s * 2] * 3
      const b = rod.segments[s * 2 + 1] * 3
      const ax = p[a], ay = p[a + 1], az = p[a + 2]
      const bx = p[b], by = p[b + 1], bz = p[b + 2]
      const dx = bx - ax, dy = by - ay, dz = bz - az
      const length = Math.hypot(dx, dy, dz)
      dummy.position.set((ax + bx) * 0.5, (ay + by) * 0.5, (az + bz) * 0.5)
      dummy.quaternion.setFromUnitVectors(yAxis, new THREE.Vector3(dx, dy, dz).normalize())
      dummy.scale.set(1, length, 1)
      dummy.updateMatrix()
      mesh.setMatrixAt(s, dummy.matrix)
    }
    mesh.instanceMatrix.needsUpdate = true
  })

  useEffect(() => {
    const canvas = gl.domElement
    const getRay = (event: PointerEvent) => {
      const rect = canvas.getBoundingClientRect()
      ndc.set(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1)
      raycaster.setFromCamera(ndc, camera)
    }
    const finish = () => {
      const active = dragRef.current
      if (!active) return
      active.rod.fixed[active.vertex] = active.wasFixed
      dragRef.current = null
      orbitRef.current && (orbitRef.current.enabled = true)
      canvas.style.cursor = ''
      onDragChange(false)
    }
    const down = (event: PointerEvent) => {
      if (event.button !== 0 || dragRef.current || !meshRef.current) return
      getRay(event)
      let seg = -1
      let bestDistanceSq = GRAB_RADIUS * GRAB_RADIUS
      let hitPoint: THREE.Vector3 | null = null
      const onRay = new THREE.Vector3()
      const onSegment = new THREE.Vector3()
      for (let candidate = 0; candidate < rod.numSegs; candidate++) {
        const a = rod.segments[candidate * 2] * 3
        const b = rod.segments[candidate * 2 + 1] * 3
        const start = new THREE.Vector3(rod.positions[a], rod.positions[a + 1], rod.positions[a + 2])
        const end = new THREE.Vector3(rod.positions[b], rod.positions[b + 1], rod.positions[b + 2])
        const distanceSq = raycaster.ray.distanceSqToSegment(start, end, onRay, onSegment)
        if (distanceSq < bestDistanceSq) {
          bestDistanceSq = distanceSq
          seg = candidate
          hitPoint = onSegment.clone()
        }
      }
      if (seg < 0 || !hitPoint) return
      const va = rod.segments[seg * 2], vb = rod.segments[seg * 2 + 1]
      const pa = new THREE.Vector3(rod.positions[va * 3], rod.positions[va * 3 + 1], rod.positions[va * 3 + 2])
      const pb = new THREE.Vector3(rod.positions[vb * 3], rod.positions[vb * 3 + 1], rod.positions[vb * 3 + 2])
      let vertex = pa.distanceToSquared(hitPoint) <= pb.distanceToSquared(hitPoint) ? va : vb
      if (rod.fixed[vertex]) vertex = vertex === va ? vb : va
      if (rod.fixed[vertex]) return

      const start = new THREE.Vector3(rod.positions[vertex * 3], rod.positions[vertex * 3 + 1], rod.positions[vertex * 3 + 2])
      const normal = camera.getWorldDirection(new THREE.Vector3())
      const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(normal, hitPoint)
      const progress = vertex / Math.max(1, rod.numVerts - 1)
      const maxReach = maxPull * (0.1 + 0.9 * progress)
      dragRef.current = {
        rod, vertex, wasFixed: rod.fixed[vertex], start, target: start.clone(),
        offset: start.clone().sub(hitPoint), plane, maxReach,
      }
      rod.fixed[vertex] = 1
      orbitRef.current && (orbitRef.current.enabled = false)
      canvas.style.cursor = 'grabbing'
      canvas.setPointerCapture(event.pointerId)
      event.preventDefault()
      event.stopImmediatePropagation()
      onDragChange(true)
    }
    const move = (event: PointerEvent) => {
      const drag = dragRef.current
      if (!drag || drag.rod !== rod) return
      getRay(event)
      const point = raycaster.ray.intersectPlane(drag.plane, new THREE.Vector3())
      if (!point) return
      const desired = point.add(drag.offset)
      const delta = desired.sub(drag.start)
      if (delta.length() > drag.maxReach) delta.setLength(drag.maxReach)
      drag.target.copy(drag.start).add(delta)
      event.preventDefault()
    }
    canvas.addEventListener('pointerdown', down, true)
    window.addEventListener('pointermove', move)
    window.addEventListener('pointerup', finish)
    window.addEventListener('pointercancel', finish)
    return () => {
      canvas.removeEventListener('pointerdown', down, true)
      window.removeEventListener('pointermove', move)
      window.removeEventListener('pointerup', finish)
      window.removeEventListener('pointercancel', finish)
      finish()
    }
  }, [camera, gl, dragRef, maxPull, ndc, onDragChange, orbitRef, raycaster, rod])

  return (
    <instancedMesh ref={meshRef} args={[undefined, undefined, rod.numSegs]} frustumCulled={false}>
      <cylinderGeometry args={[0.018, 0.018, 1, 12, 1]} />
      <meshStandardMaterial roughness={0.32} metalness={0.16} vertexColors />
    </instancedMesh>
  )
}

function TipWeight({ rod, visible }: { rod: RodState; visible: boolean }) {
  const ref = useRef<THREE.Mesh>(null)
  useFrame(() => {
    if (!visible || !ref.current) return
    const i = (rod.numVerts - 1) * 3
    ref.current.position.set(rod.positions[i], rod.positions[i + 1], rod.positions[i + 2])
  })
  if (!visible) return null
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[0.075, 20, 14]} />
      <meshStandardMaterial color="#d99351" metalness={0.72} roughness={0.3} />
    </mesh>
  )
}

function Stage({ rod, simulation, dragRef, orbitRef, maxPull, onDragChange }: {
  rod: RodState
  simulation: Omit<SimulationProps, 'rod' | 'dragRef'>
  dragRef: MutableRefObject<DragState | null>
  orbitRef: MutableRefObject<any>
  maxPull: number
  onDragChange: (active: boolean) => void
}) {
  return (
    <>
      <color attach="background" args={['#e9efe7']} />
      <fog attach="fog" args={['#e9efe7', 10, 30]} />
      <hemisphereLight args={[0xf4f7ef, 0x8b9d88, 1.5]} />
      <directionalLight position={[-3, 7, 5]} intensity={2.4} color={0xffffff} />
      <directionalLight position={[4, 3, -6]} intensity={1.3} color={0x6b986f} />
      <mesh rotation-x={-Math.PI / 2} position={[0, -1.45, 0]}>
        <planeGeometry args={[40, 40]} />
        <meshStandardMaterial color="#f2f5ef" roughness={0.94} />
      </mesh>
      <Grid args={[12, 12]} cellColor="#d9e3d5" sectionColor="#b6c68f" position={[0, -1.43, 0]} fadeDistance={12} infiniteGrid />
      <mesh position={[0, 4.02, 0]}>
        <boxGeometry args={[0.46, 0.17, 0.46]} />
        <meshStandardMaterial color="#b6c68f" roughness={0.4} />
      </mesh>
      <mesh position={[0, 3.84, 0]}>
        <cylinderGeometry args={[0.025, 0.025, 0.22, 12]} />
        <meshStandardMaterial color="#b6c68f" roughness={0.45} />
      </mesh>
      <RodInstances rod={rod} dragRef={dragRef} orbitRef={orbitRef} maxPull={maxPull} onDragChange={onDragChange} />
      <Simulation {...simulation} rod={rod} dragRef={dragRef} />
    </>
  )
}

export default function CosseratDemo() {
  const segments = 20
  const gravity = 50.0
  const kss = 4.5e5
  const kbt = 1.6e-4
  const iterations = 6
  const damping = 0.998
  const maxPull = 7.0
  const followSpeed = 12.0
  const wind = false
  const windStrength = 3
  const tipWeight = false
  const [resetKey, setResetKey] = useState(0)
  const [paused, setPaused] = useState(false)
  const [dragging, setDragging] = useState(false)
  const [fault, setFault] = useState('')
  const dragRef = useRef<DragState | null>(null)
  const orbitRef = useRef<any>(null)

  const rod = useMemo(() => {
    const state = buildScenario({ name: 'cantilever', numSegmentsHint: segments, k_ss: kss, k_bt: kbt, gravity: [0, -gravity, 0] })
    for (let i = 0; i < state.numVerts; i++) {
      const x = state.positions[i * 3], y = state.positions[i * 3 + 1], z = state.positions[i * 3 + 2]
      const vx = state.velocities[i * 3], vy = state.velocities[i * 3 + 1], vz = state.velocities[i * 3 + 2]
      state.positions[i * 3] = y * ROD_SCALE
      state.positions[i * 3 + 1] = 4 - x * ROD_SCALE
      state.positions[i * 3 + 2] = z * ROD_SCALE
      state.velocities[i * 3] = vy * ROD_SCALE
      state.velocities[i * 3 + 1] = -vx * ROD_SCALE
      state.velocities[i * 3 + 2] = vz * ROD_SCALE
      state.masses[i] *= ROD_SCALE
    }
    const halfTurn = Math.SQRT1_2
    const sin = -halfTurn, cos = halfTurn
    for (let i = 0; i < state.numSegs; i++) {
      const j = i * 4
      const x = state.orientations[j], y = state.orientations[j + 1]
      const z = state.orientations[j + 2], w = state.orientations[j + 3]
      state.orientations[j] = cos * x - sin * y
      state.orientations[j + 1] = cos * y + sin * x
      state.orientations[j + 2] = cos * z + sin * w
      state.orientations[j + 3] = cos * w - sin * z
      const wx = state.angularVel[i * 3], wy = state.angularVel[i * 3 + 1], wz = state.angularVel[i * 3 + 2]
      state.angularVel[i * 3] = wy
      state.angularVel[i * 3 + 1] = -wx
      state.angularVel[i * 3 + 2] = wz
    }
    for (let i = 0; i < state.numSegs; i++) {
      state.restLengths[i] *= ROD_SCALE
      state.inertia[i] *= ROD_SCALE * ROD_SCALE * ROD_SCALE
    }
    state.gravity = [0, -gravity, 0]
    return state
  }, [resetKey])

  const faultHandler = (message: string) => { setFault(message); setPaused(true) }
  const simulation = {
    paused, gravity, kss, kbt, iterations, damping, wind, windStrength, followSpeed,
    onMetrics: () => {}, onFault: faultHandler,
  }

  return (
    <div className="cosserat-app">
      <aside className="side-panel">
        <div className="brand"><i className="brand-mark" /> COSSERAT ROD SIMULATION</div>
        <h1 className="title">Cosserat<br />rod</h1>
        <div className="solver-status"><i className="status-dot" />{fault ? 'Solver stopped' : paused ? 'Simulation paused' : dragging ? 'Link selected' : 'Simulation running'}</div>
        <div className="actions">
          <button className="primary" onClick={() => { setPaused(v => !v); setFault('') }}>{paused ? 'Resume' : 'Pause'}</button>
          <button onClick={() => { setPaused(false); setFault(''); setResetKey(v => v + 1) }}>Reset rod</button>
        </div>
        <div className="help"><b>Drag a link</b> to bend the rod.</div>
        <div className="side-spacer" />
        <div className="credit">Stable Cosserat Rods ? Hsu, Wang, Wu &amp; Yuksel<br /><a href="https://github.com/jerry060599/YarnBall" target="_blank" rel="noreferrer">Original implementation</a> ? <a href="https://creativecommons.org/licenses/by/4.0/" target="_blank" rel="noreferrer">CC BY 4.0</a></div>
      </aside>
      <main className="viewport">
        <div className="canvas-wrap">
          <Canvas dpr={[1, 1.75]} camera={{ position: [7.68, 6.8, 14.4], zoom: 2.5, fov: 38, near: 0.1, far: 100 }} onCreated={({ camera }) => camera.lookAt(0, 2, 0)}>
            <Stage rod={rod} dragRef={dragRef} orbitRef={orbitRef} maxPull={maxPull} onDragChange={setDragging} simulation={simulation} />
          </Canvas>
        </div>
        <div className="scene-head"><div className="scene-name">Cosserat beam ? 3D</div></div>
        <div className="legend"><span><i className="swatch" /> Cosserat centerline</span><span><i className="swatch fixed" /> fixed root</span></div>
      </main>
    </div>
  )
}
