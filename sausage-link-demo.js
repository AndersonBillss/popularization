import * as THREE from 'https://cdn.jsdelivr.net/npm/three@0.170.0/build/three.module.js';
import initJolt from 'https://unpkg.com/jolt-physics@1.1.1/dist/jolt-physics.wasm-compat.js';

const CONFIG = Object.freeze({ gravity: 9.8, jointDamping: 0.18, segments: 18, tipMaxPull: 7.0, linkFollowSpeed: 12 });
const $ = id => document.getElementById(id);
const host = $('rod-view');
const grabRadius = 0.30;
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setClearColor(0xe9efe7);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
host.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe9efe7);
scene.fog = new THREE.Fog(0xe9efe7, 18, 42);
const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 100);
camera.position.set(6.4, 6.2, 13.5);
camera.lookAt(0, 1.25, 0);
camera.position.y = 6.8;
camera.zoom = 2.50;
camera.updateProjectionMatrix();
scene.add(new THREE.HemisphereLight(0xf3f7ed, 0x899985, 1.6));
const key = new THREE.DirectionalLight(0xffffff, 2.3); key.position.set(-3, 8, 5); scene.add(key);
const rim = new THREE.DirectionalLight(0xb6c68f, 1.6); rim.position.set(4, 3, -6); scene.add(rim);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.MeshStandardMaterial({ color: 0xf6f8f3, roughness: 0.94 }));
floor.rotation.x = -Math.PI / 2; floor.position.y = -0.28; scene.add(floor);
const grid = new THREE.GridHelper(16, 32, 0xb4c5ae, 0xd7e0d2); grid.position.y = -0.265; scene.add(grid);
const anchor = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.17, 0.46), new THREE.MeshStandardMaterial({ color: 0xb6c68f, roughness: 0.48 }));
anchor.position.set(0, 4.02, 0); scene.add(anchor);
const anchorStem = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.22, 12), new THREE.MeshStandardMaterial({ color: 0x3e6b50 }));
anchorStem.position.set(0, 3.84, 0); scene.add(anchorStem);

let Jolt, jolt, system, bodyInterface, dragPosition, dragRotation;
let rod = [], joints = [], staticBodies = [], rodMaterial = null;
let running = true, accumulator = 0;
let dragBody = null, dragIndex = -1;
const dragOffset = new THREE.Vector3(), dragTarget = new THREE.Vector3(), dragStart = new THREE.Vector3();
const dragPlane = new THREE.Plane(), pointerRay = new THREE.Raycaster(), pointerNdc = new THREE.Vector2();
const L_STATIC = 0, L_MOVING = 1;

function setupLayers(settings) {
  const pair = new Jolt.ObjectLayerPairFilterTable(2);
  pair.EnableCollision(L_STATIC, L_MOVING); pair.EnableCollision(L_MOVING, L_MOVING);
  const bp0 = new Jolt.BroadPhaseLayer(0), bp1 = new Jolt.BroadPhaseLayer(1);
  const bpi = new Jolt.BroadPhaseLayerInterfaceTable(2, 2);
  bpi.MapObjectToBroadPhaseLayer(L_STATIC, bp0); bpi.MapObjectToBroadPhaseLayer(L_MOVING, bp1);
  settings.mObjectLayerPairFilter = pair; settings.mBroadPhaseLayerInterface = bpi;
  settings.mObjectVsBroadPhaseLayerFilter = new Jolt.ObjectVsBroadPhaseLayerFilterTable(bpi, 2, pair, 2);
}
function setJointDamping() {
  for (const item of rod) {
    const properties = item.body.GetMotionProperties();
    properties.SetLinearDamping(CONFIG.jointDamping);
    properties.SetAngularDamping(CONFIG.jointDamping);
  }
}
function addBody(shape, position, motion, layer) {
  const settings = new Jolt.BodyCreationSettings(shape, new Jolt.RVec3(...position), Jolt.Quat.prototype.sIdentity(), motion, layer);
  if (motion === Jolt.EMotionType_Dynamic) {
    settings.mMotionQuality = Jolt.EMotionQuality_LinearCast;
    settings.mCollideKinematicVsNonDynamic = true;
  }
  const body = bodyInterface.CreateBody(settings);
  Jolt.destroy(settings);
  bodyInterface.AddBody(body.GetID(), Jolt.EActivation_Activate);
  return body;
}
function finishDrag() {
  if (!dragBody) return;
  const body = dragBody;
  dragBody = null; dragIndex = -1;
  bodyInterface.SetMotionType(body.GetID(), Jolt.EMotionType_Dynamic, Jolt.EActivation_Activate);
  bodyInterface.ActivateBody(body.GetID());
  renderer.domElement.style.cursor = '';
}
function clearRod() {
  if (dragBody) finishDrag();
  for (const constraint of joints) system.RemoveConstraint(constraint);
  joints = [];
  for (const item of rod) {
    bodyInterface.RemoveBody(item.body.GetID()); bodyInterface.DestroyBody(item.body.GetID());
    scene.remove(item.mesh); item.mesh.geometry.dispose();
  }
  rod = [];
  if (rodMaterial) { rodMaterial.dispose(); rodMaterial = null; }
  for (const body of staticBodies) {
    bodyInterface.RemoveBody(body.GetID()); bodyInterface.DestroyBody(body.GetID());
  }
  staticBodies = [];
}
function buildRod() {
  if (rod.length) clearRod();
  const n = CONFIG.segments, length = 3.8, spacing = length / n, radius = 0.075;
  const halfCylinder = (spacing - 2 * radius) * 0.5;
  const fixed = addBody(new Jolt.SphereShape(0.09, null), [0, 4, 0], Jolt.EMotionType_Static, L_STATIC);
  staticBodies.push(fixed);
  rodMaterial = new THREE.MeshStandardMaterial({ color: 0x567b52, metalness: 0.04, roughness: 0.38 });
  for (let i = 0; i < n; i++) {
    const y = 4 - spacing * (i + 0.5);
    const body = addBody(new Jolt.CapsuleShape(halfCylinder, radius, null), [0, y, 0], Jolt.EMotionType_Dynamic, L_MOVING);
    body.SetFriction(0.72); body.SetRestitution(0.05);
    const mesh = new THREE.Mesh(new THREE.CapsuleGeometry(radius, 2 * halfCylinder, 8, 14), rodMaterial);
    mesh.position.set(0, y, 0); scene.add(mesh); rod.push({ body, mesh, halfCylinder });
    const previous = i === 0 ? fixed : rod[i - 1].body;
    const config = new Jolt.PointConstraintSettings();
    config.mSpace = Jolt.EConstraintSpace_LocalToBody;
    config.mPoint1 = new Jolt.RVec3(0, i === 0 ? 0 : -spacing * 0.5, 0);
    config.mPoint2 = new Jolt.RVec3(0, spacing * 0.5, 0);
    const constraint = config.Create(previous, body);
    system.AddConstraint(constraint); joints.push(constraint); Jolt.destroy(config);
  }
  const base = addBody(new Jolt.BoxShape(new Jolt.Vec3(0.55, 0.08, 0.55), 0.02, null), [0, 4.1, 0], Jolt.EMotionType_Static, L_STATIC);
  base.SetFriction(0.8); staticBodies.push(base);
  setJointDamping(); accumulator = 0;
}
function resize() {
  const width = Math.max(1, host.clientWidth), height = Math.max(1, host.clientHeight);
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(host);
resize();
const clock = new THREE.Clock();
function update() {
  requestAnimationFrame(update);
  const dt = Math.min(clock.getDelta(), 0.04);
  if (running) {
    accumulator += dt;
    while (accumulator >= 1 / 60) {
      if (dragBody) {
        bodyInterface.GetPositionAndRotation(dragBody.GetID(), dragPosition, dragRotation);
        const current = new THREE.Vector3(dragPosition.GetX(), dragPosition.GetY(), dragPosition.GetZ());
        const delta = dragTarget.clone().sub(current), maxStep = CONFIG.linkFollowSpeed / 60;
        if (delta.length() > maxStep) delta.setLength(maxStep);
        const target = new Jolt.RVec3(current.x + delta.x, current.y + delta.y, current.z + delta.z);
        bodyInterface.MoveKinematic(dragBody.GetID(), target, dragRotation, 1 / 60); Jolt.destroy(target);
      }
      for (let i = 0; i < rod.length; i++) {
        if (rod[i].body === dragBody) continue;
        const q = rod[i].mesh.quaternion;
        const x = 2 * (q.x * q.y - q.w * q.z), y = 1 - 2 * (q.x * q.x + q.z * q.z), z = 2 * (q.y * q.z + q.w * q.x);
        let tx = 0, ty = -1, tz = 0;
        if (i > 0) {
          const previous = rod[i - 1].mesh.quaternion;
          tx = 2 * (previous.x * previous.y - previous.w * previous.z);
          ty = 1 - 2 * (previous.x * previous.x + previous.z * previous.z);
          tz = 2 * (previous.y * previous.z + previous.w * previous.x);
        }
        const torque = new Jolt.Vec3((y * tz - z * ty) * 1.4, (z * tx - x * tz) * 1.4, (x * ty - y * tx) * 1.4);
        rod[i].body.AddTorque(torque); Jolt.destroy(torque);
      }
      jolt.Step(1 / 60, 1); accumulator -= 1 / 60;
    }
  }
  for (const item of rod) {
    bodyInterface.GetPositionAndRotation(item.body.GetID(), dragPosition, dragRotation);
    item.mesh.position.set(dragPosition.GetX(), dragPosition.GetY(), dragPosition.GetZ());
    item.mesh.quaternion.set(dragRotation.GetX(), dragRotation.GetY(), dragRotation.GetZ(), dragRotation.GetW());
  }
  renderer.render(scene, camera);
}
function updatePointer(event) {
  const rect = renderer.domElement.getBoundingClientRect();
  pointerNdc.set(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1);
  pointerRay.setFromCamera(pointerNdc, camera);
}
function pickRodLink() {
  let selected = null;
  let nearestDistanceSq = grabRadius * grabRadius;
  const pointOnRay = new THREE.Vector3();
  for (const item of rod) {
    const axis = new THREE.Vector3(0, 1, 0).applyQuaternion(item.mesh.quaternion).normalize();
    const start = item.mesh.position.clone().addScaledVector(axis, -item.halfCylinder);
    const end = item.mesh.position.clone().addScaledVector(axis, item.halfCylinder);
    const pointOnSegment = new THREE.Vector3();
    const distanceSq = pointerRay.ray.distanceSqToSegment(start, end, pointOnRay, pointOnSegment);
    if (distanceSq < nearestDistanceSq) {
      nearestDistanceSq = distanceSq;
      selected = { mesh: item.mesh, point: pointOnSegment.clone() };
    }
  }
  return selected;
}
renderer.domElement.addEventListener('pointerdown', event => {
  if (event.button !== 0) return;
  updatePointer(event);
  const hit = pickRodLink();
  if (!hit) return;
  dragIndex = rod.findIndex(item => item.mesh === hit.mesh);
  dragBody = dragIndex >= 0 ? rod[dragIndex].body : null;
  if (!dragBody) return;
  bodyInterface.GetPositionAndRotation(dragBody.GetID(), dragPosition, dragRotation);
  dragOffset.set(dragPosition.GetX() - hit.point.x, dragPosition.GetY() - hit.point.y, dragPosition.GetZ() - hit.point.z);
  const normal = camera.getWorldDirection(new THREE.Vector3());
  dragPlane.setFromNormalAndCoplanarPoint(normal, hit.point);
  dragTarget.set(dragPosition.GetX(), dragPosition.GetY(), dragPosition.GetZ()); dragStart.copy(dragTarget);
  bodyInterface.SetMotionType(dragBody.GetID(), Jolt.EMotionType_Kinematic, Jolt.EActivation_Activate);
  renderer.domElement.style.cursor = 'grabbing'; renderer.domElement.setPointerCapture(event.pointerId);
  event.preventDefault();
}, true);
renderer.domElement.addEventListener('pointermove', event => {
  updatePointer(event);
  if (!dragBody) {
    renderer.domElement.style.cursor = pickRodLink() ? 'grab' : '';
    return;
  }
  const point = pointerRay.ray.intersectPlane(dragPlane, new THREE.Vector3());
  if (!point) return;
  const progress = rod.length > 1 ? dragIndex / (rod.length - 1) : 1;
  const reach = CONFIG.tipMaxPull * (0.1 + 0.9 * progress);
  const offset = point.add(dragOffset).sub(dragStart);
  if (offset.length() > reach) offset.setLength(reach);
  dragTarget.copy(dragStart).add(offset); dragTarget.y = Math.max(dragTarget.y, -0.01);
  if (!running) {
    const position = new Jolt.RVec3(dragTarget.x, dragTarget.y, dragTarget.z);
    bodyInterface.SetPosition(dragBody.GetID(), position, Jolt.EActivation_Activate); Jolt.destroy(position);
  }
});
renderer.domElement.addEventListener('pointerup', finishDrag);
renderer.domElement.addEventListener('pointercancel', finishDrag);
window.addEventListener('blur', finishDrag);
$('rod-pause').onclick = () => {
  running = !running;
  $('rod-pause').textContent = running ? 'Pause' : 'Resume';
  $('rod-state').textContent = running ? 'Simulation running' : 'Simulation paused';
};
$('rod-reset').onclick = buildRod;
try {
  Jolt = await initJolt();
  dragPosition = new Jolt.RVec3(0, 0, 0); dragRotation = new Jolt.Quat(0, 0, 0, 1);
  const settings = new Jolt.JoltSettings(); settings.mMaxWorkerThreads = 2;
  settings.mGravity = new Jolt.Vec3(0, -CONFIG.gravity, 0); setupLayers(settings);
  jolt = new Jolt.JoltInterface(settings); Jolt.destroy(settings);
  system = jolt.GetPhysicsSystem(); bodyInterface = system.GetBodyInterface();
  const solverSettings = system.GetPhysicsSettings(); solverSettings.mNumPositionSteps = 10; solverSettings.mNumVelocitySteps = 8;
  system.SetPhysicsSettings(solverSettings);
  const ground = addBody(new Jolt.BoxShape(new Jolt.Vec3(25, 0.1, 25), 0.02, null), [0, -0.38, 0], Jolt.EMotionType_Static, L_STATIC);
  ground.SetFriction(0.8); buildRod(); $('rod-loading').style.display = 'none'; update();
} catch (error) {
  $('rod-loading').style.display = 'none'; $('rod-error').style.display = 'block';
  $('rod-error').textContent = `Could not start the physics engine: ${error.message}`;
  console.error(error);
}
