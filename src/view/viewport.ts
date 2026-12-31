import {
  BufferGeometry, Color, Group, Line, LineDashedMaterial, Mesh, MeshBasicMaterial,
  NeutralToneMapping, PCFShadowMap, Scene, SphereGeometry, Vector3, WebGLRenderer,
} from 'three'
import { type Motion, STRIDE } from '../sim/physics.ts'
import { CameraRig } from './camera.ts'
import { Robot } from './robot.ts'
import { buildFloor } from './floor.ts'
import { lightStudio } from './studio.ts'

function trajectory(motion: Motion) {
  const { frames, touchdown, liftoff } = motion
  const group = new Group()
  const points = []
  for (let i = liftoff; i < touchdown; i += 4) points.push(new Vector3().fromArray(frames, i * STRIDE))
  points.push(new Vector3().fromArray(frames, touchdown * STRIDE))
  const line = new Line(new BufferGeometry().setFromPoints(points), new LineDashedMaterial({
    color: 0x46515a, depthTest: false, transparent: true, opacity: 0.9,
    dashSize: 0.022, gapSize: 0.014, toneMapped: false,
  }))
  line.computeLineDistances()
  line.renderOrder = 20
  group.add(line)
  const dot = new Mesh(new SphereGeometry(0.017, 24, 16), new MeshBasicMaterial({
    color: 0x20272b, depthTest: false, toneMapped: false, transparent: true,
  }))
  dot.renderOrder = 24
  const halo = new Mesh(new SphereGeometry(0.024, 24, 16), new MeshBasicMaterial({
    color: 0xffffff, depthTest: false, toneMapped: false, transparent: true,
  }))
  halo.renderOrder = 23
  dot.add(halo)
  for (const p of [points[0], points.at(-1)!, new Vector3().fromArray(frames, motion.apex * STRIDE)]) {
    const anchor = dot.clone()
    anchor.position.copy(p)
    anchor.scale.setScalar(0.58)
    group.add(anchor)
  }
  group.add(dot)
  group.visible = false
  function dispose() {
    for (const obj of [line, dot, halo]) {
      obj.geometry.dispose()
      obj.material.dispose()
    }
  }
  return {group, dot, dispose}
}

export class Viewport {
  renderer: WebGLRenderer
  private scene = new Scene()
  private robot: Robot
  private path: ReturnType<typeof trajectory>
  private motion: Motion
  private floor: ReturnType<typeof buildFloor>
  private lastTime = -1
  private canvas: HTMLCanvasElement
  rig: CameraRig

  constructor(canvas: HTMLCanvasElement, motion: Motion, robot: Robot, wake: () => void) {
    this.canvas = canvas
    this.motion = motion
    this.robot = robot
    const renderer = new WebGLRenderer({
      canvas, antialias: true, alpha: false, powerPreference: 'high-performance',
    })
    this.renderer = renderer
    renderer.setClearColor(new Color(0xe9e9e9))
    renderer.toneMapping = NeutralToneMapping
    renderer.toneMappingExposure = 1.03
    renderer.shadowMap.enabled = true
    renderer.shadowMap.type = PCFShadowMap
    renderer.shadowMap.autoUpdate = false

    this.rig = new CameraRig(canvas, motion, wake)
    lightStudio(this.scene, renderer)
    this.floor = buildFloor(this.scene, this.rig.camera, this.robot)
    this.floor.setMotion(motion)
    this.path = trajectory(motion)
    this.scene.add(this.robot.root, this.path.group)
    this.resize()
  }

  set showPath(value: boolean) { this.path.group.visible = value }

  setMotion(motion: Motion) {
    const visible = this.path.group.visible
    this.scene.remove(this.path.group)
    this.path.dispose()
    this.path = trajectory(motion)
    this.path.group.visible = visible
    this.scene.add(this.path.group)
    this.motion = motion
    this.rig.setMotion(motion)
    this.floor.setMotion(motion)
    this.lastTime = -1
  }

  resize() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight
    if (w < 1 || h < 1) return
    const dpr = Math.min(devicePixelRatio, 2, Math.sqrt(3_240_000 / (w * h)))
    this.renderer.setPixelRatio(dpr)
    this.renderer.setSize(w, h, false)
    this.rig.resize(w, h)
  }

  // Cross-fade only at an automatic replay boundary. The two poses are
  // separate trials and are never blended in the physics data.
  fadeLastFrame() {
    const still = document.createElement('canvas')
    still.setAttribute('aria-hidden', 'true')
    still.className = 'outgoing'
    still.width = this.canvas.width
    still.height = this.canvas.height
    const paint = still.getContext('2d')
    if (!paint) return
    this.renderer.render(this.scene, this.rig.camera)
    paint.drawImage(this.canvas, 0, 0)
    this.canvas.after(still)
    const fade = still.animate([{opacity: 1}, {opacity: 0}], {duration: 240, easing: 'ease-in-out'})
    fade.onfinish = fade.oncancel = () => still.remove()
  }

  draw(ms: number, dt: number) {
    if (ms !== this.lastTime) {
      this.robot.apply(this.motion.frames, STRIDE * ms)
      this.path.dot.position.copy(this.robot.com)
      this.renderer.shadowMap.needsUpdate = true
      this.lastTime = ms
    }
    const moving = this.rig.update(ms, dt)
    this.floor.render(this.renderer, ms)
    this.renderer.render(this.scene, this.rig.camera)
    return moving
  }
}
