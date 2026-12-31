import { PerspectiveCamera, Vector3 } from 'three'
import { clamp, smooth } from '../sim/controller.ts'
import { RAD } from '../sim/model.ts'
import { CHANNEL, type Motion, STRIDE } from '../sim/physics.ts'

export const VIEWS = {
  three: [43, 9], side: [90, 4], front: [0, 6], back: [180, 6], top: [0, 79],
} as const
export type ViewName = keyof typeof VIEWS

// Pre-filter the follow target, never the robot. Scrubbing to a given time
// produces the same framing as playing through it, regardless of refresh rate.
function followTrack(motion: Motion) {
  const track = new Float32Array((motion.duration + 1) * 2)
  const {frames, duration} = motion
  for (let i = 0; i <= duration; i++) {
    const offset = i * STRIDE
    track[i * 2] = frames[offset + CHANNEL.z]
    track[i * 2 + 1] = Math.max(0, (frames[offset + CHANNEL.y] - 0.67) / 0.96)
  }
  for (let pass = 0; pass < 2; pass++) {
    for (let i = 2; i < track.length; i++) track[i] = 0.988 * track[i - 2] + 0.012 * track[i]
    for (let i = track.length - 3; i >= 0; i--) track[i] = 0.988 * track[i + 2] + 0.012 * track[i]
  }
  return track
}

const defaults = () => ({ yaw: VIEWS.three[0] * RAD, elevation: VIEWS.three[1] * RAD, scale: 1, x: 0, y: 0 })

export class CameraRig {
  camera = new PerspectiveCamera(28, 1, 0.025, 60)
  private current = defaults()
  private goal = defaults()
  private track: Float32Array
  private wideTuck: boolean
  private grade: number
  private target = new Vector3()
  private active = new Map<number, { x: number, y: number }>()
  private dragging = false
  private height = 1
  private width = 1
  private wake: () => void
  onManual = () => {}

  constructor(canvas: HTMLCanvasElement, motion: Motion, wake: () => void) {
    this.track = followTrack(motion)
    this.wideTuck = motion.turns > 1
    this.grade = Math.tan(motion.ground.slope * RAD)
    this.wake = wake
    canvas.addEventListener('contextmenu', e => e.preventDefault())
    canvas.addEventListener('pointerdown', e => {
      canvas.setPointerCapture(e.pointerId)
      this.active.set(e.pointerId, { x: e.clientX, y: e.clientY })
      this.dragging = true
      canvas.classList.add('dragging')
    })
    canvas.addEventListener('pointermove', e => {
      const p = this.active.get(e.pointerId)
      if (!p) return
      const dx = e.clientX - p.x, dy = e.clientY - p.y
      if (this.active.size === 2) {
        const other = [...this.active.values()].find(q => q !== p)!
        const a = Math.hypot(other.x - p.x, other.y - p.y)
        const b = Math.hypot(other.x - e.clientX, other.y - e.clientY)
        if (b > 3) this.goal.scale = clamp(this.goal.scale * a / b, 0.29, 1.85)
      } else if (e.buttons === 2 || e.buttons === 4 || e.shiftKey) {
        const ratio = 2.12 * this.goal.scale / this.height
        this.goal.x = clamp(this.goal.x - dx * ratio, -1, 1)
        this.goal.y = clamp(this.goal.y + dy * ratio, -0.9, 1.1)
      } else {
        this.goal.yaw -= dx * 0.006
        this.goal.elevation = clamp(this.goal.elevation + dy * 0.005, 0.026, 1.51)
        this.onManual()
      }
      p.x = e.clientX
      p.y = e.clientY
      this.wake()
    })
    const release = (e: PointerEvent) => {
      this.active.delete(e.pointerId)
      if (!this.active.size) {
        this.dragging = false
        canvas.classList.remove('dragging')
      }
    }
    canvas.addEventListener('lostpointercapture', release)
    canvas.addEventListener('pointercancel', release)
    canvas.addEventListener('wheel', e => {
      e.preventDefault()
      const delta = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaY
      this.goal.scale = clamp(this.goal.scale * Math.exp(clamp(delta, -220, 220) * 0.00135), 0.29, 1.85)
      this.wake()
    }, { passive: false })
  }

  setMotion(motion: Motion) {
    this.track = followTrack(motion)
    this.wideTuck = motion.turns > 1
    this.grade = Math.tan(motion.ground.slope * RAD)
  }

  setView(view: ViewName) {
    const [yaw, elevation] = VIEWS[view]
    const delta = yaw * RAD - this.current.yaw
    this.goal = defaults()
    this.goal.yaw = this.current.yaw + Math.atan2(Math.sin(delta), Math.cos(delta))
    this.goal.elevation = elevation * RAD
    this.wake()
  }

  resize(w: number, h: number) {
    this.height = h
    this.width = w
    this.camera.aspect = w / h
    this.camera.updateProjectionMatrix()
  }

  update(ms: number, dt: number) {
    let moving = false
    const mix = 1 - Math.exp(-Math.min(dt, 0.05) * (this.dragging ? 40 : 13))
    for (const key of Object.keys(this.current) as (keyof typeof this.current)[]) {
      const delta = this.goal[key] - this.current[key]
      if (Math.abs(delta) > 0.0001) {
        this.current[key] += delta * mix
        moving = true
      } else this.current[key] = this.goal[key]
    }
    const {yaw, elevation, scale, x, y} = this.current
    const f = this.track[2 * ms + 1]
    const aspect = this.width / this.height
    const narrow = clamp((0.88 - aspect) / 0.22, 0, 1)
    const small = clamp((770 - this.height) / 240, 0, 1)
    // Leave room for abduction in the multi-turn tuck on narrow screens.
    const width = 0.68 + (this.wideTuck ? 0.25 * smooth(f / 0.64) : 0)
    const span = (1.89 + f * 0.30 + 0.04 * small) * scale * Math.max(1 + 0.12 * narrow, width / aspect)
    const dist = span * 0.5 / Math.tan(this.camera.fov * RAD / 2)
    const cx = Math.sin(yaw), cz = Math.cos(yaw)
    const tilt = Math.sin(elevation), forward = Math.cos(elevation)
    const targetHeight = 0.646 + (0.30 + 1.02 * f) * f + y + 0.10 * narrow
    this.target.set(x * cz, targetHeight, this.track[2 * ms] - x * cx)
    // Prevent low, uphill camera orbits from passing underneath the tiles.
    const z = this.target.z + dist * forward * cz
    const floor = this.grade * z
    this.camera.position.set(this.target.x + dist * forward * cx, Math.max(floor + .12, this.target.y + dist * tilt), z)
    this.camera.lookAt(this.target)
    return moving
  }
}
