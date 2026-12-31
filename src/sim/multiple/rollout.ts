import type { MainModule, MjData, MjModel } from '@mujoco/mujoco'
import type { Sensors } from '../controller.ts'
import type { ContactPlane } from '../planner.ts'
import { JOINTS, RAD, TORSO, unwrap } from '../model.ts'
import { Rotation } from '../rotation.ts'
import type { MultiController, Trim } from './controller.ts'

export interface Snapshot {
  data: MjData
  time: number
  takeoff: number
  touch: number
  rotation?: [Rotation, Rotation]
  observation: Omit<Sensors, 'q' | 'v'>
}

/** A branch of the same 1 ms dynamics used by the visible simulation.
 * Checkpoints are made in private MjData objects. The input state is
 * read-only throughout the search, including when no feasible plan exists. */
export function branch(mj: MainModule, model: MjModel, data: MjData,
                       plane: ContactPlane, controller: MultiController) {
  const s: Sensors = {q: data.qpos, v: data.qvel, pitch: 0, vx: 0, vz: 0, contacts: 0, footClearance: 0, solePitch: 0}
  const axes = data.xmat, ctrl = data.ctrl, geom = data.geom_xpos
  const vel = data.subtree_linvel, range = model.jnt_range
  const mask = mj.mjtState.mjSTATE_INTEGRATION.value
  let time = 0, steps = 0
  const torso = (TORSO + 1) * 9
  const q = data.xquat
  const pelvisTurn = new Rotation(), torsoTurn = new Rotation()

  function torsoPitch() {
    return unwrap(s.pitch, Math.atan2(axes[torso + 2], axes[torso]))
  }

  function snapshot(destination: MjData): Snapshot {
    mj.mj_copyState(model, data, destination, mask)
    // mjSTATE_INTEGRATION excludes xmat. Keep the sole angle alongside
    // the other observations so a previous branch cannot change support.
    const {pitch, vx, vz, contacts, footClearance, solePitch} = s
    return {data: destination, time, takeoff: controller.takeoff, touch: controller.touch,
      rotation: s.contacts ? undefined : [Object.assign(new Rotation(), pelvisTurn), Object.assign(new Rotation(), torsoTurn)],
      observation: {pitch, vx, vz, contacts, footClearance, solePitch}}
  }

  function restore(saved: Snapshot, trim: Trim) {
    mj.mj_copyState(model, saved.data, data, mask)
    // Preserve the exact readout from the RK4 step for the first torque.
    // A fresh mj_forward here would recompute it at a slightly different pose.
    Object.assign(s, saved.observation)
    if (saved.rotation) {
      Object.assign(pelvisTurn, saved.rotation[0])
      Object.assign(torsoTurn, saved.rotation[1])
    }
    time = saved.time
    controller.takeoff = saved.takeoff
    controller.touch = saved.touch
    controller.trim = trim
  }

  function advance() {
    const previous = s.pitch
    mj.mj_step(model, data)
    time++
    steps++
    mj.mj_subtreeVel(model, data)
    s.pitch = unwrap(s.pitch, Math.atan2(axes[11], axes[9]))
    if (Math.abs(s.pitch - previous) > .049998) return false
    s.vx = vel[3]
    s.vz = vel[5]
    s.solePitch = plane.solePitch(axes)
    const supported = s.contacts > 0
    s.contacts = 0
    s.footClearance = Infinity
    for (const i of plane.feet) {
      const h = plane.clearance(geom, i)
      if (h <= 0) s.contacts++
      s.footClearance = Math.min(s.footClearance, h)
    }
    if (data.ncon > s.contacts) return false
    for (let j = 0; j < JOINTS; j++) {
      const q = s.q[7 + j]
      if (!(q >= range[2 * j + 2] && q <= range[2 * j + 3])) return false
    }
    if (!s.contacts) {
      pelvisTurn.observe(q, 0, supported)
      torsoTurn.observe(q, TORSO, supported)
    }
    return true
  }

  function push(release = -1) {
    let previousGap = 0, gap = 0
    let liftoff = -1, pelvis = 0, torso = 0
    while (time < controller.pushUntil) {
      controller.update(time, s, ctrl)
      if (controller.takeoff >= 0) {
        if (liftoff < 0) return
        return {delay: time - liftoff, pelvis, torso, previousGap, gap}
      }
      const contact = s.contacts
      if (!advance()) return
      if (time === release - 1) previousGap = s.footClearance * 1000
      if (time === release) gap = s.footClearance * 1000
      if (contact && !s.contacts) {
        liftoff = time
        pelvis = s.pitch
        torso = torsoPitch()
      }
    }
  }

  /** Return the rotation measured through the last fully unsupported
   * sample when landing, or true when reaching an airborne checkpoint. */
  function fly(until: number, hit = false) {
    while (time - controller.takeoff < until) {
      const pelvis = s.pitch, torso = hit ? torsoPitch() : 0
      controller.update(time, s, ctrl)
      if (!advance()) return
      if (s.contacts) {
        if (!hit || s.vz >= 0 || !pelvisTurn.reaches(controller.rotation) ||
            !torsoTurn.reaches(controller.rotation)) return
        controller.touch = time
        return {pelvis, torso}
      }
    }
    if (!hit) return true
  }

  function land(end: number, turns: number) {
    let steady = false
    while (time < end) {
      steady = controller.update(time, s, ctrl) === 'stand'
      if (!advance() || s.contacts === 0) return false
      if (time >= end - 200 && (s.contacts < 6 || Math.abs(torsoPitch() / RAD + turns * 360 - 4) >= 3 ||
          Math.abs(s.vx) >= .06 || Math.abs(s.vz) >= .03)) return false
    }
    return steady
  }

  function until(t: number, requireSupport = false) {
    while (time < t) {
      controller.update(time, s, ctrl)
      if (!advance() || (requireSupport && s.contacts === 0)) return false
    }
    return true
  }

  // If either ankle has crossed its pitch stop, return the direction
  // of a corrective torque. Only failed private trials reach this check.
  function ankleDirection() {
    for (const j of [4, 10]) {
      if (s.q[7 + j] < range[2 * j + 2]) return 1
      if (s.q[7 + j] > range[2 * j + 3]) return -1
    }
    return 0
  }

  return {s, data, restore, snapshot, push, fly, land, until, torsoPitch, ankleDirection,
    get time() { return time }, get steps() { return steps }}
}

export type Branch = ReturnType<typeof branch>
