import type { MainModule, MjData, MjModel } from '@mujoco/mujoco'
import { support } from './multiple/support.ts'
import { SCRATCH_COUNT } from './multiple/stabilize.ts'
import { MultiController, type Trim } from './multiple/controller.ts'
import { adapt } from './multiple/adapt.ts'
import { inSearchRange, SAMPLES } from './multiple/program.ts'
import { captureRelease, interpolateObjective, objective, type Objective } from './multiple/target.ts'
import { completed } from './audit.ts'
import { stance } from './references.ts'
import { FlipController, reference, type Phase, type Sensors, type Extension } from './controller.ts'
import { GROUNDS, withGround, type Ground } from './ground.ts'
import { ContactPlane, predictor } from './planner.ts'
import { CHANNEL, STRIDE, DT, JOINTS, LEFT_FOOT, PART_NAMES, RAD, RIGHT_FOOT, TORSO, unwrap } from './model.ts'
export { CHANNEL, STRIDE }

export type Turns = 1 | 2 | 3 | 4

/** An indexed replay of the solver output. A seek never writes back to MuJoCo. */
export interface Motion {
  ground: Ground
  turns: Turns
  plan?: Extension
  /** Numerical motor corrections only, for reproducing a cold solve. */
  correction?: Trim
  frames: Float32Array
  ctrlRange: Float64Array
  duration: number
  phases: { phase: Phase, ms: number }[]
  mass: number
  apex: number
  height: number
  liftoff: number
  touchdown: number
  otherContacts: number
  jointExcess: number
  maxMotorSpeed: number
  penetration: number
}

const PRE_ROLL = 160
const READY = 240
export const DURATION = 3600
const lengthMs = (turns: Turns) => turns === 4 ? 5300 : DURATION + (turns - 1) * 400

function initPose(mj: MainModule, model: MjModel, data: MjData, plane: ContactPlane, ground: Ground) {
  // The only writes to qpos set the initial conditions. Place the contact
  // spheres just above the plane and let gravity settle the robot.
  const angle = 4 * RAD
  data.qpos.set([0, 0, 0.812, Math.cos(angle / 2), 0, Math.sin(angle / 2), 0])
  const rest = stance(ground)
  for (let i = 0; i < JOINTS; i++) data.qpos[7 + i] = reference(rest, i)
  mj.mj_forward(model, data)
  data.qpos[2] += (0.0003 - plane.lowest(data.geom_xpos)) / plane.nz
  mj.mj_forward(model, data)
}

function record(out: Float32Array, offset: number, s: Sensors, data: MjData, torsoPitch: number) {
  const com = data.subtree_com
  out[offset] = com[4]
  out[offset + 1] = com[5]
  out[offset + 2] = com[3]
  out[offset + CHANNEL.verticalSpeed] = s.vz
  out[offset + CHANNEL.pitch] = s.pitch
  out[offset + CHANNEL.pitchSpeed] = s.v[4]
  out[offset + CHANNEL.contacts] = s.contacts
  out[offset + CHANNEL.angularMomentum] = data.subtree_angmom[4]
  out[offset + CHANNEL.forwardSpeed] = s.vx
  out[offset + CHANNEL.clearance] = s.footClearance
  out[offset + CHANNEL.torsoPitch] = torsoPitch
  out.set(data.ctrl, offset + CHANNEL.torque)
  out.set(s.q.subarray(7), offset + CHANNEL.angle)

  const p = data.xpos, q = data.xquat
  let k = offset + CHANNEL.pose
  for (let id = 1; id <= PART_NAMES.length; id++) {
    // MuJoCo Z up -> Three.js Y up, preserving handedness.
    out[k++] = p[id * 3 + 1]
    out[k++] = p[id * 3 + 2]
    out[k++] = p[id * 3]
    out[k++] = q[id * 4 + 2]
    out[k++] = q[id * 4 + 3]
    out[k++] = q[id * 4 + 1]
    out[k++] = q[id * 4]
  }
}

export interface TrialOptions {
  turns?: Turns
  duration?: number
  /** For an A/B test of the ground compensation. Always enabled in the UI. */
  compensate?: boolean
}

// Only local retries need reference measurements. Retain the numerical
// targets per model and turn count, never any state from a previous trial.
const measurements = new WeakMap<MainModule, {xml: string, values: Map<Turns, Objective[]>}>()

function measure(mj: MainModule, xml: string, turns: Turns) {
  let cache = measurements.get(mj)
  if (!cache || cache.xml !== xml) {
    cache = {xml, values: new Map()}
    measurements.set(mj, cache)
  }
  const hit = cache.values.get(turns)
  if (hit) return hit
  const values: Objective[] = []
  const measured = turns === 4 ? captureRelease(lengthMs(turns)) : undefined
  for (const surface of SAMPLES) {
    const nominal = solve(mj, xml, {...surface, name: '', finish: 'studio'}, {turns}, undefined, measured)
    if (!completed(nominal)) return
    const target = objective(nominal, measured)
    target.ms -= READY
    values.push(target)
  }
  cache.values.set(turns, values)
  return values
}

export function simulate(mj: MainModule, xml: string, ground: Ground = GROUNDS[0], options: TrialOptions = {}): Motion {
  const first = solve(mj, xml, ground, options)
  if (first.turns === 1 || options.compensate === false || completed(first)) return first
  if (!inSearchRange(ground)) return first
  const samples = measure(mj, xml, first.turns)
  if (!samples) return first
  return solve(mj, xml, ground, options, interpolateObjective(ground, samples))
}

/** Reintegrate an offline motor correction on a fresh model. Its
 * validity must be checked on this exact ground before display. */
export function replayCorrection(mj: MainModule, xml: string, ground: Ground, turns: Turns, input: Trim) {
  return solve(mj, xml, ground, {turns}, undefined, undefined, input)
}

function solve(mj: MainModule, xml: string, ground: Ground, options: TrialOptions, target?: Objective,
               measured?: ReturnType<typeof captureRelease>, input?: Trim): Motion {
  const { turns = 1, duration = lengthMs(turns), compensate = true } = options
  const model = mj.MjModel.from_xml_string(withGround(xml, ground))
  const data = new mj.MjData(model)
  // Allocate all states before taking views on WASM memory.
  const trial = new mj.MjData(model)
  const opening = target ? new mj.MjData(model) : undefined
  const impact = target ? new mj.MjData(model) : undefined
  const probe = target && turns === 4 ? new mj.MjData(model) : undefined
  const push = target && turns === 4 ? new mj.MjData(model) : undefined
  const pool = target?.landing ? Array.from({length: SCRATCH_COUNT}, () => new mj.MjData(model)) : []
  try {
    const feet: number[] = []
    for (let i = 0; i < model.ngeom; i++) {
      const body = model.geom_bodyid[i] - 1
      if (body === LEFT_FOOT || body === RIGHT_FOOT) feet.push(i)
    }
    if (model.nu !== JOINTS || model.nbody !== PART_NAMES.length + 1 || model.opt.timestep !== DT ||
        PART_NAMES.some((name, i) => mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, name) !== i + 1) ||
        feet.length !== 8) throw new Error('G1 刚体、关节或采样配置不匹配')

    const plane = new ContactPlane(model, feet, ground.slope)
    initPose(mj, model, data, plane, ground)
    const surface = {friction: ground.friction, responseMs: ground.responseMs, slope: ground.slope}
    const controller = turns !== 1 ? new MultiController(model.actuator_ctrlrange, surface, turns,
      turns === 4 ? support(mj, model, data, trial, plane) : undefined)
      : new FlipController(model.actuator_ctrlrange, surface, compensate)
    const predict = controller instanceof FlipController ? predictor(mj, model, data, trial, plane, controller) : undefined
    const frames = new Float32Array((duration + 1) * STRIDE)
    const phases: Motion['phases'] = []
    let height = 0, apex = 0, lastGround = 0, torsoPitch = 4 * RAD
    let otherContacts = 0, jointExcess = 0, maxMotorSpeed = 0, penetration = 0
    const s: Sensors = {
      q: data.qpos, v: data.qvel, pitch: 4 * RAD, vx: 0, vz: 0,
      contacts: 0, footClearance: 0, solePitch: 0,
    }
    const axes = data.xmat, geom = data.geom_xpos, range = model.jnt_range
    const vel = data.subtree_linvel, com = data.subtree_com, ctrl = data.ctrl
    const torso = (TORSO + 1) * 9

    for (let t = -PRE_ROLL; t <= duration; ++t) {
      mj.mj_subtreeVel(model, data)
      s.pitch = unwrap(s.pitch, Math.atan2(axes[11], axes[9]))
      torsoPitch = unwrap(torsoPitch, Math.atan2(axes[torso + 2], axes[torso]))
      s.vx = vel[3]
      s.vz = vel[5]
      s.solePitch = plane.solePitch(axes)
      s.contacts = 0
      s.footClearance = Infinity
      // Four contact spheres on each sole. Other contacts, including
      // self-collisions, cannot accidentally trigger the landing controller.
      for (const i of feet) {
        const clearance = plane.clearance(geom, i)
        if (clearance <= 0) s.contacts++
        s.footClearance = Math.min(s.footClearance, clearance)
      }
      otherContacts += Math.max(data.ncon - s.contacts, 0)
      penetration = Math.max(penetration, -s.footClearance)
      for (let j = 0; j < JOINTS; ++j) {
        const a = s.q[7 + j]
        jointExcess = Math.max(jointExcess, range[2 * j + 2] - a, a - range[2 * j + 3])
        maxMotorSpeed = Math.max(maxMotorSpeed, Math.abs(s.v[6 + j]))
      }
      if (controller instanceof MultiController && t - READY === controller.planAt && turns !== 1) {
        if (input) controller.trim = input
        else if (target && opening && impact) {
          controller.trim = adapt(mj, model, data, trial, opening, impact, plane, surface, turns, s, target,
            lengthMs(turns) - READY, probe ? support(mj, model, trial, probe, plane) : undefined, push, pool)
        }
      }
      const phase = controller instanceof FlipController
        ? controller.update(t - READY, s, ctrl, predict!)
        : controller.update(t - READY, s, ctrl)
      if (t >= 0) {
        measured?.record(t, s, controller.takeoff < 0 ? -1 : t - READY - controller.takeoff)
        if (measured && controller.touch >= 0) measured.landing.record(t - READY - controller.touch, s, data)
        if (com[5] > height) {
          height = com[5]
          apex = t
        }
        if (s.contacts > 0 && controller.takeoff < 0) lastGround = t
        if (phases.at(-1)?.phase !== phase) phases.push({phase, ms: t})
        record(frames, t * STRIDE, s, data, torsoPitch)
      }
      if (t !== duration) mj.mj_step(model, data)
    }
    const launch = phases.find(p => p.phase === 'launch')
    if (launch) launch.ms = lastGround + 1
    return {
      ctrlRange: controller.ctrlRange,
      correction: controller instanceof MultiController ? controller.trim : undefined,
      ground, turns, plan: controller instanceof FlipController ? controller.plan : undefined, frames, phases, apex, height, duration, otherContacts, jointExcess, maxMotorSpeed, penetration,
      mass: model.body_subtreemass[1], liftoff: lastGround + 1,
      touchdown: controller.touch < 0 ? -1 : controller.touch + READY,
    }
  } finally {
    for (const state of pool) state.delete()
    push?.delete()
    probe?.delete()
    impact?.delete()
    opening?.delete()
    trial.delete()
    data.delete()
    model.delete()
  }
}
