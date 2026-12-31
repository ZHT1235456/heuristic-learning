import type { MainModule, MjData, MjModel } from '@mujoco/mujoco'
import { clamp, type Extension, type FlipController } from './controller.ts'
import { LEFT_FOOT, RAD, RIGHT_FOOT } from './model.ts'

/** All distances are signed along the actual normal of the MJCF ground plane. */
export class ContactPlane {
  readonly nx: number
  readonly nz: number
  readonly slope: number
  readonly feet: number[]
  private radius: Float64Array

  constructor(model: MjModel, feet: number[], slope: number) {
    this.slope = slope
    this.nx = -Math.sin(slope * RAD)
    this.nz = Math.cos(slope * RAD)
    this.feet = feet
    this.radius = model.geom_size
  }

  normal(v: Float64Array, k: number) {
    return this.nx * v[k] + this.nz * v[k + 2]
  }

  clearance(positions: Float64Array, i: number) {
    return this.normal(positions, 3 * i) - this.radius[3 * i]
  }

  solePitch(axes: Float64Array) {
    const foot = (LEFT_FOOT + 1) * 9
    return Math.atan2(axes[foot + 2], axes[foot]) + this.slope * RAD
  }

  lowest(positions: Float64Array) {
    let min = Infinity
    for (const i of this.feet) min = Math.min(min, this.clearance(positions, i))
    return min
  }
}

/**
 * Called once, on the first descending sample. Make up to four forward
 * predictions in separate MjData. Neither qpos nor qvel of the live robot
 * is changed by a prediction. The result is a motor reference schedule.
 */
export function predictor(mj: MainModule, model: MjModel, live: MjData, trial: MjData,
                          plane: ContactPlane, controller: FlipController) {
  const left = LEFT_FOOT + 1, right = RIGHT_FOOT + 1
  const motors = {q: trial.qpos, v: trial.qvel}
  const positions = trial.geom_xpos, axes = trial.xmat
  const com = trial.subtree_com, body = trial.xpos, ctrl = trial.ctrl
  const g = -model.opt.gravity[2]
  const mass = model.body_subtreemass[1]
  const normalGravity = g * plane.nz

  return function predict(air: number): Extension {
    const velocity = live.subtree_linvel
    const normalSpeed = plane.normal(velocity, 3)
    const drop = Math.max(0.01, plane.normal(live.subtree_com, 3) - 0.655)
    const flight = air + 1000 * (normalSpeed +
      Math.sqrt(normalSpeed ** 2 + 2 * normalGravity * drop)) / normalGravity
    const angularMomentum = live.subtree_angmom[4]
    const spin = clamp(-angularMomentum / 15.46, 0.68, 1.25)
    // Linearization around the nominal G1 trajectory, in milliseconds.
    let opening = 422 + 22 * (angularMomentum + 15.465) - 0.35 * (flight - 641) - 2.4 * plane.slope
    const plan = {at: 0, width: 212, ankle: 0}

    for (let i = 0; i < 4; ++i) {
      plan.at = clamp(Math.round(opening), air + 6, Math.floor(flight - 138))
      plan.width = clamp(212 + 0.46 * (flight - plan.at - 219), 140, 240)
      mj.mj_copyState(model, live, trial, mj.mjtState.mjSTATE_INTEGRATION.value)
      mj.mj_forward(model, trial)
      let j = air
      while (j < 880 && plane.lowest(positions) > 0) {
        controller.airborne(motors, ctrl, j, plan)
        mj.mj_step(model, trial)
        ++j
      }
      // Sagittal angular momentum about the ankle per kg is
      // H_com / m + dz * vx - dx * vz. Aim slightly behind neutral so
      // flexion at impact can arrest the remaining backward rotation.
      const dx = com[3] - 0.5 * (body[3 * left] + body[3 * right])
      const dz = com[5] - 0.5 * (body[3 * left + 2] + body[3 * right + 2])
      const vz = velocity[5] - (j - air) * g * 0.001
      const { reserve } = controller.refs
      const target = (angularMomentum / mass + dz * velocity[3] + reserve) / Math.min(-0.5, vz)
      const errorMm = (dx - target) * 1000
      const foot = Math.atan2(axes[left * 9 + 2], axes[left * 9]) / RAD + plane.slope
      const pitchError = 3.6 - foot
      if (i === 3 || (Math.abs(errorMm) < 3 && Math.abs(pitchError) < 0.68)) break
      const delay = clamp(errorMm / (5 * spin * (1 - 0.46 * 0.55)), -27, 27)
      const correction = clamp(0.95 * (pitchError + 0.081 * errorMm), -10, 10)
      opening = plan.at + delay - correction * 0.21
      plan.ankle = clamp(plan.ankle + correction, -14, 24)
    }
    return plan
  }
}
