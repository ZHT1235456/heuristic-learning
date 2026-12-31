import type { MainModule, MjData, MjModel } from '@mujoco/mujoco'
import { clamp } from '../controller.ts'
import type { ContactPlane } from '../planner.ts'

const PULSES = [2, 4, 8, 14, 23, 36, 55, 81, 100]

/** Predict unloading one step ahead. Only the bounded motor command is
 * transferred back. The predictor has its own integrator and contact state. */
export function support(mj: MainModule, model: MjModel, data: MjData, trial: MjData, plane: ContactPlane) {
  const mask = mj.mjtState.mjSTATE_INTEGRATION.value
  const limits = model.actuator_ctrlrange
  const positions = trial.geom_xpos
  const adjust = (u: Float64Array, ankle: number, knee: number) => {
    for (const i of [4, 10]) {
      u[i] = clamp(u[i] + ankle, limits[2 * i], limits[2 * i + 1])
      u[i - 1] = clamp(u[i - 1] + knee, limits[2 * i - 2], limits[2 * i - 1])
    }
  }
  function next(ankle: number, knee: number) {
    mj.mj_copyState(model, data, trial, mask)
    if (ankle || knee) adjust(trial.ctrl, ankle, knee)
    mj.mj_step(model, trial)
    return plane.lowest(positions)
  }
  return (solePitch: number) => {
    let best = next(0, 0)
    if (best <= 0) return
    const side = solePitch >= 0 ? 1 : -1
    let ankle = 0, knee = 0
    for (const extend of [false, true]) {
      for (const torque of PULSES) {
        const a = side * torque, k = extend ? -torque : 0
        const predicted = next(a, k)
        if (predicted < best) {
          best = predicted
          ankle = a
          knee = k
        }
        if (best <= -1e-6) break
      }
      if (best <= -1e-6) break
    }
    adjust(data.ctrl, ankle, knee)
  }
}
