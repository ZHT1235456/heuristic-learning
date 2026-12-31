import loadMujoco from '@mujoco/mujoco'
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url'
import modelXML from './g1.xml?raw'
import { aerialRotation, completed } from './audit.ts'
import { replayCorrection, simulate, type Turns } from './physics.ts'
import { physicsKey, type Ground } from './ground.ts'
import type { Trim } from './multiple/controller.ts'
import multi from './multiple/multi-inputs.json?raw'
import quad from './multiple/quad-inputs.json?raw'
import wet from './multiple/wet-inputs.json?raw'

// Optional offline output of the same planner for frequently used
// slider endpoints. A cache hit still runs all physics from time zero.
const inputs: Record<string, Trim> = {...JSON.parse(multi), ...JSON.parse(quad), ...JSON.parse(wet)}

// Reuse the local WASM runtime, never the state of a previous trial.
const runtime = loadMujoco({ locateFile: (file: string) => file.endsWith('.wasm') ? wasmUrl : file })
interface Request { index: number, turns: Turns, ground: Ground }

// index is opaque. Only the main thread uses it to identify the request.
self.onmessage = async ({data: {index, turns, ground}}: MessageEvent<Request>) => {
  try {
    const mj = await runtime
    const input = inputs[physicsKey(turns, ground)]
    let motion = input && replayCorrection(mj, modelXML, ground, turns, input)
    if (!motion || !completed(motion)) motion = simulate(mj, modelXML, ground, {turns})
    if (!completed(motion)) {
      const {ground, liftoff, touchdown, jointExcess, otherContacts, phases} = motion
      const details = {ground: ground.name, turns, liftoff, touchdown, jointExcess, otherContacts,
        lastPhase: phases.at(-1), ...aerialRotation(motion)}
      throw new Error('动作未完成稳定落地 ' + JSON.stringify(details))
    }
    self.postMessage({index, motion}, { transfer: [motion.frames.buffer] })
  } catch (error) {
    self.postMessage({index, error: error instanceof Error ? error.message : String(error)})
  }
}
