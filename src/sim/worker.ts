import loadMujoco from '@mujoco/mujoco'
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url'
import modelXML from './g1.xml?raw'
import { aerialRotation, completed } from './audit.ts'
import { simulate } from './physics.ts'
import { GROUNDS } from './ground.ts'

// Reuse the local WASM runtime, never the state of a previous trial.
const runtime = loadMujoco({ locateFile: (file: string) => file.endsWith('.wasm') ? wasmUrl : file })
self.onmessage = async ({data: index}: MessageEvent<number>) => {
  try {
    const mj = await runtime
    const turns = index < GROUNDS.length ? 1 : index < 2 * GROUNDS.length ? 2 : 3
    const motion = simulate(mj, modelXML, GROUNDS[index % GROUNDS.length], {turns})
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
