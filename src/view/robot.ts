import { Group, Mesh, MeshPhysicalMaterial, MeshStandardMaterial, Vector3 } from 'three'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import modelURL from '../assets/unitree-g1.glb?url'
import { LEFT_FOOT, PART_NAMES, RIGHT_FOOT } from '../sim/model.ts'
import { addDetails } from './details.ts'
import { CHANNEL } from '../sim/physics.ts'

function materials() {
  const finish = (color: number, metalness: number, roughness: number) =>
    new MeshStandardMaterial({ color, metalness, roughness, vertexColors: true })
  return {
    ceramic: finish(0xc4c8cc, 0.58, 0.33),
    silver: finish(0x858c94, 0.61, 0.34),
    steel: finish(0x707982, 0.72, 0.28),
    slate: finish(0x373d46, 0.57, 0.36),
    carbon: finish(0x202328, 0.34, 0.4),
    grip: finish(0x191b1e, 0.06, 0.65),
    ink: finish(0x181a1d, 0.4, 0.31),
    visor: new MeshPhysicalMaterial({
      color: 0x10151c, metalness: 0.5, roughness: 0.23, clearcoat: 0.38, clearcoatRoughness: 0.15,
      vertexColors: true,
    }),
  }
}

/** The GLB has no animation tracks. Its submeshes are in MJCF body-local frames. */
export class Robot {
  readonly root = new Group()
  readonly com = new Vector3()
  readonly bodies = PART_NAMES.map(name => {
    const group = new Group()
    group.name = name
    return group
  })

  static async load() {
    const {scene} = await new GLTFLoader().loadAsync(modelURL)
    const robot = new Robot()
    robot.root.add(...robot.bodies)
    const palette = materials()
    const original = new Set<MeshStandardMaterial>()
    for (const obj of [...scene.children]) {
      if (!(obj instanceof Mesh)) continue
      const [name, finish] = obj.name.split('__')
      const body = robot.bodies.find(part => part.name === name)
      const material = palette[finish as keyof typeof palette]
      if (!body || !material) throw new Error('G1 组件无法匹配 ' + obj.name)
      original.add(obj.material)
      obj.material = material
      obj.castShadow = obj.receiveShadow = true
      body.add(obj)
    }
    for (const m of original) m.dispose()
    if (robot.bodies.some(b => b.children.length === 0)) throw new Error('G1 模型缺少刚体')
    addDetails(robot.bodies)
    return robot
  }

  apply(frames: Float32Array, offset: number) {
    this.com.fromArray(frames, offset)
    let p = offset + CHANNEL.pose
    for (const body of this.bodies) {
      body.position.fromArray(frames, p)
      body.quaternion.fromArray(frames, p + 3).normalize()
      p += 7
    }
  }

  get leftFoot() { return this.bodies[LEFT_FOOT] }
  get rightFoot() { return this.bodies[RIGHT_FOOT] }
}
