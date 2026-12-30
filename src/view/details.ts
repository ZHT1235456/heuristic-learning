import {
  AdditiveBlending, BufferGeometry, CatmullRomCurve3, CylinderGeometry, Group, LatheGeometry,
  Material, Mesh, MeshBasicMaterial, MeshPhysicalMaterial, MeshStandardMaterial, TorusGeometry,
  TubeGeometry, Vector2, Vector3,
} from 'three'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'
import { PART_NAMES, TORSO } from '../sim/model.ts'

// Small cosmetic fittings in millimetres. Everything is attached to a rigid
// body and batched per finish, with no changes to the collision geoms.
class Fittings {
  private pieces = new Map<Material, BufferGeometry[]>()

  add(g: BufferGeometry, m: Material, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) {
    g.rotateX(rx).rotateY(ry).rotateZ(rz).translate(x, y, z)
    if (!this.pieces.has(m)) this.pieces.set(m, [])
    this.pieces.get(m)!.push(g.index ? g.toNonIndexed() : g)
  }

  lathe(points: number[][], m: Material, z = 0) {
    this.add(new LatheGeometry(points.map(([r, h]) => new Vector2(r, h)), 64), m, 0, 0, z)
  }

  attach(body: Group) {
    for (const [material, shapes] of this.pieces) {
      const batch = new Mesh(mergeGeometries(shapes), material)
      batch.scale.setScalar(0.001)
      batch.castShadow = batch.receiveShadow = !material.transparent
      body.add(batch)
    }
  }
}

const halfPi = Math.PI / 2
const alloy = (color: number, roughness: number, metalness = 0.65) =>
  new MeshStandardMaterial({ color, roughness, metalness })

/** The open space in the exported head shell holds the sensor assembly. */
function optics(torso: Group) {
  const model = new Fittings()
  const frame = alloy(0x242a31, 0.3)
  const bezel = alloy(0x0d1014, 0.41, 0.25)
  const bevel = alloy(0x777e86, 0.3, 0.87)
  const glass = new MeshPhysicalMaterial({
    color: 0x070f1d, roughness: 0.16, metalness: 0.58,
    clearcoat: 0.45, clearcoatRoughness: 0.17,
  })
  const lens = alloy(0x204774, 0.13, 0.56)
  // Scan window, tapered bearing and heat sink below the cap.
  model.lathe([[0,332],[23,332],[32,338],[36,352],[36,359],[35,361],[34,362],
    [34,395],[38,397],[38,417],[0,417]], frame)
  model.lathe([[34,358],[34,360],[35.4,361],[36,367],[36,389],[35,394],[34,396]], glass)
  model.lathe([[36,355],[36.6,355.6],[36.6,357.4],[36,358]], bevel)
  for (let i = 0; i < 5; i++) {
    const y = 340 + 2.65 * i, r = 33.5 + 0.74 * i
    model.lathe([[r - 2,y],[r,y],[r,y+1],[r-2,y+1.5]], bezel)
  }
  // Downward-facing stereo camera. Distinct glass, bezel and aperture layers.
  const tilt = 0.83, sin = Math.sin(tilt), cos = Math.cos(tilt)
  model.add(new RoundedBoxGeometry(88, 19, 6, 4, 2.8), bezel, 0, 421.9, 57.5, tilt)
  for (const [x, r] of [[-34, 4.6],[-16, 3.1],[2, 3.5],[17.53, 4.8],[34, 4.6]]) {
    const eye = (radius: number, offset: number, m: Material) => {
      model.add(new CylinderGeometry(radius, radius, 0.55, 24), m, x,
        421.9 - sin * offset, 57.5 + cos * offset, halfPi + tilt)
    }
    eye(r + 0.6, 3, bevel)
    eye(r, 3.4, glass)
    eye(r * 0.61, 3.7, lens)
    eye(r * 0.39, 4, glass)
  }

  // The rim follows the changing depth of the original G1 shell.
  const side = [
    [0,444,76.8], [22,443,74.3], [40,439,69], [50,431,62], [54,421,53],
    [53,408,46.7], [51,393,46.5], [47,377,49.1], [42,363,50.8],
    [34,349,52.4], [23,339,53.9], [11,334,55.5], [0,333,56],
  ]
  const rim = new CatmullRomCurve3([
    ...side, ...side.slice(1,-1).reverse().map(([x,y,z]) => [-x,y,z]),
  ].map(([x,y,z]) => new Vector3(x,y,z)), true)
  const band = new CatmullRomCurve3([
    new Vector3(-42,406,48.3),new Vector3(-29,406,49.1),new Vector3(0,406,49.2),
    new Vector3(29,406,49.1),new Vector3(42,406,48.3),
  ])
  const led = new MeshBasicMaterial({ color: 0x72ddff, toneMapped: false })
  const glint = (opacity: number) => new MeshBasicMaterial({
    color: 0x238cff, transparent: true, opacity, blending: AdditiveBlending, toneMapped: false, depthWrite: false,
  })
  const frost = glint(0.48), glow = glint(0.08)
  for (const path of [rim, band]) {
    for (const [r, m] of [[1.35, led], [2.15, frost], [3.9, glow]] as const) {
      model.add(new TubeGeometry(path, path.closed ? 128 : 24, r, 8, path.closed), m)
    }
  }
  model.attach(torso)
}

function flanges(bodies: Group[]) {
  const socket = alloy(0x1c2027, 0.48, 0.3)
  const rim = alloy(0x555d65, 0.31, 0.78)
  const satin = alloy(0xb3b8c0, 0.38, 0.7)
  for (const prefix of ['left', 'right'] as const) {
    const sign = prefix === 'left' ? 1 : -1
    const knee = new Fittings()
    const out = sign * 34.65
    knee.add(new TorusGeometry(29.9, 0.6, 8, 64), rim, out, 0, 0, 0, halfPi)
    knee.add(new CylinderGeometry(29.4, 29.4, 0.8, 64), satin, out, 0, 0, 0, 0, halfPi)
    knee.add(new TorusGeometry(21.9, 0.34, 6, 64), rim, out + sign*0.26, 0, 0, 0, halfPi)
    const inside = new Fittings()
    inside.add(new TorusGeometry(21.1, 0.7, 8, 48), socket, -45.2*sign,-177.34,-78.273,0,halfPi)
    for (let i = 0; i < 6; i++) {
      const a = i * Math.PI / 3, y = Math.sin(a), z = Math.cos(a)
      knee.add(new CylinderGeometry(1.65,1.65,0.6,14), rim, out + sign*0.46, 25.5*y, 25.5*z, 0, 0, halfPi)
      knee.add(new CylinderGeometry(1.05,1.05,0.55,6), socket, out + sign*0.59, 25.5*y, 25.5*z, 0, 0, halfPi)
      inside.add(new CylinderGeometry(1.7,1.7,0.6,6), socket, -45.42*sign, 17*y-177.34, 17*z-78.273, 0, 0, halfPi)
    }
    knee.attach(bodies[PART_NAMES.indexOf(`${prefix}_knee_link`)])
    inside.attach(bodies[PART_NAMES.indexOf(`${prefix}_hip_yaw_link`)])
    const shoulder = new Fittings()
    shoulder.add(new TorusGeometry(18.7, .63, 8, 64), rim, 0, 0, 40.05)
    shoulder.add(new TorusGeometry(17.4, .23, 6, 64), satin, 0, 0, 40.33)
    for (let i = 0; i < 4; i++) {
      const a = Math.PI / 4 + i * halfPi
      shoulder.add(new CylinderGeometry(1.35,1.35,.5,12), rim, 14.6*Math.sin(a), 14.6*Math.cos(a), 40.59, halfPi)
    }
    shoulder.attach(bodies[PART_NAMES.indexOf(`${prefix}_shoulder_roll_link`)])
    const wrist = new Fittings()
    for (const side of [-1, 1]) {
      const x = sign * (side > 0 ? 20.6 : -22.6)
      wrist.add(new TorusGeometry(15.8, .5, 6, 48), socket, x, 0, 0, 0, halfPi)
      wrist.add(new CylinderGeometry(14.7,14.7,.7,40), rim, x, 0, 0, 0, 0, halfPi)
    }
    wrist.attach(bodies[PART_NAMES.indexOf(`${prefix}_wrist_pitch_link`)])
  }
}

export function addDetails(bodies: Group[]) {
  optics(bodies[TORSO])
  flanges(bodies)
}
