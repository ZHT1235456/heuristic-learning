import {
  InstancedMesh, ShaderMaterial, Object3D, Quaternion, Scene, SphereGeometry, Vector3,
} from 'three'
import { CHANNEL, DT, LEFT_FOOT, RAD, RIGHT_FOOT, STRIDE } from '../sim/model.ts'
import type { Motion } from '../sim/physics.ts'

interface Drop {
  origin: Vector3
  velocity: Vector3
  radius: number
  ms: number
}

const UP = new Vector3(0, 1, 0)
const RIGHT = new Vector3(1, 0, 0)
const GRAVITY = 9.81
const PER_IMPACT = 14
const PER_PUSH = 6

/** Read the trajectories of the eight 5 mm contact spheres in g1.xml.
 * All spray is a visual response to those contacts, in slope coordinates.
 * The replay has no mutable particle clock and never writes to the solver. */
export function sprayEvents({frames, liftoff, touchdown, duration, ground}: Motion) {
  const drops: Drop[] = []
  if (ground.finish !== 'wet') return drops
  const angle = ground.slope * RAD
  const tilt = new Quaternion().setFromAxisAngle(RIGHT, angle)
  const rotation = new Quaternion(), ankle = new Vector3()
  let seed = 1837
  const random = () => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0
    return seed / 4294967296
  }
  for (const foot of [LEFT_FOOT, RIGHT_FOOT]) {
    for (const side of [-1, 1]) for (const toe of [false, true]) {
      function read(t: number) {
        const i = t * STRIDE + CHANNEL.pose + foot * 7
        const x = side * (toe ? .030 : .025), z = toe ? .12 : -.05
        rotation.fromArray(frames, i + 3).normalize()
        return new Vector3(x, -.030, z).applyQuaternion(rotation)
          .add(ankle.fromArray(frames, i)).applyQuaternion(tilt)
      }
      for (const landing of [false, true]) {
        const start = landing ? touchdown : liftoff - 1
        // Only emit at a measured contact at that end of the flight.
        for (let offset = 0; offset <= (landing ? 84 : 28); offset++) {
          const ms = start + (landing ? offset : -offset)
          if (ms < 8 || ms + 8 > duration) break
          const point = read(ms)
          if (point.y > .005001) continue
          const before = read(ms - 7), after = read(ms + 7)
          const speed = landing ? (before.y - point.y) / .007 : (after.y - point.y) / .007
          const force = Math.min(1, Math.max(0, speed) / 3.7)
          if (force < .045) break
          const count = Math.ceil((landing ? PER_IMPACT : PER_PUSH) * Math.sqrt(force))
          const drift = (after.z - before.z) / .014
          for (let i = 0; i < count; i++) {
            const direction = (toe ? .63 : -.63) + (random() - .5) * 2.2
            const outward = new Vector3(side * Math.cos(direction), 0, Math.sin(direction))
            const origin = point.clone().addScaledVector(outward, .008 + random() * .013)
            origin.y = .0002
            const velocity = outward.multiplyScalar((.35 + random() * 1.55) * (.33 + .67 * force))
            velocity.y = (.18 + random() * (landing ? 1.04 : .68)) * (.5 + .5 * force)
            velocity.z += .16 * drift
            const delay = Math.round(12 * random())
            drops.push({origin, velocity, ms: ms + delay, radius: .0009 + .0026 * random() ** 2})
          }
          break
        }
      }
    }
  }
  return drops
}

// A drop refracts a small, inverted view of the studio. Approximate the
// back surface by a sphere and the lighting by two broad sources. Keep the
// underlying paving visible without a full-frame transmission render pass.
function dropMaterial() {
  return new ShaderMaterial({
    transparent: true, depthWrite: false, toneMapped: false,
    vertexShader: /* glsl */`
      varying vec3 vNormal, vEye;
      void main() {
        mat3 a = mat3(instanceMatrix);
        vec3 scale2 = vec3(dot(a[0],a[0]), dot(a[1],a[1]), dot(a[2],a[2]));
        vNormal = mat3(modelMatrix) * a * (normal / scale2);
        vec4 world = modelMatrix * instanceMatrix * vec4(position, 1.);
        vEye = cameraPosition - world.xyz;
        gl_Position = projectionMatrix * viewMatrix * world;
      }
    `,
    fragmentShader: /* glsl */`
      varying vec3 vNormal, vEye;
      void main() {
        vec3 n = normalize(vNormal), eye = normalize(vEye);
        vec3 ray = reflect(-eye, n);
        vec3 inside = refract(-eye, n, .75);
        vec3 back = n - 2. * dot(n, inside) * inside;
        vec3 through = refract(inside, -back, 1. / .75);
        float rim = pow(1. - clamp(dot(n,eye), 0., 1.), 3.);
        float sky = smoothstep(-.29, .34, through.y);
        float light = smoothstep(.84, .96, dot(ray, normalize(vec3(-.5, .8, .25))))
          + .7 * smoothstep(.94, 1., dot(ray, normalize(vec3(.1, .3, -1.))));
        float small = smoothstep(.45, 1.25, length(fwidth(n)));
        vec3 tint = mix(vec3(.10,.17,.21), vec3(.89,.96,1.), sky);
        float shine = min(1., .63 * rim + light + .42 * small);
        gl_FragColor = vec4(mix(tint, vec3(1.), shine), min(1., .44 + .27 * sky + .45 * shine));
      }
    `,
  })
}

export function footSpray(scene: Scene) {
  const drops = new InstancedMesh(new SphereGeometry(1, 14, 10), dropMaterial(), 8 * (PER_IMPACT + PER_PUSH))
  drops.frustumCulled = false
  drops.visible = false
  scene.add(drops)
  const model = new Object3D(), downward = new Vector3(), direction = new Vector3()
  let events: Drop[] = []
  function setMotion(m: Motion) {
    events = sprayEvents(m)
    drops.visible = false
    drops.rotation.x = -m.ground.slope * RAD
    downward.set(0, -GRAVITY, 0).applyAxisAngle(RIGHT, -drops.rotation.x)
  }
  function draw(ms: number) {
    let n = 0
    for (const {ms: birth, origin, velocity, radius} of events) {
      const time = (ms - birth) * DT
      if (time < 0 || time > .3) continue
      model.position.copy(origin).addScaledVector(velocity, time).addScaledVector(downward, .5 * time * time)
      if (model.position.y < 0) continue
      direction.copy(velocity).addScaledVector(downward, time)
      const stretch = 1 + .32 * direction.lengthSq()
      // Preserve the drop's volume while stretching it along its velocity.
      const width = radius / Math.sqrt(stretch)
      model.quaternion.setFromUnitVectors(UP, direction.normalize())
      model.scale.set(width, radius * stretch, width)
      model.updateMatrix()
      drops.setMatrixAt(n++, model.matrix)
    }
    drops.visible = n > 0
    drops.count = n
    if (n) drops.instanceMatrix.needsUpdate = true
  }
  return {setMotion, draw}
}
