import { Mesh, PerspectiveCamera, Scene, ShaderMaterial, Vector3, WebGLRenderer } from 'three'
import type { Motion } from '../sim/physics.ts'
import { RAD } from '../sim/model.ts'
import type { Robot } from './robot.ts'
import { footSpray } from './spray.ts'
import { floorReflection } from './reflection.ts'
import { mineralTexture, stonePanels, STONE } from './wetSurface.ts'
import fragmentShader from './wet.frag?raw'

const vertexShader = /* glsl */`
uniform mat4 mirrorView;
varying vec3 vSurface;
varying vec3 vWorld;
varying vec4 vMirror;
void main() {
  vec4 world = modelMatrix * vec4(position, 1.);
  vSurface = position;
  vWorld = world.xyz;
  vMirror = mirrorView * world;
  gl_Position = projectionMatrix * viewMatrix * world;
}
`

export function wetFloor(scene: Scene, camera: PerspectiveCamera, robot: Robot) {
  const mirror = floorReflection(scene, robot)
  const spray = footSpray(scene)
  const normal = new Vector3()
  const skin = new ShaderMaterial({
    vertexShader, fragmentShader, toneMapped: false, transparent: true,
    uniforms: {
      incline: {value: [1, 0]}, elapsed: {value: 0},
      rock: {value: mineralTexture()}, panel: {value: new Vector3(STONE.width, STONE.length, STONE.offset)},
      mirrorView: {value: mirror.viewProjection}, reflection: {value: mirror.texture},
      center: {value: robot.com}, footL: {value: robot.leftFoot.position}, footR: {value: robot.rightFoot.position},
    },
  })
  const tiles = new Mesh(stonePanels(), skin)
  tiles.renderOrder = -30
  scene.add(tiles)

  function setMotion(motion: Motion) {
    spray.setMotion(motion)
    tiles.visible = motion.ground.finish === 'wet'
    const angle = motion.ground.slope * RAD
    tiles.rotation.x = -angle
    normal.set(0, Math.cos(angle), -Math.sin(angle))
    skin.uniforms.incline.value = [normal.y, -normal.z]
  }

  function render(renderer: WebGLRenderer, ms: number) {
    if (!tiles.visible) return
    spray.draw(ms)
    skin.uniforms.elapsed.value = ms / 1000
    mirror.render(renderer, camera, normal)
  }
  return {setMotion, render}
}
