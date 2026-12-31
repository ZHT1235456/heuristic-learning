import {
  Color, Light, LinearMipmapLinearFilter, Matrix4, PerspectiveCamera, Plane, Scene,
  Vector2, Vector3, Vector4, WebGLRenderer, WebGLRenderTarget,
} from 'three'
import type { Robot } from './robot.ts'

// Only the actual articulated meshes and studio lights are visible from
// below the surface. No floor, HUD, shadows on the floor or trajectory.
const MIRROR_LAYER = 1

export function floorReflection(scene: Scene, robot: Robot) {
  const target = new WebGLRenderTarget(1, 1, {
    generateMipmaps: true, minFilter: LinearMipmapLinearFilter,
  })
  const mirror = new PerspectiveCamera()
  mirror.layers.set(MIRROR_LAYER)
  robot.root.traverse(part => part.layers.enable(MIRROR_LAYER))
  scene.traverse(obj => { if (obj instanceof Light) obj.layers.enable(MIRROR_LAYER) })

  const viewProjection = new Matrix4()
  const size = new Vector2(), background = new Color()
  const forward = new Vector3(), plane = new Plane()
  const clip = new Vector4(), corner = new Vector4()

  function render(renderer: WebGLRenderer, camera: PerspectiveCamera, normal: Vector3) {
    renderer.getDrawingBufferSize(size)
    const scale = Math.min(.56, 960 / size.x, 640 / size.y)
    target.setSize(Math.max(1, Math.round(size.x * scale)), Math.max(1, Math.round(size.y * scale)))

    camera.updateMatrixWorld()
    mirror.position.copy(camera.position).reflect(normal)
    mirror.up.copy(camera.up).reflect(normal)
    camera.getWorldDirection(forward).reflect(normal)
    mirror.lookAt(forward.add(mirror.position))
    mirror.updateMatrixWorld()
    mirror.projectionMatrix.copy(camera.projectionMatrix)
    viewProjection.multiplyMatrices(mirror.projectionMatrix, mirror.matrixWorldInverse)

    // Move the near plane onto the wet surface. A sole compressing the
    // contact model must not be reflected from underneath the stone.
    plane.set(normal, 0).applyMatrix4(mirror.matrixWorldInverse)
    clip.set(plane.normal.x, plane.normal.y, plane.normal.z, plane.constant)
    corner.set(Math.sign(clip.x), Math.sign(clip.y), 1, 1).applyMatrix4(camera.projectionMatrixInverse)
    const denominator = clip.dot(corner)
    if (denominator > .0001) {
      clip.multiplyScalar(2 / denominator)
      const p = mirror.projectionMatrix.elements
      p[2] = clip.x
      p[6] = clip.y
      p[10] = clip.z + 1
      p[14] = clip.w
    }
    mirror.projectionMatrixInverse.copy(mirror.projectionMatrix).invert()

    const previous = renderer.getRenderTarget(), alpha = renderer.getClearAlpha()
    renderer.getClearColor(background)
    try {
      renderer.setRenderTarget(target)
      renderer.setClearColor(0, 0)
      renderer.render(scene, mirror)
    } finally {
      renderer.setRenderTarget(previous)
      renderer.setClearColor(background, alpha)
    }
  }

  return {texture: target.texture, viewProjection, render}
}
