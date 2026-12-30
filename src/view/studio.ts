import {
  BoxGeometry, Color, DirectionalLight, DoubleSide, HemisphereLight,
  Mesh, MeshBasicMaterial, PMREMGenerator, Scene, Vector3, WebGLRenderer,
} from 'three'

/** Photographic soft boxes are baked once into a small specular environment. */
export function lightStudio(scene: Scene, renderer: WebGLRenderer) {
  const studio = new Scene()
  studio.background = new Color(0.24, 0.255, 0.285)
  const box = new BoxGeometry(1, 1, 1)
  const cards: MeshBasicMaterial[] = []

  function card(x: number, y: number, z: number, w: number, h: number, brightness: number, tint = 0xffffff) {
    const mat = new MeshBasicMaterial({color: new Color(tint).multiplyScalar(brightness), side: DoubleSide})
    const mesh = new Mesh(box, mat)
    mesh.position.set(x, y, z)
    mesh.scale.set(w, h, 0.02)
    mesh.lookAt(0, 0, 0)
    cards.push(mat)
    studio.add(mesh)
  }
  card(0, -6, 0, 23, 18, 0.48, 0xf3f3f5)
  card(0, 7, -2, 10, 8, 2.45)
  card(-5, 3.2, 4, 5.8, 6, 5.0, 0xfff8ef)
  card(6, 1.9, 2.4, 1.4, 6, 3.9, 0xe2efff)
  card(3, 4, -5, 7, 3, 5.2, 0xe6f4ff)
  card(-5, 0, -4, 1.6, 7, 2.9)
  card(0.2, 2, 5, 5, 0.12, 1.8)
  card(0, -0.3, 6, 9, 2.7, 0.04)
  card(6, -1.4, -1, 3, 6, 0.04)
  const generator = new PMREMGenerator(renderer)
  const env = generator.fromScene(studio, 0.02, 0.1, 40, {size: 128})
  scene.environment = env.texture
  scene.environmentIntensity = 0.59
  box.dispose()
  for (const m of cards) m.dispose()
  generator.dispose()

  const sky = new HemisphereLight(0xf0f5ff, 0xd8d6ce, 0.56)
  const key = new DirectionalLight(0xfff4e7, 2.16)
  key.position.set(-2.4, 5.8, 3.3)
  key.target.position.set(0, 0.65, -0.22)
  key.castShadow = true
  key.shadow.mapSize.set(1536, 1536)
  Object.assign(key.shadow.camera, {left: -1.8, right: 1.8, bottom: -1.95, top: 1.95, near: 2, far: 12})
  key.shadow.camera.updateProjectionMatrix()
  key.shadow.normalBias = 0.0017
  key.shadow.bias = -0.00013
  key.shadow.radius = 4
  key.shadow.blurSamples = 8
  const rim = new DirectionalLight(0xe7efff, 1.46)
  rim.position.copy(new Vector3(1.75, 2.2, -4))
  const fill = new DirectionalLight(0xdde9fb, 0.52)
  fill.position.set(3, 1.8, 2)
  scene.add(sky, key, key.target, rim, fill)
  return () => { env.dispose(); key.dispose(); rim.dispose(); fill.dispose(); sky.dispose() }
}
