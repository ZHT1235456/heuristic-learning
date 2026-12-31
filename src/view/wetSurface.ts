import {
  BufferGeometry, DataTexture, Float32BufferAttribute, LinearFilter,
  LinearMipmapLinearFilter, RepeatWrapping,
} from 'three'

export const STONE = {width: 1.14, length: .88, offset: -.08}

/** Batched stone panels, in metres. The top lies in the contact plane.
 * The narrow recessed bevels are visual detail below that plane. */
export function stonePanels() {
  const vertices: number[] = [], triangles: number[] = []
  const {width, length, offset} = STONE
  for (let i = -8; i <= 8; i++) {
    for (let j = -10; j <= 10; j++) {
      const base = vertices.length / 3
      const x = i * width, z = j * length + offset
      for (const [inset, y] of [[.003, 0], [.0013, -.00025], [.00065, -.0013], [0, -.0013]]) {
        const a = width / 2 - inset, b = length / 2 - inset
        vertices.push(x - a, y, z - b, x - a, y, z + b, x + a, y, z + b, x + a, y, z - b)
      }
      triangles.push(base, base + 1, base + 2, base + 2, base + 3, base)
      for (let edge = base; edge < base + 12; edge += 4) {
        for (let k = 0; k < 4; k++) {
          const a = edge + k, b = edge + (k + 1) % 4
          triangles.push(a, a + 4, b, b, a + 4, b + 4)
        }
      }
    }
  }
  const surface = new BufferGeometry()
  surface.setAttribute('position', new Float32BufferAttribute(vertices, 3))
  surface.setIndex(triangles)
  return surface
}

/** A tileable four-channel roughness field. Filtered mip levels keep the
 * mineral grain and individual water paths stable at grazing angles. */
export function mineralTexture() {
  const size = 512, pixels = new Uint8Array(4 * size * size)
  let seed = 7411
  function random() {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0
    return seed / 4294967296
  }
  const field = new Float32Array(size * size)
  const smooth = (x: number) => x * x * (3 - 2 * x)
  function layer(n: number, weight: number) {
    const cells = Float32Array.from({length: n * n}, () => random() - .5)
    for (let y = 0; y < size; y++) {
      const b = y * n / size, y0 = Math.floor(b), y1 = (y0 + 1) % n
      const v = smooth(b - y0)
      for (let x = 0; x < size; x++) {
        const a = x * n / size, x0 = Math.floor(a), x1 = (x0 + 1) % n
        const u = smooth(a - x0)
        const low = cells[y0 * n + x0] * (1 - u) + cells[y0 * n + x1] * u
        const high = cells[y1 * n + x0] * (1 - u) + cells[y1 * n + x1] * u
        field[y * size + x] += weight * (low * (1 - v) + high * v)
      }
    }
  }
  for (let channel = 0; channel < 3; ++channel) {
    field.fill(0)
    const scale = [5, 11, 29][channel]
    for (let i = 0; (scale << i) <= size; i++) layer(scale << i, .62 * .62 ** i)
    for (let k = 0; k < field.length; k++) {
      pixels[4 * k + channel] = Math.min(255, Math.max(0, Math.round(127.5 + field[k] * 255)))
    }
  }
  for (let i = 3; i < pixels.length; i += 4) pixels[i] = random() * 256
  const map = new DataTexture(pixels, size, size)
  map.wrapS = map.wrapT = RepeatWrapping
  map.magFilter = LinearFilter
  map.minFilter = LinearMipmapLinearFilter
  map.generateMipmaps = true
  map.anisotropy = 4
  map.needsUpdate = true
  return map
}
