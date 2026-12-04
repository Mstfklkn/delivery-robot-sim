import { describe, it, expect } from 'vitest'
import * as THREE from 'three'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { DEFAULT_ROUTE } from '../../src/environment/routes.js'
import { TrackMesh } from '../../src/environment/TrackMesh.js'

/** Centroids of all triangles of a mesh, converted back to ground-plane (x, y). */
function triangleCentroids(mesh) {
  const pos = mesh.geometry.getAttribute('position')
  const index = mesh.geometry.getIndex()
  const count = index ? index.count : pos.count
  const at = (i) => (index ? index.getX(i) : i)
  const out = []
  for (let i = 0; i < count; i += 3) {
    let x = 0
    let z = 0
    for (let k = 0; k < 3; k++) {
      x += pos.getX(at(i + k))
      z += pos.getZ(at(i + k))
    }
    out.push({ x: x / 3, y: -z / 3 })
  }
  return out
}

describe('TrackMesh renders the same geometry the sensors sample', () => {
  const track = buildTrack(DEFAULT_ROUTE)
  const mesh = new TrackMesh(track)

  it('every rendered tape triangle lies on track the sensors read as black', () => {
    const tape = mesh.root.getObjectByName('track-tape')
    const centroids = triangleCentroids(tape)
    expect(centroids.length).toBeGreaterThan(50)
    for (const c of centroids) expect(track.isBlackAt(c.x, c.y)).toBe(true)
  })

  it('renders markers that the sensors also detect', () => {
    const markers = mesh.root.getObjectByName('track-markers')
    for (const c of triangleCentroids(markers)) expect(track.markerAt(c.x, c.y)).not.toBeNull()
  })

  it('places direction arrows beside the line, outside the black tape', () => {
    const arrows = mesh.root.getObjectByName('track-arrows')
    const centroids = triangleCentroids(arrows)
    expect(centroids.length).toBeGreaterThan(5)
    for (const c of centroids) expect(track.isBlackAt(c.x, c.y)).toBe(false)
  })

  it('lays the tape flat on the floor, above the white mat', () => {
    const tape = mesh.root.getObjectByName('track-tape')
    const mat = mesh.root.getObjectByName('track-mat')
    tape.geometry.computeBoundingBox()
    mat.geometry.computeBoundingBox()
    expect(tape.geometry.boundingBox.max.y - tape.geometry.boundingBox.min.y).toBeLessThan(1e-9)
    expect(tape.geometry.boundingBox.min.y).toBeGreaterThan(mat.geometry.boundingBox.max.y)
  })

  it('adds station decals for start, end and the delivery marker', () => {
    const names = mesh.root.children.map((c) => c.name)
    expect(names).toEqual(expect.arrayContaining(['station-START', 'station-END', 'station-DELIVERY']))
  })

  it('disposes without errors', () => {
    expect(() => new TrackMesh(track).dispose()).not.toThrow()
  })

  it('handles tracks without a mat or markers', () => {
    const plain = new TrackMesh(buildTrack({
      lineWidth: 0.02,
      paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'right', radius: 0.3, angle: 45 }] }],
    }))
    expect(plain.root.getObjectByName('track-mat')).toBeUndefined()
    expect(plain.root.getObjectByName('track-markers')).toBeUndefined()
    expect(plain.root.getObjectByName('track-tape')).toBeInstanceOf(THREE.Mesh)
  })
})
