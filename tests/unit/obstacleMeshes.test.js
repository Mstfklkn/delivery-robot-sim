import { describe, it, expect } from 'vitest'
import * as THREE from 'three'
import { ObstacleField } from '../../src/environment/ObstacleField.js'
import { ObstacleMeshes } from '../../src/environment/ObstacleMeshes.js'
import { DEFAULT_OBSTACLES } from '../../src/environment/routes.js'

const Z = 0.082 // sensor height

describe('ObstacleMeshes match the sensing geometry', () => {
  it('Three.js raycasts against the rendered proxies agree with the analytic ObstacleField raycast', () => {
    const field = new ObstacleField(DEFAULT_OBSTACLES)
    const meshes = new ObstacleMeshes(field)
    meshes.sync()
    meshes.root.updateMatrixWorld(true)
    const raycaster = new THREE.Raycaster()
    for (const o of field.obstacles) {
      // From 1 m away, aim at the obstacle centre at sensor height, from 5 directions
      for (const a of [0, 1.1, 2.3, 3.7, 5.2]) {
        const ox = o.x + Math.cos(a)
        const oy = o.y + Math.sin(a)
        const dx = (o.x - ox)
        const dy = (o.y - oy)
        const analytic = new ObstacleField([{ ...o, motion: undefined }]).raycast(ox, oy, dx, dy, 5, Z, 1e9)
        raycaster.set(new THREE.Vector3(ox, Z, -oy), new THREE.Vector3(dx, 0, -dy))
        const hits = raycaster.intersectObjects(meshes.proxies(), false).filter((h) => h.object.userData.obstacleId === o.id)
        expect(hits.length, o.id).toBeGreaterThan(0)
        expect(hits[0].distance, `${o.id} @${a}`).toBeCloseTo(analytic, 3)
      }
    }
  })

  it('follows moving obstacles, visibility changes, additions and removals', () => {
    const field = new ObstacleField(DEFAULT_OBSTACLES)
    const meshes = new ObstacleMeshes(field)
    field.update(4)
    meshes.sync()
    const cart = field.get('cart')
    const mesh = meshes.groupFor('cart')
    expect(mesh.position.x).toBeCloseTo(cart.x)
    expect(mesh.position.z).toBeCloseTo(-cart.y)
    field.setVisible('cart', false)
    meshes.sync()
    expect(meshes.groupFor('cart').visible).toBe(false)
    const id = field.add({ type: 'box', x: 0, y: 0, length: 0.2, width: 0.2, height: 0.3, kind: 'test' })
    meshes.sync()
    expect(meshes.groupFor(id)).toBeDefined()
    field.remove(id)
    meshes.sync()
    expect(meshes.groupFor(id)).toBeUndefined()
  })

  it('highlights the obstacle that produced the echo', () => {
    const field = new ObstacleField(DEFAULT_OBSTACLES)
    const meshes = new ObstacleMeshes(field)
    meshes.sync()
    meshes.highlight('pallet', 'OBSTACLE_STOP')
    expect(meshes.highlighted).toBe('pallet')
    expect(meshes.groupFor('pallet').userData.proxy.material.emissive.getHex()).not.toBe(0)
    meshes.highlight(null)
    expect(meshes.groupFor('pallet').userData.proxy.material.emissive.getHex()).toBe(0)
    expect(() => meshes.dispose()).not.toThrow()
  })
})
