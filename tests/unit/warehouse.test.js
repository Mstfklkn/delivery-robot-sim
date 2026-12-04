import { describe, it, expect } from 'vitest'
import * as THREE from 'three'
import { Warehouse } from '../../src/environment/Warehouse.js'
import { ENVIRONMENT } from '../../src/utils/Constants.js'

describe('Warehouse', () => {
  const warehouse = new Warehouse()

  it('builds a floor of the configured size that receives shadows', () => {
    const floor = warehouse.root.getObjectByName('warehouse-floor')
    floor.geometry.computeBoundingBox()
    const size = floor.geometry.boundingBox.getSize(new THREE.Vector3())
    expect(size.x).toBeCloseTo(ENVIRONMENT.floorWidth)
    expect(size.z).toBeCloseTo(ENVIRONMENT.floorDepth)
    expect(size.y).toBeCloseTo(0)
    expect(floor.receiveShadow).toBe(true)
  })

  it('outlines the work cell with safety tape just outside its bounds', () => {
    const boundary = warehouse.root.getObjectByName('safety-boundary')
    expect(boundary.children).toHaveLength(4)
    const box = new THREE.Box3().setFromObject(boundary)
    const { minX, maxX, minY, maxY } = ENVIRONMENT.workArea
    const t = ENVIRONMENT.safetyTapeWidth
    expect(box.min.x).toBeCloseTo(minX - t)
    expect(box.max.x).toBeCloseTo(maxX + t)
    // world z = -y
    expect(box.min.z).toBeCloseTo(-(maxY + t))
    expect(box.max.z).toBeCloseTo(-(minY - t))
  })

  it('keeps all scenery outside the robot work cell', () => {
    const { minX, maxX, minY, maxY } = ENVIRONMENT.workArea
    const cell = new THREE.Box3(new THREE.Vector3(minX, 0.01, -maxY), new THREE.Vector3(maxX, 3, -minY))
    warehouse.root.updateMatrixWorld(true)
    const intruders = []
    warehouse.root.traverse((obj) => {
      if (!obj.isMesh || obj.isInstancedMesh || obj.name === 'warehouse-floor' || obj.parent?.name === 'safety-boundary') return
      if (new THREE.Box3().setFromObject(obj).intersectsBox(cell)) intruders.push(obj.name || obj.uuid)
    })
    expect(intruders).toEqual([])
  })

  it('draws rack boxes with a single instanced mesh', () => {
    const boxes = warehouse.root.getObjectByName('rack-boxes')
    expect(boxes.isInstancedMesh).toBe(true)
    expect(boxes.count).toBeGreaterThan(20)
  })

  it('is deterministic between loads', () => {
    const other = new Warehouse()
    const a = new THREE.Matrix4()
    const b = new THREE.Matrix4()
    warehouse.root.getObjectByName('rack-boxes').getMatrixAt(5, a)
    other.root.getObjectByName('rack-boxes').getMatrixAt(5, b)
    expect(a.equals(b)).toBe(true)
  })
})
