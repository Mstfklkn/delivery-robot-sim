/**
 * Static warehouse scenery: concrete floor, walls, pallet racking, columns, light fixtures
 * and the hazard-taped robot work cell. Purely visual — the work-cell bounds are exported
 * from Constants.ENVIRONMENT for the safety logic.
 */
import * as THREE from 'three'
import { ENVIRONMENT } from '../utils/Constants.js'
import { groundToWorld } from '../render/coords.js'
import { createConcreteTexture, createHazardTexture } from './textures.js'

const RACK_BAY_WIDTH = 2.7
const RACK_DEPTH = 1.1
const RACK_LEVELS = [0.15, 1.6, 3.05]
const RACK_HEIGHT = 4.6

/** Deterministic PRNG so the scenery looks the same on every load. */
function mulberry32(seed) {
  let a = seed
  return () => {
    a = (a + 0x6d2b79f5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

export class Warehouse {
  constructor() {
    this.root = new THREE.Group()
    this.root.name = 'warehouse'
    this.random = mulberry32(42)
    this.materials = {
      wall: new THREE.MeshStandardMaterial({ color: 0x5b6470, roughness: 0.9 }),
      kick: new THREE.MeshStandardMaterial({ color: 0xf2b705, roughness: 0.7 }),
      upright: new THREE.MeshStandardMaterial({ color: 0x1f4e9c, roughness: 0.5, metalness: 0.4 }),
      beam: new THREE.MeshStandardMaterial({ color: 0xe8651a, roughness: 0.5, metalness: 0.3 }),
      pallet: new THREE.MeshStandardMaterial({ color: 0x9c7a4c, roughness: 0.9 }),
      box: new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.85 }),
      column: new THREE.MeshStandardMaterial({ color: 0x8a939e, roughness: 0.4, metalness: 0.6 }),
      lamp: new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xfff6e0, emissiveIntensity: 1.6 }),
      lampHousing: new THREE.MeshStandardMaterial({ color: 0x30353b, roughness: 0.6 }),
    }
    this.buildFloor()
    this.buildWalls()
    this.buildRacks()
    this.buildColumns()
    this.buildLightFixtures()
    this.buildSafetyBoundary()
  }

  buildFloor() {
    const { floorWidth, floorDepth } = ENVIRONMENT
    const texture = createConcreteTexture()
    const material = new THREE.MeshStandardMaterial({ color: 0xb9bcc0, roughness: 0.85, metalness: 0.0 })
    if (texture) {
      texture.wrapS = texture.wrapT = THREE.RepeatWrapping
      texture.repeat.set(floorWidth / 4, floorDepth / 4)
      material.map = texture
    }
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(floorWidth, floorDepth).rotateX(-Math.PI / 2), material)
    floor.name = 'warehouse-floor'
    floor.receiveShadow = true
    this.root.add(floor)
    this.floor = floor
  }

  buildWalls() {
    const { floorWidth: w, floorDepth: d, wallHeight: h } = ENVIRONMENT
    const walls = [
      { size: [w, h, 0.2], pos: [0, h / 2, -d / 2] }, // back
      { size: [0.2, h, d], pos: [-w / 2, h / 2, 0] }, // left
      { size: [0.2, h, d], pos: [w / 2, h / 2, 0] }, // right
    ]
    for (const { size, pos } of walls) {
      const wall = new THREE.Mesh(new THREE.BoxGeometry(...size), this.materials.wall)
      wall.position.set(...pos)
      wall.receiveShadow = true
      this.root.add(wall)
      const kick = new THREE.Mesh(new THREE.BoxGeometry(size[0] + 0.02, 0.6, size[2] + 0.02), this.materials.kick)
      kick.position.set(pos[0], 0.3, pos[2])
      this.root.add(kick)
    }
  }

  /** Pallet racking along the back and side walls, boxes drawn with one InstancedMesh. */
  buildRacks() {
    const { floorWidth: w, floorDepth: d } = ENVIRONMENT
    const bays = []
    for (let i = 0; i < 7; i++) {
      bays.push({ x: -w / 2 + 1.6 + i * RACK_BAY_WIDTH + RACK_BAY_WIDTH / 2, z: -d / 2 + 0.2 + RACK_DEPTH / 2, rot: 0 })
    }
    for (const side of [-1, 1]) {
      for (let i = 0; i < 3; i++) {
        bays.push({ x: side * (w / 2 - 0.2 - RACK_DEPTH / 2), z: -3.5 + i * RACK_BAY_WIDTH, rot: Math.PI / 2 })
      }
    }

    const boxes = []
    bays.forEach((bay) => this.buildRackBay(bay, boxes))

    const boxMesh = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), this.materials.box, boxes.length)
    const palette = [0xc8a170, 0xb88e5a, 0xd8b98a, 0xa97d4f, 0x6c8fb3, 0xe0d2b4]
    const matrix = new THREE.Matrix4()
    const color = new THREE.Color()
    boxes.forEach((b, i) => {
      matrix.compose(b.position, new THREE.Quaternion().setFromEuler(new THREE.Euler(0, b.rot, 0)), b.scale)
      boxMesh.setMatrixAt(i, matrix)
      boxMesh.setColorAt(i, color.setHex(palette[Math.floor(this.random() * palette.length)]))
    })
    boxMesh.name = 'rack-boxes'
    this.root.add(boxMesh)
  }

  buildRackBay({ x, z, rot }, boxes) {
    const bay = new THREE.Group()
    bay.position.set(x, 0, z)
    bay.rotation.y = rot
    const halfW = RACK_BAY_WIDTH / 2 - 0.05
    const halfD = RACK_DEPTH / 2 - 0.04
    for (const ux of [-halfW, halfW]) {
      for (const uz of [-halfD, halfD]) {
        const upright = new THREE.Mesh(new THREE.BoxGeometry(0.08, RACK_HEIGHT, 0.08), this.materials.upright)
        upright.position.set(ux, RACK_HEIGHT / 2, uz)
        bay.add(upright)
      }
    }
    for (const level of RACK_LEVELS) {
      for (const bz of [-halfD, halfD]) {
        const beam = new THREE.Mesh(new THREE.BoxGeometry(RACK_BAY_WIDTH - 0.1, 0.12, 0.05), this.materials.beam)
        beam.position.set(0, level + 0.06, bz)
        bay.add(beam)
      }
      for (const px of [-0.62, 0.62]) {
        const pallet = new THREE.Mesh(new THREE.BoxGeometry(1.1, 0.14, 0.95), this.materials.pallet)
        pallet.position.set(px, level + 0.19, 0)
        bay.add(pallet)
        const sx = 0.8 + this.random() * 0.25
        const sy = 0.5 + this.random() * 0.6
        const sz = 0.7 + this.random() * 0.2
        const local = new THREE.Vector3(px, level + 0.26 + sy / 2, 0)
        const world = local.applyAxisAngle(new THREE.Vector3(0, 1, 0), rot).add(new THREE.Vector3(x, 0, z))
        boxes.push({ position: world, scale: new THREE.Vector3(sx, sy, sz), rot })
      }
    }
    bay.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true })
    this.root.add(bay)
  }

  buildColumns() {
    const hazard = createHazardTexture()
    const bandMaterial = hazard
      ? new THREE.MeshStandardMaterial({ map: hazard, roughness: 0.7 })
      : this.materials.kick
    for (const x of [-6.5, 6.5]) {
      for (const z of [-4.5, 4.5]) {
        const column = new THREE.Mesh(new THREE.BoxGeometry(0.35, ENVIRONMENT.wallHeight, 0.35), this.materials.column)
        column.position.set(x, ENVIRONMENT.wallHeight / 2, z)
        column.castShadow = column.receiveShadow = true
        const band = new THREE.Mesh(new THREE.BoxGeometry(0.4, 1.0, 0.4), bandMaterial)
        band.position.set(x, 0.5, z)
        this.root.add(column, band)
      }
    }
  }

  buildLightFixtures() {
    for (const x of [-6, -2, 2, 6]) {
      for (const z of [-4, 0, 4]) {
        const housing = new THREE.Mesh(new THREE.BoxGeometry(1.8, 0.08, 0.3), this.materials.lampHousing)
        housing.position.set(x, ENVIRONMENT.wallHeight - 0.2, z)
        const lamp = new THREE.Mesh(new THREE.BoxGeometry(1.7, 0.02, 0.2), this.materials.lamp)
        lamp.position.set(x, ENVIRONMENT.wallHeight - 0.25, z)
        this.root.add(housing, lamp)
      }
    }
  }

  /** Yellow/black hazard tape outlining the robot work cell. */
  buildSafetyBoundary() {
    const { minX, maxX, minY, maxY } = ENVIRONMENT.workArea
    const t = ENVIRONMENT.safetyTapeWidth
    const texture = createHazardTexture()
    const group = new THREE.Group()
    group.name = 'safety-boundary'
    const strips = [
      { cx: (minX + maxX) / 2, cy: maxY + t / 2, len: maxX - minX + 2 * t, horizontal: true },
      { cx: (minX + maxX) / 2, cy: minY - t / 2, len: maxX - minX + 2 * t, horizontal: true },
      { cx: minX - t / 2, cy: (minY + maxY) / 2, len: maxY - minY, horizontal: false },
      { cx: maxX + t / 2, cy: (minY + maxY) / 2, len: maxY - minY, horizontal: false },
    ]
    for (const s of strips) {
      const material = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.6 })
      if (texture) {
        const map = texture.clone()
        map.wrapS = map.wrapT = THREE.RepeatWrapping
        map.repeat.set(s.len / 0.4, 1)
        map.needsUpdate = true
        material.map = map
      } else {
        material.color.setHex(0xf2b705)
      }
      const geometry = new THREE.PlaneGeometry(s.len, t).rotateX(-Math.PI / 2)
      if (!s.horizontal) geometry.rotateY(Math.PI / 2)
      const strip = new THREE.Mesh(geometry, material)
      const w = groundToWorld(s.cx, s.cy, 0.002)
      strip.position.set(w.x, w.y, w.z)
      strip.receiveShadow = true
      group.add(strip)
    }
    this.root.add(group)
  }
}
