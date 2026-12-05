/**
 * Three.js view of the packages and the package stations. Purely visual: every frame it
 * copies each package's world pose from the registry (a carried package's pose is derived
 * from the robot's pose, so it moves rigidly with the gripper).
 *
 *   package       cardboard box (exact physical size) with a tape band; its edge outline
 *                 and the indicator on top are coloured by package state
 *   pickup slot   dashed square where packages wait
 *   drop zone     outline of the delivery surface; turns green once a package is delivered on it
 */
import * as THREE from 'three'
import { PACKAGE_STATES as P } from '../packages/Package.js'

export const PACKAGE_STATE_COLORS = Object.freeze({
  [P.AVAILABLE]: 0x00e676,
  [P.APPROACHING]: 0xffab00,
  [P.GRABBED]: 0x29b6f6,
  [P.CARRIED]: 0x2979ff,
  [P.DELIVERED]: 0xd500f9,
  [P.FAILED]: 0xff1744,
})
const ZONE_COLOR = 0xff9100
const ZONE_DONE_COLOR = 0x00e676
const SLOT_COLOR = 0x80deea
const FLOOR = 0.0026

/** Closed outline of a w × l rectangle on the floor, centred at the origin (local frame). */
function rectangleOutline(length, width, material, dashed = false) {
  const hl = length / 2
  const hw = width / 2
  const points = [[-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw], [-hl, -hw]].map(([x, y]) => new THREE.Vector3(x, FLOOR, -y))
  const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material)
  if (dashed) line.computeLineDistances()
  return line
}

export class PackageMeshes {
  /**
   * @param {import('../packages/PackageRegistry.js').PackageRegistry} registry
   * @param {{pickups: object, dropZones: object}} layout - resolved package layout
   */
  constructor(registry, layout) {
    this.registry = registry
    this.root = new THREE.Group()
    this.root.name = 'packages'
    this.groups = new Map()
    this.cardboard = new THREE.MeshStandardMaterial({ color: 0xc8a26b, roughness: 0.85 })
    this.tape = new THREE.MeshStandardMaterial({ color: 0xe8dcc0, roughness: 0.5 })
    this.zones = new Map()
    this.buildStations(layout)
    this.sync()
  }

  buildStations(layout) {
    for (const slot of Object.values(layout.pickups)) {
      const material = new THREE.LineDashedMaterial({ color: SLOT_COLOR, dashSize: 0.012, gapSize: 0.008 })
      const outline = rectangleOutline(0.09, 0.09, material, true)
      outline.name = `pickup-slot-${slot.stationId}`
      outline.position.set(slot.x, 0, -slot.y)
      outline.rotation.y = slot.theta
      this.root.add(outline)
    }
    for (const zone of Object.values(layout.dropZones)) {
      const material = new THREE.LineBasicMaterial({ color: ZONE_COLOR })
      const outline = rectangleOutline(zone.length, zone.width, material)
      outline.name = `drop-zone-${zone.stationId}`
      outline.position.set(zone.x, 0, -zone.y)
      outline.rotation.y = zone.theta
      // Cross-hair on the drop point
      const cross = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-0.02, FLOOR, 0), new THREE.Vector3(0.02, FLOOR, 0),
        new THREE.Vector3(0, FLOOR, -0.02), new THREE.Vector3(0, FLOOR, 0.02),
      ]), material)
      cross.position.set(zone.drop.x, 0, -zone.drop.y)
      cross.rotation.y = zone.theta
      this.root.add(outline, cross)
      this.zones.set(zone.stationId, material)
    }
  }

  build(pkg) {
    const group = new THREE.Group()
    group.name = `package-${pkg.id}`
    group.userData.packageId = pkg.id
    const body = new THREE.Mesh(new THREE.BoxGeometry(pkg.length, pkg.height, pkg.width).translate(0, pkg.height / 2, 0), this.cardboard)
    body.castShadow = true
    body.receiveShadow = true
    const band = new THREE.Mesh(new THREE.BoxGeometry(pkg.length * 1.002, pkg.height * 1.002, pkg.width * 0.22).translate(0, pkg.height / 2, 0), this.tape)
    const edgeMaterial = new THREE.LineBasicMaterial({ color: PACKAGE_STATE_COLORS[pkg.state] })
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(body.geometry), edgeMaterial)
    const indicatorMaterial = new THREE.MeshBasicMaterial({ color: PACKAGE_STATE_COLORS[pkg.state] })
    const indicator = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.003, 16), indicatorMaterial)
    indicator.position.y = pkg.height + 0.0035
    group.add(body, band, edges, indicator)
    group.userData.materials = [edgeMaterial, indicatorMaterial]
    group.userData.state = pkg.state
    this.root.add(group)
    this.groups.set(pkg.id, group)
    return group
  }

  /** Mirrors the registry: adds/removes boxes, copies poses and state colours. */
  sync() {
    const live = new Set()
    const delivered = new Set()
    for (const pkg of this.registry.packages) {
      live.add(pkg.id)
      const group = this.groups.get(pkg.id) ?? this.build(pkg)
      const pose = this.registry.worldPose(pkg)
      group.position.set(pose.x, 0, -pose.y)
      group.rotation.y = pose.theta
      if (group.userData.state !== pkg.state) {
        group.userData.state = pkg.state
        for (const material of group.userData.materials) material.color.setHex(PACKAGE_STATE_COLORS[pkg.state])
      }
      if (pkg.state === P.DELIVERED && pkg.destination) delivered.add(pkg.destination)
    }
    for (const [id, group] of this.groups) {
      if (live.has(id)) continue
      group.traverse((obj) => {
        obj.geometry?.dispose()
        if (obj.material && obj.material !== this.cardboard && obj.material !== this.tape) obj.material.dispose()
      })
      this.root.remove(group)
      this.groups.delete(id)
    }
    for (const [stationId, material] of this.zones) material.color.setHex(delivered.has(stationId) ? ZONE_DONE_COLOR : ZONE_COLOR)
  }

  groupFor(id) {
    return this.groups.get(id)
  }
}
