import { describe, it, expect } from 'vitest'
import * as THREE from 'three'
import { createWorld } from '../../src/simulation/World.js'
import { SCENES } from '../../src/environment/routes.js'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { packageBlockedEdges } from '../../src/packages/PackageSystem.js'
import { resolveLayout, packageInsideZone, NETWORK_PACKAGE_LAYOUT, EMPTY_PACKAGE_LAYOUT } from '../../src/packages/layouts.js'
import { PACKAGE_STATES as P } from '../../src/packages/Package.js'
import { PackageMeshes, PACKAGE_STATE_COLORS } from '../../src/render/PackageMeshes.js'
import { createTelemetrySnapshot } from '../../src/ui/Telemetry.js'

const scene = SCENES.network
const track = buildTrack(scene.route)
const network = () => {
  const w = createWorld({ route: scene.route, obstacles: scene.obstacles, mission: scene.mission, packages: scene.packages })
  for (let i = 0; i < 36; i++) w.sim.step()
  return w
}

describe('package layouts', () => {
  it('resolves pickup slots, drop zones and initial packages on the track', () => {
    const layout = resolveLayout(NETWORK_PACKAGE_LAYOUT, track)
    const slot = layout.pickups.PICKUP
    expect(track.isBlackAt(slot.x, slot.y)).toBe(true) // on the tape, just beyond the pad
    expect(layout.packages[0]).toMatchObject({ id: 'PKG-1', x: slot.x, y: slot.y, origin: 'PICKUP', destination: 'DELIVERY' })
    const zone = layout.dropZones.DELIVERY
    expect(zone).toMatchObject({ length: 0.3, width: 0.1 }) // the delivery pad
    expect(Object.keys(layout.dropZones)).toEqual(['DELIVERY', 'END'])
    expect(resolveLayout(EMPTY_PACKAGE_LAYOUT, track).packages).toEqual([])
  })

  it('rejects layouts that reference unknown stations or markers', () => {
    expect(() => resolveLayout({ ...EMPTY_PACKAGE_LAYOUT, pickups: { NOPE: { offset: 0 } } }, track)).toThrow(/unknown station/)
    expect(() => resolveLayout({ ...EMPTY_PACKAGE_LAYOUT, dropZones: { END: { marker: 'x', offset: 0 } } }, track)).toThrow(/unknown marker/)
    expect(() => resolveLayout({ ...EMPTY_PACKAGE_LAYOUT, packages: [{ id: 'A', origin: 'END' }] }, track)).toThrow(/no pickup slot/)
  })

  it('checks that a whole footprint lies inside a zone', () => {
    const zone = { x: 0, y: 0, theta: 0, length: 0.3, width: 0.1 }
    const pkg = { length: 0.05, width: 0.05 }
    expect(packageInsideZone({ x: 0.1, y: 0.02, theta: 0 }, pkg, zone)).toBe(true)
    expect(packageInsideZone({ x: 0.14, y: 0, theta: 0 }, pkg, zone)).toBe(false)
    expect(packageInsideZone({ x: 0, y: 0.03, theta: 0 }, pkg, zone)).toBe(false)
    expect(packageInsideZone({ x: 0, y: 0.02, theta: 0.5 }, pkg, zone)).toBe(false)
  })
})

describe('PackageSystem', () => {
  it('marks the segments a resting package lies on (both directions), not carried ones', () => {
    const w = network()
    const { graph } = w.navigation
    const blocked = packageBlockedEdges(graph, track, w.packages.registry.packages)
    expect(blocked.size).toBe(2)
    const [edge] = [...blocked].map((id) => graph.edge(id))
    expect([edge.from, edge.to]).toContain('PICKUP')
    expect(packageBlockedEdges(graph, track, w.packages.registry.packages, 'PKG-1').size).toBe(0)
  })

  it('validates jobs without side effects and assigns a new destination only when applied', () => {
    const w = network()
    const ps = w.packages
    const check = ps.validateJob({ packageId: 'PKG-1', destination: 'END' })
    expect(check).toMatchObject({ ok: true, carrying: false })
    expect(ps.registry.get('PKG-1').destination).toBe('DELIVERY')
    ps.applyJob(check.job)
    expect(ps.registry.get('PKG-1').destination).toBe('END')
    expect(ps.validateJob({ packageId: 'PKG-1', destination: 'DELIVERY', end: 'MOON' }).reason).toMatch(/unknown end station/)
    expect(ps.validateJob({}).reason).toMatch(/does not exist/)
    ps.registry.transition('PKG-1', P.APPROACHING)
    expect(ps.validateJob({ packageId: 'PKG-1' }).reason).toMatch(/is APPROACHING/)
    expect(ps.defaultJob()).toBeNull()
  })

  it('applies the manual gripper policy and creates packages only in a free slot', () => {
    const w = network()
    const ps = w.packages
    expect(ps.hasPackages).toBe(true)
    expect(ps.manualGripper('toggle')).toBe(true)
    expect(w.robot.gripper.isCommandedClosed).toBe(true)
    expect(ps.createPackage({ destination: 'END' })).toBeNull()
    expect(ps.lastRefusal).toMatch(/occupied/)
    expect(ps.createPackage({ destination: 'START' })).toBeNull()
    expect(ps.lastRefusal).toMatch(/no delivery surface/)
    ps.registry.remove('PKG-1')
    expect(ps.createPackage({ destination: 'END' })).toBe('PKG-1')
    expect(ps.registry.get('PKG-1')).toMatchObject({ origin: 'PICKUP', destination: 'END', state: P.AVAILABLE })
    ps.registry.transition('PKG-1', P.APPROACHING)
    ps.registry.transition('PKG-1', P.FAILED)
    ps.releaseReservations()
    expect(ps.registry.get('PKG-1').state).toBe(P.AVAILABLE)
    ps.resetAll()
    expect(ps.registry.packages.map((p) => p.id)).toEqual(['PKG-1'])
    expect(w.robot.payloadKg).toBe(0)
  })

  it('a scene without a layout has no packages and refuses package actions', () => {
    const w = createWorld()
    expect(w.packages.hasPackages).toBe(false)
    expect(w.packages.createPackage({ destination: 'END' })).toBeNull()
    expect(w.navigation.startDelivery({ packageId: 'PKG-1' })).toBe(false)
  })

  it('exposes a telemetry snapshot for the dashboard', () => {
    const w = network()
    const t = createTelemetrySnapshot({ robot: w.robot, sim: w.sim, mode: 'MANUAL', navigation: w.navigation, packages: w.packages })
    expect(t.packages.packages[0]).toMatchObject({ id: 'PKG-1', state: P.AVAILABLE, attached: false })
    expect(t.packages.gripper.state).toBe('OPEN')
    expect(t.packages.maxPayloadKg).toBeCloseTo(0.169, 3)
    expect(t.navigation.mission.progressSteps).toHaveLength(7)
  })
})

describe('PackageMeshes', () => {
  it('draws packages at their world pose with state colours, plus slots and drop zones', () => {
    const w = network()
    const meshes = new PackageMeshes(w.packages.registry, w.packages.layout)
    const group = meshes.groupFor('PKG-1')
    const p = w.packages.registry.get('PKG-1')
    expect(group.position.x).toBeCloseTo(p.x)
    expect(group.position.z).toBeCloseTo(-p.y)
    expect(meshes.root.getObjectByName('pickup-slot-PICKUP')).toBeTruthy()
    expect(meshes.root.getObjectByName('drop-zone-DELIVERY')).toBeTruthy()
    const size = new THREE.Box3().setFromObject(group.children[0]).getSize(new THREE.Vector3())
    expect(size.x).toBeCloseTo(p.length)
    expect(size.y).toBeCloseTo(p.height)

    w.packages.registry.transition('PKG-1', P.APPROACHING)
    meshes.sync()
    expect(group.userData.materials[0].color.getHex()).toBe(PACKAGE_STATE_COLORS[P.APPROACHING])
    w.packages.registry.transition('PKG-1', P.AVAILABLE)
    w.packages.registry.remove('PKG-1')
    meshes.sync()
    expect(meshes.groupFor('PKG-1')).toBeUndefined()
  })
})
