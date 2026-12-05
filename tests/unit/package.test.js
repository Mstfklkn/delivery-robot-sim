import { describe, it, expect, vi } from 'vitest'
import {
  createPackage, transitionPackage, PACKAGE_STATES as P, PACKAGE_TRANSITIONS, DEFAULT_PACKAGE,
  isAvailable, isAttached, isDelivered, composePose, relativePose,
} from '../../src/packages/Package.js'
import { PackageRegistry, SensingScene } from '../../src/packages/PackageRegistry.js'
import { ObstacleField } from '../../src/environment/ObstacleField.js'

const def = { id: 'PKG-1', x: 1, y: 2, theta: 0.3, origin: 'PICKUP', destination: 'DELIVERY' }

describe('Package entity', () => {
  it('creates a frozen, validated record with dimensions, mass and stations', () => {
    const p = createPackage(def)
    expect(Object.isFrozen(p)).toBe(true)
    expect(p).toMatchObject({ id: 'PKG-1', x: 1, y: 2, theta: 0.3, state: P.AVAILABLE, carrier: null, attachment: null })
    expect(p.length).toBe(DEFAULT_PACKAGE.length)
    expect(p.mass).toBe(DEFAULT_PACKAGE.mass)
    expect(p.destination).toBe('DELIVERY')
    expect(isAvailable(p)).toBe(true)
    expect(isAttached(p)).toBe(false)
    expect(isDelivered(p)).toBe(false)
  })

  it('rejects invalid definitions', () => {
    expect(() => createPackage(null)).toThrow(/object/)
    expect(() => createPackage({ ...def, id: 'bad id!' })).toThrow(/id/)
    expect(() => createPackage({ ...def, x: Number.NaN })).toThrow(/x/)
    expect(() => createPackage({ ...def, mass: 0 })).toThrow(/mass/)
    expect(() => createPackage({ ...def, width: -1 })).toThrow(/width/)
    expect(() => createPackage({ ...def, destination: '<script>' })).toThrow(/destination/)
  })

  it('follows the transition table and refuses anything else', () => {
    let p = createPackage(def)
    for (const to of [P.APPROACHING, P.GRABBED, P.CARRIED, P.DELIVERED]) p = transitionPackage(p, to)
    expect(p.state).toBe(P.DELIVERED)
    expect(isDelivered(p)).toBe(true)
    expect(PACKAGE_TRANSITIONS[P.DELIVERED]).toEqual([])
    expect(() => transitionPackage(p, P.AVAILABLE)).toThrow(/invalid transition DELIVERED → AVAILABLE/)
    expect(() => transitionPackage(createPackage(def), P.CARRIED)).toThrow(/AVAILABLE → CARRIED/)
    const failed = transitionPackage(transitionPackage(createPackage(def), P.APPROACHING), P.FAILED, { failure: 'x' })
    expect(failed.failure).toBe('x')
    expect(transitionPackage(failed, P.AVAILABLE).state).toBe(P.AVAILABLE) // operator reset
  })

  it('composes and inverts frame transforms', () => {
    const frame = { x: 1, y: -2, theta: 0.7 }
    const pose = { x: 1.3, y: -1.6, theta: 1.1 }
    const rel = relativePose(frame, pose)
    const back = composePose(frame, rel)
    expect(back.x).toBeCloseTo(pose.x, 12)
    expect(back.y).toBeCloseTo(pose.y, 12)
    expect(back.theta).toBeCloseTo(pose.theta, 12)
  })
})

describe('PackageRegistry', () => {
  it('adds, finds, generates ids, rejects duplicates and removes', () => {
    const r = new PackageRegistry([def])
    expect(r.get('PKG-1').state).toBe(P.AVAILABLE)
    expect(r.add({ x: 0, y: 0 })).toBe('PKG-2')
    expect(() => r.add(def)).toThrow(/Duplicate/)
    expect(r.remove('PKG-2')).toBe(true)
    expect(r.remove('PKG-2')).toBe(false)
    expect(() => r.require('nope')).toThrow(/Unknown package/)
  })

  it('attaches without moving the package and keeps it rigidly with the carrier', () => {
    const r = new PackageRegistry([def])
    let carrier = { x: 0.8, y: 2, theta: 0.3 }
    r.registerCarrier('ADR-1', () => carrier)
    r.transition('PKG-1', P.APPROACHING)
    r.transition('PKG-1', P.GRABBED)
    const before = r.worldPose(r.get('PKG-1'))
    r.attach('PKG-1', 'ADR-1')
    const at = r.worldPose(r.get('PKG-1'))
    expect(at.x).toBeCloseTo(before.x, 12)
    expect(at.y).toBeCloseTo(before.y, 12)
    expect(r.carriedBy('ADR-1').id).toBe('PKG-1')
    expect(() => r.setPose('PKG-1', { x: 0, y: 0, theta: 0 })).toThrow(/attached/)
    expect(() => r.remove('PKG-1')).toThrow(/attached/)

    carrier = { x: -1, y: 0.5, theta: 2 } // the robot drives and turns
    const moved = r.worldPose(r.get('PKG-1'))
    const rel = relativePose(carrier, moved)
    expect(rel.dx).toBeCloseTo(r.get('PKG-1').attachment.dx, 12)
    expect(rel.dy).toBeCloseTo(r.get('PKG-1').attachment.dy, 12)

    const released = r.detach('PKG-1')
    expect(released.attachment).toBeNull()
    expect(released.carrier).toBeNull()
    expect(released.x).toBeCloseTo(moved.x, 12) // released where it was held
    expect(released.state).toBe(P.CARRIED) // until the delivery is verified
    expect(r.detach('PKG-1')).toBe(r.get('PKG-1'))
  })

  it('changes destinations only before pickup and notifies listeners', () => {
    const r = new PackageRegistry([def])
    const listener = vi.fn()
    r.onChange(listener)
    r.setDestination('PKG-1', 'END')
    expect(r.get('PKG-1').destination).toBe('END')
    expect(listener).toHaveBeenCalledWith(expect.objectContaining({ type: 'changed', id: 'PKG-1' }))
    r.transition('PKG-1', P.APPROACHING)
    expect(() => r.setDestination('PKG-1', 'DELIVERY')).toThrow(/can no longer change/)
  })

  it('reset() restores the initial layout', () => {
    const r = new PackageRegistry([def])
    r.add({ x: 0, y: 0 })
    r.transition('PKG-1', P.APPROACHING)
    r.reset()
    expect(r.packages.map((p) => p.id)).toEqual(['PKG-1'])
    expect(r.get('PKG-1').state).toBe(P.AVAILABLE)
    expect(() => r.carrierPose('nobody')).toThrow(/Unknown carrier/)
  })

  it('is seen by an ultrasonic ray only where the beam has spread down to its height', () => {
    const r = new PackageRegistry([{ id: 'P', x: 1, y: 0, theta: 0, height: 0.03 }])
    const tan15 = Math.tan((15 * Math.PI) / 180)
    // Sensor 8.2 cm high: a 3 cm package is in the cone only beyond (0.082 − 0.03) / tan 15° ≈ 0.194 m
    expect(r.raycast(0.5, 0, 1, 0, 2, 0.082, tan15)).toBeCloseTo(0.475, 6)
    expect(r.lastHitId).toBe('P')
    expect(r.raycast(0.9, 0, 1, 0, 2, 0.082, tan15)).toBe(Infinity) // too close: under the beam
    expect(r.raycast(0.5, 0.5, 1, 0, 2, 0.082, tan15)).toBe(Infinity)
  })

  it('SensingScene merges obstacles and packages into one nearest echo', () => {
    const field = new ObstacleField([{ id: 'box', type: 'box', x: 2, y: 0, length: 0.2, width: 0.2, height: 0.3 }])
    const scene = new SensingScene(field, new PackageRegistry([{ id: 'P', x: 1, y: 0, height: 0.2 }]))
    expect(scene.raycast(0, 0, 1, 0, 3, 0.08, 0.27)).toBeCloseTo(0.975, 6)
    expect(scene.lastHitId).toBe('P')
    expect(scene.raycast(0, 0.5, 1, 0, 3, 0.08, 0.27)).toBe(Infinity)
    expect(scene.lastHitId).toBeNull()
  })

  it('snapshots world poses and attachment flags', () => {
    const r = new PackageRegistry([def])
    const [p] = r.snapshot
    expect(p).toMatchObject({ id: 'PKG-1', state: P.AVAILABLE, attached: false, x: 1, y: 2 })
    expect(Object.isFrozen(p)).toBe(true)
  })
})
