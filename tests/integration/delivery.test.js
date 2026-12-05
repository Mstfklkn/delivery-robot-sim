/**
 * Phase 5 integration: autonomous pickup, transport and delivery on the warehouse network
 * with the real track, LDR + ultrasonic sensing, navigation, gripper servo, grasp contact
 * model, Phase 3 safety layers, motors and physics. Nothing physical is mocked: packages are
 * scene entities that the jaws push, clamp, carry and release.
 */
import { describe, it, expect } from 'vitest'
import { createWorld } from '../../src/simulation/World.js'
import { SCENES } from '../../src/environment/routes.js'
import { MISSION_STATE as MS } from '../../src/packages/DeliveryMission.js'
import { PACKAGE_STATES as PS, relativePose } from '../../src/packages/Package.js'
import { PICKUP_PHASE } from '../../src/packages/PickupController.js'
import { packageInsideZone, NETWORK_PACKAGE_LAYOUT } from '../../src/packages/layouts.js'
import { CONTROL_SOURCES as SRC } from '../../src/robot/ControlArbiter.js'
import { DEFAULT_CONFIG, mergeConfig } from '../../src/utils/Constants.js'

const scene = SCENES.network
const TERMINAL = [MS.COMPLETED, MS.FAILED, MS.ABORTED]

function world({ layout = scene.packages, obstacles = scene.obstacles, configPatch = {} } = {}) {
  const w = createWorld({
    route: scene.route, obstacles, mission: scene.mission, packages: layout, config: mergeConfig(DEFAULT_CONFIG, configPatch),
  })
  run(w, 0.3)
  return w
}
function run(w, seconds, until = () => false) {
  for (let i = 0; i < Math.round(seconds * 120); i++) {
    w.sim.step()
    if (until()) return true
  }
  return false
}
const mission = (w) => w.navigation.mission
const pkg = (w, id = 'PKG-1') => w.packages.registry.get(id)
const pose = (w, id = 'PKG-1') => w.packages.registry.worldPose(pkg(w, id))
const states = (w) => mission(w).history.map((h) => h.to)
const runMission = (w, seconds = 200) => run(w, seconds, () => TERMINAL.includes(mission(w).state))
const untilState = (w, state, seconds = 120) => run(w, seconds, () => mission(w).state === state)
const nodeDistance = (w, id) => {
  const n = w.navigation.graph.node(id)
  return Math.hypot(w.robot.pose.x - n.x, w.robot.pose.y - n.y)
}
describe('complete delivery mission START → PICKUP → DELIVERY → END', () => {
  const w = world()
  const started = w.navigation.startMission()
  runMission(w, 200)

  it('completes with every explicit state in order', () => {
    expect(started).toBe(true)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(mission(w).status).toBe('COMPLETE')
    expect(states(w)).toEqual([
      MS.NAVIGATING_TO_PICKUP, MS.PICKUP_IN_PROGRESS, MS.PACKAGE_SECURED, MS.NAVIGATING_TO_DELIVERY,
      MS.DELIVERY_IN_PROGRESS, MS.DELIVERY_CONFIRMED, MS.NAVIGATING_TO_END, MS.COMPLETED,
    ])
  })

  it('releases the package on the delivery surface and reaches END', () => {
    const p = pkg(w)
    expect(p.state).toBe(PS.DELIVERED)
    expect(p.attachment).toBeNull()
    expect(p.carrier).toBeNull()
    const zone = w.packages.layout.dropZones.DELIVERY
    expect(packageInsideZone(p, p, zone)).toBe(true)
    expect(Math.hypot(p.x - zone.drop.x, p.y - zone.drop.y)).toBeLessThan(0.01)
    expect(nodeDistance(w, 'END')).toBeLessThan(0.08)
    expect(w.robot.payloadKg).toBe(0)
    expect(w.robot.gripper.isHolding).toBe(false)
  })

  it('never collided and avoided the delivered package on the way to END', () => {
    expect(w.logger.entries.some((e) => /Collision/.test(e.message))).toBe(false)
    expect(w.navigation.controller.snapshot.route).not.toContain(undefined)
    // The route to END goes round: the aisle segment with the delivered package was unavailable
    expect(w.logger.entries.some((e) => /Route to END: DELIVERY → T\d+ → X\d+/.test(e.message))).toBe(true)
  })
})

describe('transport: the package stays rigidly attached', () => {
  it('keeps the same relative transform through turns, acceleration and braking, without clipping', () => {
    const w = world()
    w.navigation.startMission()
    untilState(w, MS.NAVIGATING_TO_DELIVERY, 60)
    const attachment = pkg(w).attachment
    expect(pkg(w).state).toBe(PS.CARRIED)
    let maxError = 0
    let turned = 0
    let lastTheta = w.robot.pose.theta
    let maxSpeed = 0
    run(w, 60, () => {
      const rel = relativePose(w.robot.pose, pose(w))
      maxError = Math.max(maxError, Math.hypot(rel.dx - attachment.dx, rel.dy - attachment.dy), Math.abs(rel.dtheta - attachment.dtheta))
      turned += Math.abs(Math.atan2(Math.sin(w.robot.pose.theta - lastTheta), Math.cos(w.robot.pose.theta - lastTheta)))
      lastTheta = w.robot.pose.theta
      maxSpeed = Math.max(maxSpeed, Math.abs(w.robot.body.v))
      return mission(w).state === MS.DELIVERY_IN_PROGRESS
    })
    expect(mission(w).state).toBe(MS.DELIVERY_IN_PROGRESS)
    expect(turned).toBeGreaterThan(Math.PI) // a left and a right junction turn (plus pivots)
    expect(maxSpeed).toBeGreaterThan(0.1)
    expect(maxError).toBeLessThan(1e-9)
    // Held between the backstop and the hooks, clear of the LDR bar and the body
    expect(attachment.dx - pkg(w).length / 2).toBeGreaterThan(0.1635)
    expect(attachment.dx + pkg(w).length / 2).toBeLessThan(0.2215)
    expect(Math.abs(attachment.dy)).toBeLessThan(0.002)
  })

  it('the payload mass lengthens braking (same motor force, more mass)', () => {
    const brake = (payload) => {
      const w = world()
      w.robot.setPayloadMass(payload)
      w.arbiter.submit(SRC.MANUAL, 255, 255)
      run(w, 1.5)
      const start = { ...w.robot.pose }
      w.arbiter.submit(SRC.MANUAL, 0, 0)
      run(w, 1.5)
      return Math.hypot(w.robot.pose.x - start.x, w.robot.pose.y - start.y)
    }
    const empty = brake(0)
    const laden = brake(0.1)
    expect(laden / empty).toBeCloseTo((0.55 + 0.1) / 0.55, 1)
  })
})

describe('pickup failures and retries', () => {
  it('a package too far off the gripper axis fails every attempt: FAILED, never carried', () => {
    const w = world({ configPatch: { pickupRetries: 1 } })
    const p = pkg(w)
    const c = Math.cos(p.theta)
    const s = Math.sin(p.theta)
    w.packages.registry.setPose('PKG-1', { x: p.x - 0.045 * s, y: p.y + 0.045 * c, theta: p.theta })
    const seen = new Set()
    w.packages.registry.onChange(() => seen.add(pkg(w).state))
    w.navigation.startMission()
    runMission(w, 120)
    expect(mission(w).state).toBe(MS.FAILED)
    expect(mission(w).reason).toMatch(/pickup failed after 2 attempt\(s\)/)
    expect(w.packages.pickup.failures).toHaveLength(2)
    expect(pkg(w).state).toBe(PS.FAILED)
    expect(seen.has(PS.CARRIED)).toBe(false)
    expect(seen.has(PS.DELIVERED)).toBe(false)
    expect(w.robot.payloadKg).toBe(0)
    expect(w.logger.entries.filter((e) => /Pickup attempt \d failed/.test(e.message))).toHaveLength(2)
  })

  it('retries after a failed grasp and succeeds once the package is back in position', () => {
    const w = world()
    const p = pkg(w)
    const original = { x: p.x, y: p.y, theta: p.theta }
    w.packages.registry.setPose('PKG-1', { x: p.x - 0.045 * Math.sin(p.theta), y: p.y + 0.045 * Math.cos(p.theta), theta: p.theta })
    w.navigation.startMission()
    run(w, 90, () => w.packages.pickup.failures.length === 1)
    expect(w.packages.pickup.failures[0].reason).toMatch(/off the gripper axis/)
    w.packages.registry.setPose('PKG-1', original) // an operator puts it back on the slot
    untilState(w, MS.PACKAGE_SECURED, 30)
    expect(pkg(w).state).toBe(PS.CARRIED)
    expect(w.packages.pickup.attempt).toBe(2)
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
  })

  it('a package narrower than the closed jaws is not gripped: the jaws close on nothing', () => {
    const narrow = { ...NETWORK_PACKAGE_LAYOUT, packages: [{ ...NETWORK_PACKAGE_LAYOUT.packages[0], width: 0.04 }] }
    const w = world({ layout: narrow, configPatch: { pickupRetries: 0 } })
    w.navigation.startMission()
    runMission(w, 90)
    expect(mission(w).state).toBe(MS.FAILED)
    expect(w.packages.pickup.failures[0].reason).toMatch(/closed on nothing/)
    expect(pkg(w).state).toBe(PS.FAILED)
  })

  it('a rotated package is squared up by the closing jaws — moved continuously, never teleported', () => {
    const w = world()
    const p = pkg(w)
    w.packages.registry.setPose('PKG-1', { x: p.x, y: p.y, theta: p.theta + 0.2 }) // ≈ 11°
    w.navigation.startMission()
    untilState(w, MS.PICKUP_IN_PROGRESS, 60)
    let last = pose(w)
    let maxStep = 0
    let maxTurn = 0
    run(w, 30, () => {
      const now = pose(w)
      maxStep = Math.max(maxStep, Math.hypot(now.x - last.x, now.y - last.y))
      maxTurn = Math.max(maxTurn, Math.abs(now.theta - last.theta))
      last = now
      return mission(w).state === MS.PACKAGE_SECURED
    })
    expect(mission(w).state).toBe(MS.PACKAGE_SECURED)
    expect(w.packages.pickup.attempt).toBe(1)
    expect(maxStep).toBeLessThan(0.003) // ≤ 3 mm per 8.3 ms step: pushed or carried, never jumped
    expect(maxTurn).toBeLessThan(0.05)
    const rel = relativePose(w.robot.pose, pose(w))
    expect(Math.abs(rel.dtheta)).toBeLessThan(0.02) // squared to the jaw axis
  })

  it('a package rotated too far does not fit between backstop and hooks: the jaws stall on it, no grip', () => {
    const w = world({ configPatch: { pickupRetries: 0 } })
    const p = pkg(w)
    w.packages.registry.setPose('PKG-1', { x: p.x, y: p.y, theta: p.theta + 0.35 }) // ≈ 20°
    w.navigation.startMission()
    runMission(w, 90)
    expect(mission(w).state).toBe(MS.FAILED)
    expect(w.packages.pickup.failures[0].reason).toMatch(/not between the jaws/)
    expect(w.robot.gripper.servo.angle).toBeLessThan(80) // stopped by the package, not closed through it
    expect(w.logger.entries.some((e) => /Collision/.test(e.message))).toBe(false)
    expect(pkg(w).state).toBe(PS.FAILED)
  })

  it('refuses a package heavier than the carrying capacity before moving', () => {
    const heavy = { ...NETWORK_PACKAGE_LAYOUT, packages: [{ ...NETWORK_PACKAGE_LAYOUT.packages[0], mass: 0.3 }] }
    const w = world({ layout: heavy })
    expect(w.navigation.startMission()).toBe(false)
    expect(mission(w).reason).toMatch(/exceeds the carrying capacity/)
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    expect(mission(w).state).toBe(MS.IDLE)
  })

  it('a package that disappeared before pickup fails the mission (missing package)', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 5)
    expect(pkg(w).state).toBe(PS.AVAILABLE) // reserved only when the pickup starts
    w.packages.registry.remove('PKG-1') // someone took it while the robot was on its way
    runMission(w, 60)
    expect(mission(w).state).toBe(MS.FAILED)
    expect(mission(w).reason).toMatch(/PKG-1 is missing/)
  })
})
