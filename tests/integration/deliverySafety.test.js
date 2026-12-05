/**
 * Phase 5 integration: package handling under the Phase 3 safety architecture, operator
 * interruptions, destination checks, failed deliveries and several packages. Real world,
 * sensors, physics and controllers throughout.
 */
import { describe, it, expect } from 'vitest'
import { createWorld } from '../../src/simulation/World.js'
import { SCENES } from '../../src/environment/routes.js'
import { MISSION_STATE as MS } from '../../src/packages/DeliveryMission.js'
import { PACKAGE_STATES as PS, relativePose } from '../../src/packages/Package.js'
import { PICKUP_PHASE } from '../../src/packages/PickupController.js'
import { NETWORK_PACKAGE_LAYOUT } from '../../src/packages/layouts.js'
import { CONTROL_SOURCES as SRC } from '../../src/robot/ControlArbiter.js'
import { DEFAULT_CONFIG, mergeConfig, ROBOT_DIMENSIONS as D } from '../../src/utils/Constants.js'

const scene = SCENES.network
const TERMINAL = [MS.COMPLETED, MS.FAILED, MS.ABORTED]

function world({ layout = scene.packages, configPatch = {} } = {}) {
  const w = createWorld({
    route: scene.route, obstacles: scene.obstacles, mission: scene.mission, packages: layout, config: mergeConfig(DEFAULT_CONFIG, configPatch),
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
const runMission = (w, seconds = 200) => run(w, seconds, () => TERMINAL.includes(mission(w).state))
const untilState = (w, state, seconds = 120) => run(w, seconds, () => mission(w).state === state)
const moved = (a, b) => Math.hypot(a.x - b.x, a.y - b.y)
/** Carry PKG-1 until the robot is driving the delivery leg at speed. */
function carrying(configPatch) {
  const w = world({ configPatch })
  w.navigation.startMission()
  untilState(w, MS.NAVIGATING_TO_DELIVERY, 60)
  run(w, 3)
  return w
}

describe('Emergency Stop during package handling', () => {
  it('during pickup: motion stops, the jaws freeze where they are, nothing is secured, nothing resumes', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 60, () => w.packages.pickup.phase === PICKUP_PHASE.CLOSING && w.robot.gripper.servo.angle > 40)
    expect(w.packages.pickup.phase).toBe(PICKUP_PHASE.CLOSING)
    w.safety.emergencyStop('test')
    const frozenAngle = w.robot.gripper.servo.angle
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    expect(w.robot.motors.left.command).toBe(0)
    expect(w.robot.motors.right.command).toBe(0)
    expect(mission(w).state).toBe(MS.ABORTED)
    expect(w.packages.pickup.phase).toBe(PICKUP_PHASE.ABORTED)
    expect(pkg(w).state).toBe(PS.AVAILABLE) // never secured
    run(w, 2)
    expect(w.robot.gripper.servo.angle).toBe(frozenAngle)
    expect(w.robot.gripper.state).toBe('STOPPED')
    expect(w.packages.manualGripper('close')).toBe(false) // locked while latched
    expect(w.packages.lastRefusal).toMatch(/EMERGENCY_STOP/)

    const robotPose = { ...w.robot.pose }
    expect(w.safety.resetEmergencyStop({ confirmed: true })).toBe(true)
    run(w, 5)
    expect(mission(w).state).toBe(MS.ABORTED) // no automatic resume
    expect(moved(w.robot.pose, robotPose)).toBeLessThan(1e-9)
    expect(w.robot.gripper.servo.angle).toBe(frozenAngle)
    expect(pkg(w).state).toBe(PS.AVAILABLE)
  })

  it('while carrying: the robot stops but keeps its grip; reset does not resume; a new mission resumes delivery only', () => {
    const w = carrying()
    expect(Math.abs(w.robot.body.v)).toBeGreaterThan(0.05)
    const attachment = pkg(w).attachment
    w.safety.emergencyStop('test')
    run(w, 1.5)
    expect(w.robot.isMoving).toBe(false)
    expect(mission(w).state).toBe(MS.ABORTED)
    expect(pkg(w).state).toBe(PS.CARRIED)
    expect(pkg(w).attachment).toEqual(attachment)
    expect(w.robot.gripper.state).toBe('HOLDING')
    expect(w.robot.payloadKg).toBe(pkg(w).mass)
    const rel = relativePose(w.robot.pose, pose(w))
    expect(Math.hypot(rel.dx - attachment.dx, rel.dy - attachment.dy)).toBeLessThan(1e-9)
    expect(w.packages.manualGripper('open')).toBe(false)

    const robotPose = { ...w.robot.pose }
    w.safety.resetEmergencyStop({ confirmed: true })
    run(w, 5)
    expect(mission(w).state).toBe(MS.ABORTED)
    expect(moved(w.robot.pose, robotPose)).toBeLessThan(1e-9)
    expect(w.packages.manualGripper('open')).toBe(false) // attached: released only at its destination
    expect(pkg(w).attachment).not.toBeNull()

    // Operator restarts: the mission continues with the package already on board
    expect(w.navigation.startMission()).toBe(true)
    expect(mission(w).state).toBe(MS.NAVIGATING_TO_DELIVERY)
    expect(mission(w).stations[1]).toBe('DELIVERY')
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(mission(w).history.map((h) => h.to)).not.toContain(MS.PICKUP_IN_PROGRESS)
    expect(pkg(w).state).toBe(PS.DELIVERED)
  })
})

describe('obstacle safety stays active while carrying', () => {
  it('a box dropped in front of the robot triggers OBSTACLE_STOP; the package stays attached; it resumes when cleared', () => {
    const w = carrying()
    const { x, y, theta } = w.robot.pose
    const d = D.ultrasonicForwardOffset + 0.11 + 0.05
    w.field.add({ id: 'dropped', type: 'box', kind: 'test', x: x + d * Math.cos(theta), y: y + d * Math.sin(theta), theta, length: 0.1, width: 0.25, height: 0.25 })
    run(w, 2)
    expect(w.safety.obstacle.state).toBe('OBSTACLE_STOP')
    expect(w.robot.isMoving).toBe(false)
    expect(w.robot.contact).toBeNull()
    expect(pkg(w).state).toBe(PS.CARRIED)
    expect(w.robot.gripper.isHolding).toBe(true)
    w.field.remove('dropped')
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(pkg(w).state).toBe(PS.DELIVERED)
  })

  it('a carried package never reaches into the ultrasonic beam (no self-echo)', () => {
    const w = carrying()
    const echoes = []
    run(w, 10, () => {
      if (w.safety.latest?.hitId === 'PKG-1') echoes.push(w.sim.simTime)
      return false
    })
    expect(echoes).toEqual([])
  })
})

describe('operator interruptions', () => {
  it('Space stop while carrying aborts; Restart continues to the destination without a new pickup', () => {
    const w = carrying()
    w.navigation.stop('operator stop (Space)')
    expect(mission(w).state).toBe(MS.ABORTED)
    run(w, 3)
    expect(mission(w).state).toBe(MS.ABORTED)
    expect(pkg(w).state).toBe(PS.CARRIED)
    expect(w.navigation.restart()).toBe(true)
    expect(mission(w).state).toBe(MS.NAVIGATING_TO_DELIVERY)
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
  })

  it('Reset mission returns to IDLE, releases the reservation and never moves the robot again by itself', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 60, () => w.packages.pickup.phase === PICKUP_PHASE.DOCKING)
    expect(pkg(w).state).toBe(PS.APPROACHING)
    w.navigation.resetMission()
    expect(mission(w).state).toBe(MS.IDLE)
    expect(pkg(w).state).toBe(PS.AVAILABLE)
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    run(w, 1)
    const robotPose = { ...w.robot.pose }
    run(w, 3)
    expect(moved(w.robot.pose, robotPose)).toBeLessThan(1e-9)
  })

  it('manual gripper tests are refused while a mission controls the gripper', () => {
    const w = world()
    expect(w.packages.manualGripper('close')).toBe(true)
    run(w, 1)
    expect(w.robot.gripper.isClosed).toBe(true)
    expect(w.packages.manualGripper('open')).toBe(true)
    w.navigation.startMission()
    run(w, 1)
    expect(w.packages.manualGripper('close', { missionActive: mission(w).isDeliveryActive })).toBe(false)
  })
})

describe('destinations and delivery verification', () => {
  it('rejects a destination without a delivery surface or equal to the pickup station', () => {
    const w = world()
    expect(w.navigation.startDelivery({ packageId: 'PKG-1', destination: 'PICKUP' })).toBe(false)
    expect(mission(w).reason).toMatch(/pickup station/)
    expect(w.navigation.startDelivery({ packageId: 'PKG-1', destination: 'START' })).toBe(false)
    expect(mission(w).reason).toMatch(/no delivery surface/)
    expect(w.navigation.startDelivery({ packageId: 'PKG-9' })).toBe(false)
    expect(mission(w).reason).toMatch(/does not exist/)
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    expect(mission(w).state).toBe(MS.IDLE)
  })

  it('the delivery controller refuses to release at a station that is not the destination', () => {
    const w = carrying()
    w.navigation.stop('test')
    expect(w.packages.delivery.start('PKG-1', 'END')).toBe(false)
    expect(w.packages.delivery.reason).toMatch(/wrong destination: PKG-1 goes to DELIVERY/)
    expect(pkg(w).state).toBe(PS.CARRIED)
    expect(pkg(w).attachment).not.toBeNull()
  })

  it('a failed delivery (package would land outside the zone) keeps the package attached and fails the mission', () => {
    const narrowZone = {
      ...NETWORK_PACKAGE_LAYOUT,
      dropZones: { ...NETWORK_PACKAGE_LAYOUT.dropZones, DELIVERY: { pathId: 'C', s: 1.62, length: 0.3, width: 0.04, offset: 0.07, label: 'narrow' } },
    }
    const w = world({ layout: narrowZone })
    w.navigation.startMission()
    runMission(w, 120)
    expect(mission(w).state).toBe(MS.FAILED)
    expect(mission(w).reason).toMatch(/would land outside the narrow zone/)
    expect(pkg(w).state).toBe(PS.CARRIED)
    expect(pkg(w).attachment).not.toBeNull()
    expect(w.robot.gripper.isHolding).toBe(true)
  })

  it('delivers to the END dock when that is the selected destination', () => {
    const w = world()
    expect(w.navigation.startDelivery({ packageId: 'PKG-1', destination: 'END' })).toBe(true)
    expect(mission(w).stations).toEqual(['START', 'PICKUP', 'END'])
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(pkg(w).state).toBe(PS.DELIVERED)
    expect(pkg(w).destination).toBe('END')
  })
})

describe('several packages', () => {
  it('delivers two packages to two destinations one after the other', () => {
    const w = world()
    expect(w.packages.createPackage({ destination: 'END' })).toBeNull() // slot occupied by PKG-1
    w.navigation.startMission()
    untilState(w, MS.NAVIGATING_TO_DELIVERY, 60)
    expect(w.packages.createPackage({ destination: 'END' })).toBeNull() // the robot is still over the slot
    expect(w.packages.lastRefusal).toMatch(/occupied|robot is at the pickup slot/)
    run(w, 6)
    const second = w.packages.createPackage({ destination: 'END' }) // slot free again
    expect(second).toBe('PKG-2')
    expect(w.navigation.startDelivery({ packageId: second })).toBe(false) // already carrying PKG-1
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(pkg(w).state).toBe(PS.DELIVERED)

    expect(w.navigation.startDelivery({ packageId: second })).toBe(true)
    runMission(w, 250)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(pkg(w, second).state).toBe(PS.DELIVERED)
    expect(pkg(w).state).toBe(PS.DELIVERED)
    expect(w.logger.entries.some((e) => /Collision/.test(e.message))).toBe(false)
  })
})

describe('review regressions (Phase 5)', () => {
  it('H1: a later Navigate does not keep ignoring the package echo — it stops before the package', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 5)
    w.navigation.stop('operator')
    expect(w.navigation.controller.ignoredEchoIds.size).toBe(0)
    expect(w.navigation.navigateTo(w.navigation.graph.nodes.find((n) => Math.hypot(n.x - 0.3, n.y) < 0.02).id)).toBe(true)
    run(w, 90, () => ['ARRIVED', 'FAILED', 'UNREACHABLE'].includes(w.navigation.controller.status))
    expect(w.navigation.controller.status).toBe('ARRIVED')
    expect(w.logger.entries.some((e) => /Collision/.test(e.message))).toBe(false)
  })

  it('H2: an operator stop during CLOSING lets go of the package; the robot never drags or turns into it', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 60, () => w.packages.pickup.phase === PICKUP_PHASE.CLOSING && w.robot.gripper.servo.angle > 60)
    const at = pose(w)
    expect(w.navigation.navigateTo('START')).toBe(false) // refused: the package is in the jaws
    w.navigation.stop('operator (Space)')
    expect(mission(w).state).toBe(MS.ABORTED)
    expect(pkg(w).state).toBe(PS.AVAILABLE)
    run(w, 3)
    expect(w.robot.gripper.isCommandedClosed).toBe(false) // the jaws let go
    expect(moved(pose(w), at)).toBeLessThan(0.005)
    // With the package still between the jaws a new navigation would pivot into it: refused
    expect(w.navigation.navigateTo('START')).toBe(false)
    expect(w.logger.entries.some((e) => /PKG-1 is in the jaws/.test(e.message))).toBe(true)
    // Its delivery can still be started: the pickup resumes right here
    expect(w.navigation.startMission()).toBe(true)
    expect(mission(w).state).toBe(MS.PICKUP_IN_PROGRESS)
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(moved(pose(w), at)).toBeGreaterThan(1) // delivered — carried, not dragged
  })

  it('H2: after an E-stop froze the jaws on the package, a restart opens them before moving', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 60, () => w.packages.pickup.phase === PICKUP_PHASE.CLOSING && w.robot.gripper.isHolding)
    w.safety.emergencyStop('test')
    expect(w.robot.gripper.isHolding).toBe(true) // frozen: never drops what it holds
    expect(pkg(w).state).toBe(PS.AVAILABLE)
    w.safety.resetEmergencyStop({ confirmed: true })
    expect(w.navigation.startMission()).toBe(true)
    runMission(w, 150)
    expect(mission(w).state).toBe(MS.COMPLETED)
    expect(w.logger.entries.some((e) => /Collision/.test(e.message))).toBe(false)
  })

  it('M1/M2: grip and capacity parameters are locked while carrying, jaw angles while latched', () => {
    const w = carrying()
    expect(w.packages.paramRefusal('gripperClosedDeg')).toMatch(/locked while PKG-1 is carried/)
    expect(w.packages.paramRefusal('gripperForceN')).toMatch(/locked/)
    expect(w.packages.paramRefusal('maxSpeed')).toMatch(/locked/)
    expect(w.packages.paramRefusal('lineBasePwm')).toBeNull()
    const idle = world()
    idle.safety.emergencyStop('test')
    expect(idle.packages.paramRefusal('gripperOpenDeg')).toMatch(/EMERGENCY STOP/)
    expect(idle.packages.paramRefusal('gripperForceN')).toBeNull()
  })

  it('M3: a stop between "open the jaws" and the release still settles the package and the payload', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 120, () => w.packages.delivery.phase === 'RELEASING')
    w.navigation.stop('operator') // hits before the jaws have opened off the package
    run(w, 2)
    expect(pkg(w).attachment).toBeNull()
    expect(pkg(w).state).toBe(PS.DELIVERED) // it lies inside the zone it was positioned over
    expect(w.robot.payloadKg).toBe(0)
  })

  it('M4: a destination zone already holding a package is refused instead of hanging', () => {
    const w = world()
    w.navigation.startMission()
    runMission(w, 150)
    run(w, 1)
    expect(w.packages.createPackage({ destination: 'DELIVERY' })).toBe('PKG-2')
    expect(w.navigation.startDelivery({ packageId: 'PKG-2' })).toBe(false)
    expect(mission(w).reason).toMatch(/DELIVERY zone is occupied by PKG-1/)
  })

  it('L4: Reset mission does not make a package that failed away from its slot AVAILABLE', () => {
    const w = world()
    w.packages.registry.transition('PKG-1', PS.APPROACHING)
    w.packages.registry.transition('PKG-1', PS.FAILED)
    w.packages.registry.setPose('PKG-1', { x: 0.9, y: 1, theta: 0 })
    w.navigation.resetMission()
    expect(pkg(w).state).toBe(PS.FAILED)
  })
})
