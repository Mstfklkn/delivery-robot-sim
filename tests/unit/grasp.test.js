import { describe, it, expect } from 'vitest'
import { Gripper, GRIPPER_STATES as G, jawYawForServo, servoForJawYaw } from '../../src/robot/Gripper.js'
import { Robot } from '../../src/robot/Robot.js'
import { motorParamsFromConfig } from '../../src/robot/Motors.js'
import {
  jawHalfGap, contactYaw, packageInRobotFrame, inJawZone, GraspModel, GRIP_HEIGHT,
} from '../../src/packages/GraspModel.js'
import { PackageRegistry } from '../../src/packages/PackageRegistry.js'
import { StationMotion } from '../../src/packages/StationMotion.js'
import { Odometry } from '../../src/navigation/Odometry.js'
import {
  DEFAULT_CONFIG, mergeConfig, maxPayloadKg, payloadAccelerationFactor, ROBOT_DIMENSIONS as D,
} from '../../src/utils/Constants.js'

const config = DEFAULT_CONFIG
const settle = (thing, seconds) => { for (let i = 0; i < seconds * 120; i++) thing.update(1 / 120) }

describe('Gripper contact model (servo-like jaws)', () => {
  it('converts between servo angle and jaw yaw', () => {
    expect(jawYawForServo(config, config.gripperClosedDeg)).toBe(0)
    expect(jawYawForServo(config, 25)).toBeCloseTo((65 * 0.6 * Math.PI) / 180)
    expect(servoForJawYaw(config, jawYawForServo(config, 40))).toBeCloseTo(40)
  })

  it('stalls on an obstruction while closing and reports HOLDING with grip force', () => {
    const g = new Gripper(config)
    g.setObstruction(70)
    g.close()
    settle(g, 2)
    expect(g.servo.angle).toBe(70)
    expect(g.servo.isStalled).toBe(true)
    expect(g.isHolding).toBe(true)
    expect(g.state).toBe(G.HOLDING)
    expect(g.gripForce()).toBe(config.gripperForceN)
    g.open()
    expect(g.isHolding).toBe(false)
    expect(g.gripForce()).toBe(0)
    settle(g, 2)
    expect(g.state).toBe(G.OPEN)
  })

  it('never jumps back when an obstruction appears behind the jaws', () => {
    const g = new Gripper(config)
    g.close()
    settle(g, 0.3)
    const angle = g.servo.angle
    g.setObstruction(angle - 10)
    g.update(1 / 120)
    expect(g.servo.angle).toBe(angle)
  })

  it('halt() freezes a movement in progress (E-stop) but never loosens a grip', () => {
    const g = new Gripper(config)
    g.close()
    settle(g, 0.2)
    expect(g.halt()).toBe(true)
    const frozen = g.servo.angle
    settle(g, 1)
    expect(g.servo.angle).toBe(frozen)
    expect(g.state).toBe(G.STOPPED)
    g.applyConfig(mergeConfig(config, { servoSpeedDegPerSec: 300 })) // a parameter change does not move halted jaws
    settle(g, 1)
    expect(g.servo.angle).toBe(frozen)

    const holding = new Gripper(config)
    holding.setObstruction(80)
    holding.close()
    settle(holding, 2)
    expect(holding.halt()).toBe(false)
    expect(holding.isHolding).toBe(true)
    expect(new Gripper(config).halt()).toBe(false) // nothing moving
  })

  it('reset() clears the obstruction', () => {
    const g = new Gripper(config)
    g.setObstruction(60)
    g.reset()
    expect(g.obstructionDeg).toBeNull()
    g.setObstruction(undefined)
    expect(g.obstructionDeg).toBeNull()
  })
})

describe('grasp geometry', () => {
  it('the closed pads leave 49.6 mm; a 50 mm package is touched just before parallel', () => {
    expect(2 * jawHalfGap(0, 0.17)).toBeCloseTo(0.0496, 4)
    const yaw = contactYaw(0.025, 0.1675, 0.7)
    expect(yaw).toBeGreaterThan(0)
    expect(yaw).toBeLessThan(0.02)
    expect(contactYaw(0.02, 0.1675, 0.7)).toBeNull() // 40 mm: the closed jaws do not reach it
    expect(contactYaw(0.05, 0.1675, 0.1)).toBe(0.1) // wider than the mouth
  })

  it('decides whether a package lies in the jaw mouth', () => {
    const robot = { x: 0, y: 0, theta: 0 }
    const pkg = { length: 0.05, width: 0.05 }
    const yawOpen = jawYawForServo(config, config.gripperOpenDeg)
    const docked = packageInRobotFrame(robot, { x: 0.1925, y: 0, theta: 0 }, pkg)
    expect(inJawZone(docked, yawOpen)).toBe(true)
    expect(inJawZone(packageInRobotFrame(robot, { x: 0.1925, y: 0.02, theta: 0 }, pkg), yawOpen)).toBe(false) // off-centre
    expect(inJawZone(packageInRobotFrame(robot, { x: 0.25, y: 0, theta: 0 }, pkg), yawOpen)).toBe(false) // beyond the tips
    expect(inJawZone(packageInRobotFrame(robot, { x: 0.1925, y: 0, theta: 0 }, { length: 0.08, width: 0.05 }), yawOpen)).toBe(false) // too long
  })

  it('grippable heights match the pads and the gripper plate', () => {
    expect(GRIP_HEIGHT.min).toBeLessThan(0.03)
    expect(GRIP_HEIGHT.max).toBeLessThan(D.lowerDeckHeight)
  })
})

describe('GraspModel with a real robot', () => {
  function setup(pkgPose = { x: 0.1925, y: 0, theta: 0 }, extra = {}) {
    const robot = new Robot(config, { x: 0, y: 0, theta: 0 })
    const registry = new PackageRegistry([{ id: 'P', ...pkgPose, ...extra }])
    registry.registerCarrier('R', () => robot.pose)
    const grasp = new GraspModel({ robot, registry, carrierId: 'R' })
    const step = (seconds) => { for (let i = 0; i < seconds * 120; i++) { grasp.step(); robot.update(1 / 120) } }
    return { robot, registry, grasp, step }
  }

  it('closing jaws centre an offset package, stall on it and verify the grip', () => {
    const { robot, registry, grasp, step } = setup({ x: 0.1925, y: 0.008, theta: 0.05 })
    step(0.1)
    expect(grasp.inJaws).toBe('P')
    robot.gripper.close()
    step(2)
    const p = registry.get('P')
    expect(Math.abs(p.y)).toBeLessThan(1e-6)
    expect(Math.abs(p.theta)).toBeLessThan(1e-6)
    expect(robot.gripper.isHolding).toBe(true)
    expect(grasp.verifyGrip('P')).toMatchObject({ ok: true, forceN: config.gripperForceN })
  })

  it('reports why a grip is not valid', () => {
    expect(setup().grasp.verifyGrip('missing').reason).toMatch(/missing/)
    const far = setup({ x: 0.5, y: 0, theta: 0 })
    far.step(0.1)
    expect(far.grasp.verifyGrip('P').reason).toMatch(/not between the jaws/)
    const open = setup()
    open.step(0.1)
    expect(open.grasp.verifyGrip('P').reason).toMatch(/did not close/)
    const heavy = setup(undefined, { mass: 0.9 })
    heavy.robot.gripper.close()
    heavy.step(2)
    expect(heavy.grasp.verifyGrip('P').reason).toMatch(/grip slips/)
  })

  it('releases an attached package once the jaws open off it', () => {
    const { robot, registry, step } = setup()
    robot.gripper.close()
    step(2)
    registry.transition('P', 'APPROACHING')
    registry.transition('P', 'GRABBED')
    registry.attach('P', 'R')
    step(0.5)
    expect(registry.get('P').attachment).not.toBeNull()
    robot.gripper.open()
    step(0.2)
    expect(registry.get('P').attachment).toBeNull()
    expect(robot.gripper.isHolding).toBe(false) // still between the open jaws, no longer clamped
  })

  it('the body and jaws collide with a resting package; touching is not a collision', () => {
    const { grasp } = setup({ x: 0.2, y: 0.05, theta: 0 })
    expect(grasp.contact({ x: 0, y: 0, theta: 0 })).toMatchObject({ id: 'P' }) // on the left jaw
    expect(grasp.contact({ x: -0.5, y: 0, theta: 0 })).toBeNull()
    const docked = setup()
    expect(docked.grasp.contact({ x: 0, y: 0, theta: 0 })).toBeNull() // between the open jaws
  })
})

describe('payload and capacity', () => {
  it('scales acceleration and braking with the total mass', () => {
    expect(payloadAccelerationFactor(config, 0)).toBe(1)
    expect(payloadAccelerationFactor(config, 0.55)).toBeCloseTo(0.5)
    expect(motorParamsFromConfig(config).deceleration).toBe(config.motorDeceleration)
    expect(motorParamsFromConfig(config, 0.55).deceleration).toBeCloseTo(config.motorDeceleration / 2)
    const robot = new Robot(config, { x: 0, y: 0, theta: 0 })
    robot.setPayloadMass(0.1)
    expect(robot.motors.left.params.acceleration).toBeCloseTo(config.motorAcceleration * 0.55 / 0.65)
    robot.applyConfig(mergeConfig(config, { maxSpeed: 0.25 }))
    expect(robot.motors.left.params.acceleration).toBeCloseTo(config.motorAcceleration * 0.55 / 0.65) // kept
    expect(() => robot.setPayloadMass(-1)).toThrow(/non-negative/)
  })

  it('limits the payload by capacity, grip friction and the safe stop distance', () => {
    expect(maxPayloadKg(config)).toBeCloseTo(0.169, 3) // braking within the 15 cm stop distance
    expect(maxPayloadKg(mergeConfig(config, { payloadCapacityKg: 0.05 }))).toBe(0.05)
    expect(maxPayloadKg(mergeConfig(config, { gripperForceN: 0.5 }))).toBeCloseTo((2 * 0.8 * 0.5) / 9.81)
  })
})

describe('StationMotion', () => {
  it('drives a signed distance and pivots by a signed angle on odometry, then stops', () => {
    const robot = new Robot(config, { x: 0, y: 0, theta: 0 })
    const odo = new Odometry(robot)
    const motion = new StationMotion()
    const drive = (seconds) => {
      for (let i = 0; i < seconds * 120; i++) {
        odo.update()
        const r = motion.update(odo, robot, config)
        robot.motors.setCommands(r.command.left, r.command.right) // test harness: no arbiter here
        robot.update(1 / 120)
        if (r.done) return true
      }
      return false
    }
    motion.straight(odo, 0.1)
    expect(drive(5)).toBe(true)
    expect(robot.pose.x).toBeCloseTo(0.1, 2)
    motion.pivot(odo, -0.2)
    expect(drive(5)).toBe(true)
    expect(robot.pose.theta).toBeCloseTo(-0.2, 1)
    motion.stop()
    expect(motion.update(odo, robot, config)).toMatchObject({ done: true })
  })
})
