import { describe, it, expect } from 'vitest'
import { Robot } from '../../src/robot/Robot.js'
import { Simulation } from '../../src/simulation/Simulation.js'
import { DEFAULT_CONFIG, mergeConfig } from '../../src/utils/Constants.js'

const FAST_MOTORS = mergeConfig(DEFAULT_CONFIG, { motorAcceleration: 50, motorDeceleration: 50 })

function runFor(sim, seconds, frameDt) {
  let t = 0
  while (t < seconds - 1e-9) {
    const dt = Math.min(frameDt, seconds - t)
    sim.advance(dt)
    t += dt
  }
}

describe('Robot + Simulation (differential drive integration)', () => {
  it('stays stationary with no motor commands', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0.5, y: -0.2, theta: 1 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    runFor(sim, 2, 1 / 60)
    expect(robot.pose).toEqual({ x: 0.5, y: -0.2, theta: 1 })
  })

  it('drives forward the expected distance at full PWM', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(255, 255)
    runFor(sim, 2, 1 / 60)
    // ~maxSpeed * 2 s, minus a tiny distance lost while accelerating
    expect(robot.pose.x).toBeGreaterThan(FAST_MOTORS.maxSpeed * 2 - 0.01)
    expect(robot.pose.x).toBeLessThanOrEqual(FAST_MOTORS.maxSpeed * 2 + 1e-9)
    expect(Math.abs(robot.pose.y)).toBeLessThan(1e-9)
  })

  it('reverses', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(-255, -255)
    runFor(sim, 1, 1 / 60)
    expect(robot.pose.x).toBeLessThan(-0.25)
  })

  it('rotates around its center when the wheels counter-rotate', () => {
    const robot = new Robot(FAST_MOTORS, { x: 1, y: 1, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(-150, 150)
    runFor(sim, 1, 1 / 60)
    expect(robot.pose.x).toBeCloseTo(1, 9)
    expect(robot.pose.y).toBeCloseTo(1, 9)
    expect(robot.pose.theta).toBeGreaterThan(0.5)
  })

  it('is frame-rate independent (30 fps vs 144 fps give the same pose)', () => {
    const make = () => {
      const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
      robot.motors.setCommands(180, 240)
      return { robot, sim: new Simulation({ robot, fixedDt: 1 / 120 }) }
    }
    const slow = make()
    const fast = make()
    runFor(slow.sim, 3, 1 / 30)
    runFor(fast.sim, 3, 1 / 144)
    expect(slow.sim.stepCount).toBe(fast.sim.stepCount)
    expect(slow.robot.pose.x).toBeCloseTo(fast.robot.pose.x, 9)
    expect(slow.robot.pose.y).toBeCloseTo(fast.robot.pose.y, 9)
    expect(slow.robot.pose.theta).toBeCloseTo(fast.robot.pose.theta, 9)
  })

  it('does not advance while paused', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(255, 255)
    sim.pause()
    runFor(sim, 1, 1 / 60)
    expect(robot.pose.x).toBe(0)
    expect(sim.simTime).toBe(0)
    sim.resume()
    runFor(sim, 0.5, 1 / 60)
    expect(robot.pose.x).toBeGreaterThan(0)
  })

  it('clamps huge frame gaps (e.g. a backgrounded tab) to avoid a spiral of death', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120, maxFrameTime: 0.25 })
    const steps = sim.advance(10)
    expect(steps).toBe(30)
  })

  it('invokes step hooks in order before the robot is integrated', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 0.01 })
    const calls = []
    sim.addStepHook((dt, time) => calls.push(['a', dt, time]))
    sim.addStepHook((dt) => calls.push(['b', dt]))
    sim.advance(0.02)
    expect(calls).toEqual([['a', 0.01, 0], ['b', 0.01], ['a', 0.01, 0.01], ['b', 0.01]])
  })

  it('applies runtime configuration changes to the robot (e.g. wheelbase)', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    robot.applyConfig(mergeConfig(FAST_MOTORS, { wheelBase: 0.28 }))
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(-100, 100)
    runFor(sim, 1, 1 / 60)
    const wideTheta = robot.pose.theta

    const robot2 = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    const sim2 = new Simulation({ robot: robot2, fixedDt: 1 / 120 })
    robot2.motors.setCommands(-100, 100)
    runFor(sim2, 1, 1 / 60)
    expect(robot2.pose.theta).toBeCloseTo(wideTheta * 2, 2)
  })

  it('resetPose places the robot and stops it', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(255, 255)
    runFor(sim, 1, 1 / 60)
    robot.resetPose({ x: 2, y: 2, theta: 0 })
    expect(robot.pose).toEqual({ x: 2, y: 2, theta: 0 })
    expect(robot.motors.left.velocity).toBe(0)
  })
})

describe('Simulation housekeeping', () => {
  it('reports isMoving and supports hook unsubscription and single steps', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 0.01 })
    let calls = 0
    const unsubscribe = sim.addStepHook(() => { calls += 1 })
    sim.step()
    unsubscribe()
    sim.step()
    expect(calls).toBe(1)
    expect(robot.isMoving).toBe(false)
    robot.motors.setCommands(255, 255)
    sim.step()
    expect(robot.isMoving).toBe(true)
    expect(sim.alpha).toBeGreaterThanOrEqual(0)
  })

  it('rejects invalid construction and invalid poses', () => {
    expect(() => new Simulation({})).toThrow(/robot/)
    expect(() => new Simulation({ robot: new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 }), fixedDt: 0 })).toThrow(/fixedDt/)
    expect(() => new Robot(DEFAULT_CONFIG, { x: 0, y: NaN, theta: 0 })).toThrow(/pose/)
  })

  it('ignores invalid frame times', () => {
    const sim = new Simulation({ robot: new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 }) })
    expect(sim.advance(NaN)).toBe(0)
    expect(sim.advance(-1)).toBe(0)
  })
})

describe('pose integration accuracy', () => {
  it('uses the mean wheel speed over each step (distance matches the trapezoidal speed profile)', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 }) // accel 0.6 m/s^2
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(255, 255)
    sim.advance(0.25) // still accelerating: x = a t^2 / 2
    expect(robot.pose.x).toBeCloseTo(0.5 * 0.6 * 0.25 * 0.25, 6)
  })
})

describe('Simulation hook priorities (Phase 3)', () => {
  it('runs hooks by ascending priority, registration order within a priority', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 0.01 })
    const order = []
    sim.addStepHook(() => order.push('manual'), { priority: 30 })
    sim.addStepHook(() => order.push('safety'), { priority: 10 })
    sim.addStepHook(() => order.push('default-a'))
    sim.addStepHook(() => order.push('autonomy'), { priority: 20 })
    sim.addStepHook(() => order.push('default-b'))
    sim.step()
    expect(order).toEqual(['safety', 'autonomy', 'manual', 'default-a', 'default-b'])
  })
})

describe('Robot collision constraint (Phase 3)', () => {
  it('rejects a step that would move the robot into an obstacle and stalls the wheels', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    robot.setCollisionCheck((pose) => (pose.x > 0.1 ? { id: 'wall', depth: pose.x - 0.1 } : null))
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(255, 255)
    runFor(sim, 2, 1 / 60)
    expect(robot.pose.x).toBeLessThanOrEqual(0.1)
    expect(robot.pose.x).toBeGreaterThan(0.09)
    expect(robot.contact).toBe('wall')
    expect(robot.motors.left.velocity).toBe(0)
    robot.motors.setCommands(-255, -255) // backing away is allowed
    runFor(sim, 0.5, 1 / 60)
    expect(robot.pose.x).toBeLessThan(0.09)
    expect(robot.contact).toBeNull()
  })
})

describe('collision constraint while already in contact (review)', () => {
  it('never lets the robot move deeper into an obstacle it already touches', () => {
    const robot = new Robot(FAST_MOTORS, { x: 0, y: 0, theta: 0 })
    // A wall whose penetration grows as the robot moves toward -x (a reversing robot)
    robot.setCollisionCheck((pose) => (pose.x < 0.01 ? { id: 'wall', depth: 0.01 - pose.x } : null))
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    robot.motors.setCommands(-200, -200)
    runFor(sim, 2, 1 / 60)
    expect(robot.pose.x).toBe(0) // started in contact: may not go deeper
    expect(robot.contact).toBe('wall')
    robot.motors.setCommands(200, 200) // moving out of the contact is allowed
    runFor(sim, 0.5, 1 / 60)
    expect(robot.pose.x).toBeGreaterThan(0.01)
  })
})
