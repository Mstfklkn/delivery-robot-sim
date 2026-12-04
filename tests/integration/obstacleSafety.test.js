/**
 * Phase 3 integration: real track, real LDR + ultrasonic sensing against the real obstacle
 * geometry, the safety layers, the control arbiter, motors and physics — no mocked readings.
 */
import { describe, it, expect } from 'vitest'
import { readFileSync, readdirSync, statSync } from 'node:fs'
import { join } from 'node:path'
import { createWorld } from '../../src/simulation/World.js'
import { CONTROL_SOURCES as SRC } from '../../src/robot/ControlArbiter.js'
import { FOLLOWER_STATUS as F } from '../../src/robot/LineFollower.js'
import { OBSTACLE_STATE as O } from '../../src/safety/ObstacleSafetyController.js'
import { ULTRASONIC_STATUS as U } from '../../src/sensors/Ultrasonic.js'
import { ROBOT_DIMENSIONS as D } from '../../src/utils/Constants.js'

const W = 0.02
const STRAIGHT = {
  lineWidth: W,
  paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 4 }] }],
}
const START = { x: 0.05, y: 0, theta: 0 }

function world(obstacles = [], extra = {}) {
  return createWorld({ route: STRAIGHT, obstacles, startPose: START, ...extra })
}
function run(w, seconds, until = () => false) {
  const steps = Math.round(seconds / w.sim.fixedDt)
  for (let i = 0; i < steps; i++) {
    w.sim.step()
    if (until()) return true
  }
  return false
}
/** A 30 cm tall box centred on the line, its near face at x = nearX. */
const boxAt = (nearX, id = 'box') => ({ id, type: 'box', x: nearX + 0.1, y: 0, length: 0.2, width: 0.3, height: 0.3 })
const sensorFaceX = (w) => w.robot.pose.x + D.ultrasonicForwardOffset * Math.cos(w.robot.pose.theta)

describe('normal operation', () => {
  it('follows the track normally when the path is clear', () => {
    const w = world([{ id: 'far', type: 'box', x: 2, y: 0.6, length: 0.2, width: 0.2, height: 0.3 }])
    run(w, 0.3) // safety confirms the path is clear
    expect(w.safety.state).toBe(O.CLEAR)
    w.line.enable('SIMPLE')
    run(w, 8)
    expect(w.robot.pose.x).toBeGreaterThan(1.2)
    expect(w.line.follower.status).toBe(F.FOLLOWING)
    expect(w.safety.state).toBe(O.CLEAR)
  })

  it('blocks motion until the sensor has confirmed a clear path at start-up', () => {
    const w = world()
    w.line.enable('SIMPLE')
    w.sim.step()
    expect(w.safety.state).toBe(O.INITIALIZING)
    expect(w.robot.motors.left.command).toBe(0)
    run(w, 1)
    expect(w.safety.state).toBe(O.CLEAR)
    expect(w.robot.isMoving).toBe(true)
  })
})

describe('obstacle stop and resume (autonomous)', () => {
  function stoppedAtBox() {
    const w = world()
    run(w, 0.3)
    w.line.enable('SIMPLE')
    run(w, 2)
    w.field.add(boxAt(w.robot.pose.x + 0.6)) // an obstacle appears ahead on the line
    const stopped = run(w, 10, () => w.line.follower.status === F.OBSTACLE_WAIT && !w.robot.isMoving)
    return { w, stopped }
  }

  it('stops when an obstacle appears, before touching it', () => {
    const { w, stopped } = stoppedAtBox()
    expect(stopped).toBe(true)
    expect(w.safety.state).toBe(O.OBSTACLE_STOP)
    expect(w.safety.latest.status).toBe(U.VALID)
    expect(w.safety.latest.distanceCm).toBeLessThanOrEqual(15)
    expect(w.safety.latest.hitId).toBe('box')
    expect(w.robot.contact).toBeNull()
    const gapCm = (w.field.get('box').x - 0.1 - sensorFaceX(w)) * 100
    expect(gapCm).toBeGreaterThan(8) // jaws (≈ 8 cm ahead of the sensor) stay clear
    expect([w.robot.motors.left.command, w.robot.motors.right.command]).toEqual([0, 0])
  })

  it('remains stopped while the obstacle is too close', () => {
    const { w } = stoppedAtBox()
    const pose = { ...w.robot.pose }
    run(w, 5)
    expect(w.robot.pose).toEqual(pose)
    expect(w.line.follower.status).toBe(F.OBSTACLE_WAIT)
  })

  it('does not resume at 17 cm, resumes at ≥ 20 cm, and keeps following the line', () => {
    const { w } = stoppedAtBox()
    const face = sensorFaceX(w)
    w.field.remove('box')
    w.field.add(boxAt(face + 0.17))
    run(w, 3)
    expect(w.safety.state).toBe(O.OBSTACLE_STOP)
    expect(w.robot.isMoving).toBe(false)
    w.field.remove('box')
    w.field.add(boxAt(face + 0.6))
    const resumed = run(w, 2, () => w.robot.isMoving)
    expect(resumed).toBe(true)
    expect(w.line.follower.status).toBe(F.FOLLOWING)
    // ...and it stops again for the same box further on
    run(w, 10, () => w.line.follower.status === F.OBSTACLE_WAIT && !w.robot.isMoving)
    expect(w.safety.latest.distanceCm).toBeLessThanOrEqual(15)
  })

  it('resumes safely when the obstacle is removed and preserves the line-following context', () => {
    const { w } = stoppedAtBox()
    const x = w.robot.pose.x
    w.field.remove('box')
    run(w, 3)
    expect(w.line.follower.status).toBe(F.FOLLOWING)
    expect(w.line.controllerMode).toBe('SIMPLE')
    expect(w.robot.pose.x).toBeGreaterThan(x + 0.2)
    expect(w.logger.entries.some((e) => /resuming/i.test(e.message))).toBe(true)
  })

  it('does not resume on invalid readings (sensor fault while stopped)', () => {
    const { w } = stoppedAtBox()
    w.safety.setSensorFault(true)
    w.field.remove('box')
    run(w, 3)
    expect(w.safety.state).toBe(O.SENSOR_FAULT)
    expect(w.robot.isMoving).toBe(false)
    w.safety.setSensorFault(false)
    run(w, 2, () => w.robot.isMoving)
    expect(w.line.follower.status).toBe(F.FOLLOWING)
  })

  it('holds in SENSOR_FAULT if the sensor fails while driving', () => {
    const w = world()
    run(w, 0.3)
    w.line.enable('SIMPLE')
    run(w, 1)
    w.safety.setSensorFault(true)
    run(w, 1)
    expect(w.line.follower.status).toBe(F.SENSOR_FAULT)
    expect(w.robot.isMoving).toBe(false)
  })
})

describe('manual mode cannot bypass obstacle protection', () => {
  it('stops a manual forward drive toward an obstacle and keeps blocking continuous input', () => {
    const w = world([boxAt(0.9)])
    run(w, 0.3)
    w.sim.addStepHook(() => w.arbiter.submit(SRC.MANUAL, 200, 200), { priority: 30 })
    run(w, 10)
    expect(w.safety.state).toBe(O.OBSTACLE_STOP)
    expect(w.robot.isMoving).toBe(false)
    expect(w.robot.contact).toBeNull()
    expect(w.safety.latest.distanceCm).toBeLessThanOrEqual(15)
    expect(w.logger.entries.some((e) => /MANUAL command rejected: OBSTACLE_STOP/.test(e.message))).toBe(true)
  })

  it('blocks every manual command, including reverse, while the obstacle stop is active', () => {
    const w = world([boxAt(0.3)])
    run(w, 0.3)
    expect(w.safety.state).toBe(O.OBSTACLE_STOP)
    w.arbiter.submit(SRC.MANUAL, -200, -200)
    run(w, 1)
    expect(w.robot.pose.x).toBeCloseTo(START.x, 6)
  })
})

describe('collision constraint in the full pipeline (review regression)', () => {
  it('a robot overlapping a wall behind it cannot reverse through it (sensor faces forward)', () => {
    // 12 cm wall straddling the rear deck — e.g. after a hidden cart was re-shown
    const w = world([{ id: 'wall', type: 'box', x: START.x - 0.07, y: 0, length: 0.12, width: 0.6, height: 0.3 }])
    run(w, 0.3)
    expect(w.safety.state).toBe(O.CLEAR) // the forward sensor cannot see it
    w.sim.addStepHook(() => w.arbiter.submit(SRC.MANUAL, -200, -200), { priority: 30 })
    run(w, 3)
    expect(w.robot.pose.x).toBeGreaterThanOrEqual(START.x - 1e-9)
    expect(w.robot.contact).toBe('wall')
  })

  it('placed obstacles and moving carts never let the robot end up deeper in contact', () => {
    const w = world([boxAt(0.3)])
    run(w, 0.3)
    const before = w.robot.pose.x
    w.field.remove('box')
    w.field.add({ id: 'onTop', type: 'box', x: START.x + 0.15, y: 0, length: 0.2, width: 0.3, height: 0.3 }) // overlaps the jaws
    w.safety.setSensorFault(false)
    w.sim.addStepHook(() => w.arbiter.submit(SRC.MANUAL, 200, 200), { priority: 30 })
    run(w, 2)
    expect(w.robot.pose.x).toBeLessThanOrEqual(before + 1e-9)
  })
})

describe('Emergency Stop in the full pipeline', () => {
  it('works while the robot is moving autonomously and never restarts by itself', () => {
    const w = world()
    run(w, 0.3)
    w.line.enable('SIMPLE')
    run(w, 1.5)
    w.safety.emergencyStop('test')
    expect([w.robot.motors.left.command, w.robot.motors.right.command]).toEqual([0, 0])
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    expect(w.line.follower.status).toBe(F.DISABLED)
    run(w, 1)
    expect(w.robot.isMoving).toBe(false)
    expect(w.line.enable('SIMPLE')).toBe(false) // cannot re-enable while latched
    expect(w.safety.resetEmergencyStop({ confirmed: true })).toBe(true)
    const pose = { ...w.robot.pose }
    run(w, 2)
    expect(w.robot.pose).toEqual(pose) // reset restarted nothing
    expect(w.line.enable('SIMPLE')).toBe(true) // explicit new command
    run(w, 1)
    expect(w.robot.isMoving).toBe(true)
  })

  it('works while an obstacle stop is active and outranks it after the obstacle clears', () => {
    const w = world([boxAt(0.3)])
    run(w, 0.3)
    w.arbiter.submit(SRC.MANUAL, 200, 200)
    expect(w.arbiter.blockedBy).toBe('OBSTACLE_SAFETY')
    w.safety.emergencyStop('test')
    expect(w.safety.state).toBe('EMERGENCY_STOP')
    w.arbiter.submit(SRC.MANUAL, 200, 200)
    expect(w.arbiter.blockedBy).toBe('EMERGENCY_STOP') // outranks the active obstacle stop
    w.field.remove('box')
    run(w, 1)
    expect(w.safety.obstacle.state).toBe(O.CLEAR)
    w.arbiter.submit(SRC.MANUAL, 200, 200)
    expect(w.arbiter.blockedBy).toBe('EMERGENCY_STOP') // obstacle cleared, E-stop still holds
    run(w, 1)
    expect(w.robot.isMoving).toBe(false)
    expect(w.safety.state).toBe('EMERGENCY_STOP')
  })

  it('blocks manual, autonomous and Arduino sources alike', () => {
    for (const source of [SRC.MANUAL, SRC.AUTONOMOUS, SRC.ARDUINO]) {
      const w = world()
      run(w, 0.3)
      w.arbiter.setMode(source, 'test')
      w.safety.emergencyStop('test')
      w.arbiter.submit(w.arbiter.mode, 255, 255)
      if (source === SRC.ARDUINO) w.arduino.requestDrive(255, 255)
      run(w, 1)
      expect(w.robot.isMoving, source).toBe(false)
    }
  })
})

describe('moving obstacle on the default route', () => {
  it('stops for the service cart crossing the path, waits, resumes and reaches the delivery marker', async () => {
    const { DEFAULT_ROUTE, DEFAULT_OBSTACLES } = await import('../../src/environment/routes.js')
    const w = createWorld({ route: DEFAULT_ROUTE, obstacles: DEFAULT_OBSTACLES })
    run(w, 0.3)
    w.line.enable('SIMPLE')
    let waitedSteps = 0
    let minEcho = Infinity
    const reached = run(w, 150, () => {
      if (w.line.follower.status === F.OBSTACLE_WAIT) waitedSteps += 1
      if (w.safety.latest?.hitId === 'cart') minEcho = Math.min(minEcho, w.safety.latest.distanceCm)
      return w.line.follower.status === F.AT_MARKER
    })
    expect(reached).toBe(true)
    expect(waitedSteps / 120).toBeGreaterThan(1) // it really stopped for the cart
    expect(minEcho).toBeLessThanOrEqual(15)
    expect(minEcho).toBeGreaterThan(8)
    expect(w.robot.contact).toBeNull()
    expect(w.line.markerEvents).toBe(1)
    expect(w.logger.entries.some((e) => /OBSTACLE_STOP: echo at .* \(cart\)/.test(e.message))).toBe(true)
  })

  it('never deadlocks with a cart that is already inside the robot keep-out zone', async () => {
    const { ObstacleField } = await import('../../src/environment/ObstacleField.js')
    const field = new ObstacleField([{ id: 'c', type: 'box', x: 0, y: 0, length: 0.2, width: 0.2, height: 0.3,
      motion: { path: [{ x: 0, y: 0 }, { x: 0, y: 2 }], speed: 0.1, pauseMs: 0 } }])
    const robotAt = { x: 0, y: -0.15 } // overlapping zone below the cart
    const dist = (s) => Math.hypot(s.x - robotAt.x, s.y - robotAt.y)
    field.update(1, (cand, cur) => dist(cand) < 0.3 && (dist(cur) >= 0.3 || dist(cand) < dist(cur)))
    expect(field.get('c').y).toBeCloseTo(0.1) // moved away instead of waiting forever
  })
})

describe('single authoritative motor-command path', () => {
  it('no module other than the ControlArbiter writes motor commands', () => {
    const root = new URL('../../src/', import.meta.url).pathname
    const files = []
    const walk = (dir) => readdirSync(dir).forEach((name) => {
      const path = join(dir, name)
      if (statSync(path).isDirectory()) walk(path)
      else if (name.endsWith('.js')) files.push(path)
    })
    walk(root)
    const writes = /motors\.(setCommands|stop)\(|\.(left|right)\.setCommand\(/
    const offenders = files
      .filter((f) => !f.endsWith('ControlArbiter.js') && !f.endsWith('Motors.js'))
      .filter((f) => writes.test(readFileSync(f, 'utf8')))
      .map((f) => f.replace(root, ''))
    expect(offenders).toEqual([])
    // The only other motor-state changes may zero things, and only in Robot.js (reset/stall)
    const zeroing = /motors\.(reset|stall)\(/
    const zeroers = files.filter((f) => !f.endsWith('Motors.js') && zeroing.test(readFileSync(f, 'utf8')))
    expect(zeroers.map((f) => f.replace(root, ''))).toEqual(['robot/Robot.js'])
  })
})
