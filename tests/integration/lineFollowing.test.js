/**
 * End-to-end line following in Node: real track geometry, real LDR sampling, the line
 * follower, the control arbiter, the motor model and differential-drive physics.
 * No sensor values are mocked.
 */
import { describe, it, expect } from 'vitest'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { DEFAULT_ROUTE } from '../../src/environment/routes.js'
import { Robot } from '../../src/robot/Robot.js'
import { ControlArbiter, CONTROL_MODES } from '../../src/robot/ControlArbiter.js'
import { FOLLOWER_STATUS as S } from '../../src/robot/LineFollower.js'
import { LineFollowingSystem } from '../../src/simulation/LineFollowingSystem.js'
import { Simulation } from '../../src/simulation/Simulation.js'
import { Logger } from '../../src/utils/Logger.js'
import { DEFAULT_CONFIG, mergeConfig } from '../../src/utils/Constants.js'

const W = 0.02

function setup(trackDef, startPose, { configPatch = {}, mode = 'SIMPLE', enable = true } = {}) {
  const track = buildTrack(trackDef)
  const config = mergeConfig(DEFAULT_CONFIG, configPatch)
  const robot = new Robot(config, startPose)
  const sim = new Simulation({ robot, fixedDt: 1 / 120 })
  const logger = new Logger({ clock: () => sim.simTime })
  const arbiter = new ControlArbiter(robot.motors)
  const system = new LineFollowingSystem({ robot, track, arbiter, logger })
  sim.addStepHook(system.step)
  if (enable) system.enable(mode)
  return { track, robot, sim, logger, arbiter, system }
}

/** Runs the simulation, tracking the worst distance between the sensor midpoint and the line. */
function run(ctx, seconds, until = () => false) {
  const { robot, sim, track } = ctx
  let maxSensorError = 0
  const steps = Math.round(seconds / sim.fixedDt)
  for (let i = 0; i < steps; i++) {
    sim.step()
    const { x, y, theta } = robot.pose
    const f = robot.config.ldrForwardOffset
    maxSensorError = Math.max(maxSensorError, track.distanceToLine(x + f * Math.cos(theta), y + f * Math.sin(theta)))
    if (until()) break
  }
  return { maxSensorError }
}

const straightDef = {
  lineWidth: W,
  paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 3 }] }],
}

describe('line following: straight track', () => {
  it('follows a straight line that starts centred', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0 })
    const { maxSensorError } = run(ctx, 8)
    expect(ctx.robot.pose.x).toBeGreaterThan(1.2)
    expect(maxSensorError).toBeLessThan(0.012)
    expect(ctx.system.follower.status).toBe(S.FOLLOWING)
  })

  it('corrects an initial heading error and converges onto the line', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0.12 }) // ~7° off, drifting left
    run(ctx, 10)
    const { x, y, theta } = ctx.robot.pose
    expect(x).toBeGreaterThan(1.5)
    expect(Math.abs(y)).toBeLessThan(0.03)
    expect(Math.abs(theta)).toBeLessThan(0.25)
    expect(ctx.system.follower.events).not.toContain('LINE_LOST')
  })
})

describe('line following: curved track', () => {
  const sCurve = {
    lineWidth: W,
    paths: [{
      id: 'p',
      start: { x: 0, y: 0, theta: 0 },
      commands: [
        { type: 'straight', length: 0.4 },
        { type: 'left', radius: 0.45, angle: 90 },
        { type: 'straight', length: 0.3 },
        { type: 'right', radius: 0.45, angle: 90 },
        { type: 'straight', length: 0.8 },
      ],
    }],
  }

  for (const mode of ['SIMPLE', 'PID']) {
    it(`follows left and right curves in ${mode} mode without losing the line`, () => {
      const ctx = setup(sCurve, { x: 0.05, y: 0, theta: 0 }, { mode })
      const end = ctx.track.pathPose('p', ctx.track.pathLength('p'))
      const { maxSensorError } = run(ctx, 30, () => ctx.robot.pose.x > end.x - 0.25)
      expect(ctx.robot.pose.x).toBeGreaterThan(end.x - 0.3)
      expect(ctx.robot.pose.y).toBeCloseTo(end.y, 1)
      expect(maxSensorError).toBeLessThan(0.035)
      expect(ctx.system.follower.events).not.toContain('LINE_LOST')
    })
  }
})

describe('line following: recovery', () => {
  it('bridges a short gap in the line without declaring it lost', () => {
    const gapped = {
      lineWidth: W,
      paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [
        { type: 'straight', length: 0.6 }, { type: 'gap', length: 0.04 }, { type: 'straight', length: 1.2 },
      ] }],
    }
    const ctx = setup(gapped, { x: 0.05, y: 0, theta: 0 })
    // Stop well before the end of the line (where losing it would be correct)
    run(ctx, 10, () => ctx.robot.pose.x > 1.3)
    expect(ctx.robot.pose.x).toBeGreaterThan(1.3)
    expect(ctx.system.follower.status).toBe(S.FOLLOWING)
    expect(ctx.system.follower.events).not.toContain('LINE_LOST')
  })

  it('recovers after temporarily losing the line (searches, re-acquires, keeps following)', () => {
    // Start pointing 50° away from the line: the sensors leave it immediately
    const ctx = setup(straightDef, { x: 0.3, y: 0, theta: -0.87 })
    run(ctx, 20, () => ctx.robot.pose.x > 1.5)
    const events = ctx.system.follower.events
    expect(events).toContain('LINE_LOST')
    expect(events).toContain('LINE_REACQUIRED')
    expect(ctx.system.follower.status).toBe(S.FOLLOWING)
    expect(ctx.robot.pose.x).toBeGreaterThan(1.5)
    expect(Math.abs(ctx.robot.pose.y)).toBeLessThan(0.05)
  })

  it('stops (FAILED) when the line cannot be found', () => {
    const ctx = setup(straightDef, { x: 0, y: 1.0, theta: 0 }) // nowhere near the line
    run(ctx, 12)
    expect(ctx.system.follower.status).toBe(S.FAILED)
    expect(ctx.robot.motors.left.command).toBe(0)
    expect(ctx.robot.motors.right.command).toBe(0)
  })
})

describe('line following: default warehouse route and delivery marker', () => {
  it('drives from the start station to the delivery marker and stops there exactly once', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const ctx = setup(DEFAULT_ROUTE, track.stationPose('start'))
    const { maxSensorError } = run(ctx, 90, () => ctx.system.follower.status === S.AT_MARKER)
    expect(ctx.system.follower.status).toBe(S.AT_MARKER)
    expect(ctx.system.markerEvents).toBe(1)
    expect(maxSensorError).toBeLessThan(0.04)
    expect(ctx.system.follower.events).not.toContain('LINE_LOST')

    // Stopped on the delivery marker, not at the intersection
    run(ctx, 2)
    const marker = ctx.track.markers.find((m) => m.type === 'delivery')
    const f = ctx.robot.config.ldrForwardOffset
    const { x, y, theta } = ctx.robot.pose
    expect(ctx.track.markerAt(x + f * Math.cos(theta), y + f * Math.sin(theta))?.id).toBe(marker.id)
    expect(ctx.robot.isMoving).toBe(false)
    expect(ctx.logger.entries.some((e) => /delivery marker/i.test(e.message))).toBe(true)
  })

  it('crosses the intersection without a false marker (both-black < 600 ms)', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const ctx = setup(DEFAULT_ROUTE, track.stationPose('start'))
    const crossing = track.paths.find((p) => p.id !== 'main')
    const crossX = track.pathPose(crossing.id, 0).x
    run(ctx, 60, () => ctx.robot.pose.x > crossX + 0.2 && ctx.robot.pose.y > -0.2)
    expect(ctx.robot.pose.x).toBeGreaterThan(crossX + 0.2)
    expect(ctx.system.markerEvents).toBe(0)
  })

  it('is frame-rate independent (same pose after 20 s at 30 fps and 144 fps)', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const a = setup(DEFAULT_ROUTE, track.stationPose('start'))
    const b = setup(DEFAULT_ROUTE, track.stationPose('start'))
    for (let t = 0; t < 20; t += 1 / 30) a.sim.advance(1 / 30)
    for (let t = 0; t < 20; t += 1 / 144) b.sim.advance(1 / 144)
    expect(Math.abs(a.sim.stepCount - b.sim.stepCount)).toBeLessThanOrEqual(1)
    // Align to the identical number of fixed steps, then the runs must match exactly
    while (a.sim.stepCount < b.sim.stepCount) a.sim.step()
    while (b.sim.stepCount < a.sim.stepCount) b.sim.step()
    expect(a.robot.pose).toEqual(b.robot.pose)
    expect(a.robot.pose.x).toBeGreaterThan(0) // and the robot actually moved
  })
})

describe('control mode arbitration', () => {
  it('manual commands cannot fight the autonomous controller', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0 })
    // A manual source trying to spin the robot every step while AUTO is active
    const rejected = []
    ctx.sim.addStepHook(() => rejected.push(!ctx.arbiter.submit(CONTROL_MODES.MANUAL, -255, 255)))
    run(ctx, 3)
    expect(rejected.every(Boolean)).toBe(true)
    expect(Math.abs(ctx.robot.pose.theta)).toBeLessThan(0.1)
    expect(ctx.robot.pose.x).toBeGreaterThan(0.3)
  })

  it('disabling autonomy stops the motors and returns ownership to MANUAL', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0 })
    run(ctx, 2)
    ctx.system.disable('test')
    expect(ctx.arbiter.mode).toBe(CONTROL_MODES.MANUAL)
    expect(ctx.robot.motors.left.command).toBe(0)
    run(ctx, 2)
    expect(ctx.robot.isMoving).toBe(false)
    expect(ctx.arbiter.submit(CONTROL_MODES.MANUAL, 100, 100)).toBe(true)
  })

  it('samples sensors in manual mode too (readings available for the dashboard)', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0 }, { enable: false })
    run(ctx, 0.1)
    expect(ctx.system.latest).not.toBeNull()
    expect(ctx.system.latest.left.raw).toBeLessThan(ctx.robot.config.linePresenceLevel)
    expect(ctx.robot.isMoving).toBe(false)
  })
})

describe('review regressions', () => {
  it('declares the line lost and stops when driven off the mat onto concrete', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const ctx = setup(DEFAULT_ROUTE, { x: 2.7, y: 0, theta: 0 }) // just outside the mat
    expect(ctx.track.reflectanceAt(2.9, 0)).toBeLessThan(1)
    run(ctx, 12)
    expect(ctx.system.follower.events).toContain('LINE_LOST')
    expect(ctx.system.follower.status).toBe(S.FAILED)
    expect(ctx.robot.pose.x).toBeLessThan(track.mat.maxX + 0.6)
  })

  it('changing the controller mode does not restart a robot stopped at the marker', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const ctx = setup(DEFAULT_ROUTE, track.stationPose('start'))
    run(ctx, 90, () => ctx.system.follower.status === S.AT_MARKER)
    run(ctx, 1) // let the robot brake to a standstill on the marker
    ctx.system.setControllerMode('PID')
    const x = ctx.robot.pose.x
    run(ctx, 3)
    expect(ctx.system.follower.status).toBe(S.AT_MARKER)
    expect(ctx.system.controllerMode).toBe('PID')
    expect(ctx.robot.pose.x).toBeCloseTo(x, 2)
  })

  it('restarts with the new mode when the controller changes while following', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0 })
    run(ctx, 1)
    ctx.system.setControllerMode('PID')
    expect(ctx.system.follower.status).toBe(S.FOLLOWING)
    expect(ctx.system.controllerMode).toBe('PID')
    expect(() => ctx.system.setControllerMode('FUZZY')).toThrow(/mode/)
  })

  it('samples sensors at the configured interval on average (50 Hz for 20 ms)', () => {
    const ctx = setup(straightDef, { x: 0.05, y: 0, theta: 0 }, { enable: false })
    let samples = 0
    let last = null
    ctx.sim.addStepHook(() => {
      if (ctx.system.latest !== last) samples += 1
      last = ctx.system.latest
    })
    run(ctx, 10)
    expect(samples).toBeGreaterThanOrEqual(499)
    expect(samples).toBeLessThanOrEqual(501)
  })

  it('does not report a marker while parked on the intersection in manual mode', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const crossing = track.pathPose('cross', 0.4) // the crossing point
    const f = DEFAULT_CONFIG.ldrForwardOffset
    const ctx = setup(DEFAULT_ROUTE, { x: crossing.x - f, y: crossing.y, theta: 0 }, { enable: false })
    run(ctx, 0.1)
    expect(ctx.system.latest.left.black && ctx.system.latest.right.black).toBe(true)
    run(ctx, 2)
    expect(ctx.system.markerEvents).toBe(0)
  })

  it('reset clears the last reading, command and marker count', () => {
    const track = buildTrack(DEFAULT_ROUTE)
    const ctx = setup(DEFAULT_ROUTE, track.stationPose('start'))
    run(ctx, 90, () => ctx.system.follower.status === S.AT_MARKER)
    ctx.system.reset()
    expect(ctx.system.latest).toBeNull()
    expect(ctx.system.lastCommand).toBeNull()
    expect(ctx.system.markerEvents).toBe(0)
  })
})
