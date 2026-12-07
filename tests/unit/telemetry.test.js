import { describe, it, expect } from 'vitest'
import { createTelemetrySnapshot } from '../../src/ui/Telemetry.js'
import { Robot } from '../../src/robot/Robot.js'
import { Simulation } from '../../src/simulation/Simulation.js'
import { DEFAULT_CONFIG } from '../../src/utils/Constants.js'

describe('createTelemetrySnapshot', () => {
  it('reports pose, heading in degrees, motor PWM/speed/RPM and gripper state', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 1.234, y: -0.5, theta: Math.PI / 2 })
    const sim = new Simulation({ robot, fixedDt: 0.01 })
    robot.motors.setCommands(255, 255)
    sim.advance(2)
    const t = createTelemetrySnapshot({ robot, sim, mode: 'MANUAL', fps: 60 })

    expect(t.mode).toBe('MANUAL')
    expect(t.paused).toBe(false)
    expect(t.time).toBeCloseTo(0.25) // clamped to maxFrameTime
    expect(t.pose.headingDeg).toBeCloseTo(90)
    expect(t.motors.left.pwm).toBe(255)
    expect(t.motors.left.speed).toBeCloseTo(robot.motors.left.velocity)
    // rpm = v / r / (2 PI) * 60
    expect(t.motors.left.rpm).toBeCloseTo((robot.motors.left.velocity / DEFAULT_CONFIG.wheelRadius / (2 * Math.PI)) * 60)
    expect(t.gripper.angle).toBe(DEFAULT_CONFIG.gripperOpenDeg)
    expect(t.gripper.state).toBe('OPEN')
    expect(t.fps).toBe(60)
    expect(Object.isFrozen(t)).toBe(true)
  })

  it('reports heading in [0, 360)', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: -Math.PI / 2 })
    const sim = new Simulation({ robot })
    expect(createTelemetrySnapshot({ robot, sim, mode: 'MANUAL' }).pose.headingDeg).toBeCloseTo(270)
  })

  it('reports MOVING gripper state while the servo travels', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 0.01 })
    robot.gripper.close()
    sim.advance(0.05)
    expect(createTelemetrySnapshot({ robot, sim, mode: 'MANUAL' }).gripper.state).toBe('CLOSING')
  })
})

describe('createTelemetrySnapshot with line following', () => {
  it('includes LDR readings, line status, controller error and marker state', async () => {
    const { buildTrack } = await import('../../src/environment/TrackGeometry.js')
    const { ControlArbiter } = await import('../../src/robot/ControlArbiter.js')
    const { LineFollowingSystem } = await import('../../src/simulation/LineFollowingSystem.js')
    const { Logger } = await import('../../src/utils/Logger.js')
    const track = buildTrack({
      lineWidth: 0.02,
      paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 2 }] }],
    })
    const robot = new Robot(DEFAULT_CONFIG, { x: 0.05, y: 0, theta: 0 })
    const sim = new Simulation({ robot })
    const arbiter = new ControlArbiter(robot.motors)
    const line = new LineFollowingSystem({ robot, track, arbiter, logger: new Logger() })
    sim.addStepHook(line.step)

    const before = createTelemetrySnapshot({ robot, sim, mode: arbiter.mode, line })
    expect(before.line.left).toBeNull() // nothing sampled yet

    line.enable('PID')
    sim.advance(0.1)
    const t = createTelemetrySnapshot({ robot, sim, mode: arbiter.mode, line })
    expect(t.mode).toBe('AUTONOMOUS')
    expect(t.line.left.raw).toBeGreaterThan(0)
    expect(t.line.right.raw).toBeLessThanOrEqual(1023)
    expect(t.line.threshold).toBe(500)
    expect(t.line.lineDetected).toBe(true)
    expect(t.line.status).toBe('FOLLOWING')
    expect(t.line.controllerMode).toBe('PID')
    expect(t.line.error).toBeCloseTo(0)
    expect(t.line.marker).toEqual({ state: 'IDLE', progressMs: 0, dwellMs: 600, count: 0 })
  })

  it('omits line data when no line system is given (Phase 1 compatibility)', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
    const t = createTelemetrySnapshot({ robot, sim: new Simulation({ robot }), mode: 'MANUAL' })
    expect(t.line).toBeNull()
  })
})

describe('createTelemetrySnapshot with the safety system (Phase 3)', () => {
  it('reports ultrasonic reading, safety state, E-stop latch, control source and last event', async () => {
    const { createWorld } = await import('../../src/simulation/World.js')
    const w = createWorld({
      obstacles: [{ id: 'box', type: 'box', x: -1.5, y: -1.2, length: 0.2, width: 0.3, height: 0.3 }], // ≈ 35 cm ahead of the start
    })
    w.sim.advance(0.2)
    const t = createTelemetrySnapshot({ robot: w.robot, sim: w.sim, mode: w.arbiter.mode, line: w.line, safety: w.safety, arbiter: w.arbiter })
    expect(t.safety.ultrasonic.status).toBe('VALID')
    expect(t.safety.ultrasonic.distanceCm).toBeGreaterThan(20)
    expect(t.safety.ultrasonic.hitId).toBe('box')
    expect(t.safety.state).toBe('CLEAR')
    expect(t.safety.thresholds).toEqual({ stopCm: 15, clearCm: 20, rangeCm: 200 })
    expect(t.safety.estop).toEqual({ latched: false, reason: null, rejected: 0 })
    expect(t.safety.controlSource).toBe('MANUAL')
    expect(t.safety.lastEvent.message).toMatch(/clear/)

    w.safety.emergencyStop('test')
    const e = createTelemetrySnapshot({ robot: w.robot, sim: w.sim, mode: w.arbiter.mode, line: w.line, safety: w.safety, arbiter: w.arbiter })
    expect(e.safety.state).toBe('EMERGENCY_STOP')
    expect(e.safety.estop.latched).toBe(true)
    expect(e.safety.lastEvent.level).toBe('error')
  })

  it('omits safety data when no safety system is given', () => {
    const robot = new Robot(DEFAULT_CONFIG, { x: 0, y: 0, theta: 0 })
    expect(createTelemetrySnapshot({ robot, sim: new Simulation({ robot }), mode: 'MANUAL' }).safety).toBeNull()
  })
})

describe('createTelemetrySnapshot with the Arduino link (Phase 7)', () => {
  it('passes the simulated Arduino 2 view through, and null without it', async () => {
    const { createWorld } = await import('../../src/simulation/World.js')
    const w = createWorld()
    for (let i = 0; i < 120; i += 1) w.sim.step()
    const t = createTelemetrySnapshot({ robot: w.robot, sim: w.sim, mode: 'MANUAL', telemetry: w.telemetry })
    expect(t.arduinoLink.lcd).toEqual(['IDLE            ', 'LINK OK         '])
    expect(Object.isFrozen(t.arduinoLink)).toBe(true)
    expect(createTelemetrySnapshot({ robot: w.robot, sim: w.sim, mode: 'MANUAL' }).arduinoLink).toBeNull()
  })
})
