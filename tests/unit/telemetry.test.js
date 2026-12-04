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
