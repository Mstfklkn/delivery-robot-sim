import { describe, it, expect } from 'vitest'
import { DCMotor, MotorDriver, pwmToVelocity, PWM_MAX } from '../../src/robot/Motors.js'

const MOTOR = { maxSpeed: 0.3, acceleration: 0.6, deceleration: 1.2, wheelRadius: 0.033 }

describe('pwmToVelocity', () => {
  it('maps the Arduino PWM range linearly onto wheel surface speed', () => {
    expect(PWM_MAX).toBe(255)
    expect(pwmToVelocity(255, 0.3)).toBeCloseTo(0.3)
    expect(pwmToVelocity(-255, 0.3)).toBeCloseTo(-0.3)
    expect(pwmToVelocity(127.5, 0.3)).toBeCloseTo(0.15)
  })

  it('clamps out-of-range commands', () => {
    expect(pwmToVelocity(1000, 0.3)).toBeCloseTo(0.3)
    expect(pwmToVelocity(-1000, 0.3)).toBeCloseTo(-0.3)
  })
})

describe('DCMotor', () => {
  it('starts at rest', () => {
    const motor = new DCMotor(MOTOR)
    expect(motor.velocity).toBe(0)
    expect(motor.command).toBe(0)
  })

  it('accelerates smoothly at the configured rate', () => {
    const motor = new DCMotor(MOTOR)
    motor.setCommand(255)
    motor.update(0.1)
    expect(motor.velocity).toBeCloseTo(0.06) // 0.6 m/s^2 * 0.1 s
    motor.update(1)
    expect(motor.velocity).toBeCloseTo(0.3) // capped at max speed
  })

  it('decelerates at the deceleration rate', () => {
    const motor = new DCMotor(MOTOR)
    motor.setCommand(255)
    motor.update(1)
    motor.setCommand(0)
    motor.update(0.1)
    expect(motor.velocity).toBeCloseTo(0.3 - 0.12)
  })

  it('reaches reverse speed through zero', () => {
    const motor = new DCMotor(MOTOR)
    motor.setCommand(-255)
    motor.update(2)
    expect(motor.velocity).toBeCloseTo(-0.3)
  })

  it('accumulates wheel rotation angle from surface speed', () => {
    const motor = new DCMotor({ ...MOTOR, acceleration: 1000, deceleration: 1000 })
    motor.setCommand(255)
    motor.update(0.001) // reach full speed almost instantly
    const before = motor.wheelAngle
    motor.update(1)
    expect(motor.wheelAngle - before).toBeCloseTo(0.3 / 0.033, 3)
    expect(motor.angularVelocity).toBeCloseTo(0.3 / 0.033)
  })

  it('rejects non-numeric commands', () => {
    const motor = new DCMotor(MOTOR)
    expect(() => motor.setCommand('fast')).toThrow(/PWM/)
    expect(() => motor.setCommand(NaN)).toThrow(/PWM/)
  })

  it('clamps PWM commands to +/-255 and rounds to integer duty', () => {
    const motor = new DCMotor(MOTOR)
    motor.setCommand(400)
    expect(motor.command).toBe(255)
    motor.setCommand(-12.6)
    expect(motor.command).toBe(-13)
  })

  it('applies new parameters without losing current velocity', () => {
    const motor = new DCMotor(MOTOR)
    motor.setCommand(255)
    motor.update(1)
    motor.configure({ maxSpeed: 0.2 })
    motor.update(1)
    expect(motor.velocity).toBeCloseTo(0.2)
  })

  it('reset() returns to rest', () => {
    const motor = new DCMotor(MOTOR)
    motor.setCommand(200)
    motor.update(1)
    motor.reset()
    expect(motor.velocity).toBe(0)
    expect(motor.command).toBe(0)
    expect(motor.wheelAngle).toBe(0)
  })
})

describe('MotorDriver (L293D pair)', () => {
  it('drives the left and right motors independently', () => {
    const driver = new MotorDriver(MOTOR)
    driver.setCommands(255, -255)
    driver.update(2)
    expect(driver.left.velocity).toBeCloseTo(0.3)
    expect(driver.right.velocity).toBeCloseTo(-0.3)
  })

  it('stop() sets both commands to zero', () => {
    const driver = new MotorDriver(MOTOR)
    driver.setCommands(200, 200)
    driver.stop()
    expect(driver.left.command).toBe(0)
    expect(driver.right.command).toBe(0)
  })
})

describe('DCMotor direction reversal', () => {
  it('decelerates to zero, then accelerates for the remainder of the step', () => {
    const motor = new DCMotor({ maxSpeed: 0.3, acceleration: 0.6, deceleration: 1.2, wheelRadius: 0.033 })
    motor.setCommand(255)
    motor.update(1) // +0.3
    motor.setCommand(-255)
    motor.update(0.25) // 0.3/1.2 = 0.25 s to reach zero exactly
    expect(motor.velocity).toBeCloseTo(0)
    motor.setCommand(255)
    motor.update(0.5)
    motor.setCommand(-255)
    // from +0.3: 0.25 s braking to 0, then 0.1 s accelerating at 0.6 => -0.06
    motor.update(0.35)
    expect(motor.velocity).toBeCloseTo(-0.06)
  })
})
