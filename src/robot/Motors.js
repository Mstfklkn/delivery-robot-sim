/**
 * DC gear motors driven by an L293D H-bridge.
 *
 * Commands use the Arduino convention: a signed PWM duty in [-255, 255]
 * (sign = direction via IN1/IN2, magnitude = analogWrite() on EN). The motor model maps
 * duty linearly to a target wheel surface speed and slews toward it with separate
 * acceleration/deceleration limits, which gives smooth, realistic speed changes.
 */
import { rampToward } from '../simulation/Physics.js'

export const PWM_MAX = 255

function clampPwm(pwm) {
  return Math.max(-PWM_MAX, Math.min(PWM_MAX, pwm))
}

/** Maps a signed PWM duty to a target wheel surface speed (m/s). */
export function pwmToVelocity(pwm, maxSpeed) {
  return (clampPwm(pwm) / PWM_MAX) * maxSpeed
}

/**
 * Slews a wheel speed toward its target: speeding up uses `acceleration`, slowing down uses
 * `deceleration`. A direction reversal is split at zero — braking first, then accelerating
 * for whatever is left of the step.
 */
export function slewVelocity(velocity, target, acceleration, deceleration, dt) {
  const reversing = velocity !== 0 && target !== 0 && Math.sign(target) !== Math.sign(velocity)
  if (reversing) {
    const timeToZero = Math.abs(velocity) / deceleration
    if (timeToZero >= dt) return rampToward(velocity, 0, deceleration * dt)
    return rampToward(0, target, acceleration * (dt - timeToZero))
  }
  const rate = Math.abs(target) > Math.abs(velocity) ? acceleration : deceleration
  return rampToward(velocity, target, rate * dt)
}

const INITIAL_STATE = Object.freeze({ command: 0, velocity: 0, wheelAngle: 0 })

export class DCMotor {
  /**
   * @param {{maxSpeed:number, acceleration:number, deceleration:number, wheelRadius:number}} params
   */
  constructor(params) {
    this.params = Object.freeze({ ...params })
    this.state = INITIAL_STATE
  }

  /** Updates physical parameters (e.g. from the dashboard) while keeping the motion state. */
  configure(patch) {
    this.params = Object.freeze({ ...this.params, ...patch })
  }

  /** Signed PWM duty in [-255, 255]; values are clamped and rounded like analogWrite(). */
  setCommand(pwm) {
    if (typeof pwm !== 'number' || !Number.isFinite(pwm)) {
      throw new Error(`Motor PWM command must be a finite number (got ${String(pwm)})`)
    }
    this.state = { ...this.state, command: Math.round(clampPwm(pwm)) }
  }

  update(dt) {
    const { maxSpeed, acceleration, deceleration, wheelRadius } = this.params
    const { command, velocity, wheelAngle } = this.state
    const target = pwmToVelocity(command, maxSpeed)
    const nextVelocity = slewVelocity(velocity, target, acceleration, deceleration, dt)
    // Trapezoidal integration of wheel angle over the step
    const averageVelocity = (velocity + nextVelocity) / 2
    this.state = {
      command,
      velocity: nextVelocity,
      wheelAngle: wheelAngle + (averageVelocity / wheelRadius) * dt,
    }
  }

  reset() {
    this.state = INITIAL_STATE
  }

  /** The wheel is mechanically blocked: surface speed drops to zero, command unchanged. */
  stall() {
    this.state = { ...this.state, velocity: 0 }
  }

  get command() { return this.state.command }
  /** Wheel surface speed (m/s). */
  get velocity() { return this.state.velocity }
  /** Accumulated wheel rotation (rad), used to animate the wheel mesh. */
  get wheelAngle() { return this.state.wheelAngle }
  /** Wheel angular speed (rad/s). */
  get angularVelocity() { return this.state.velocity / this.params.wheelRadius }
}

/** Two-channel L293D driver: channel 1 = left motor (EN1/IN1/IN2), channel 2 = right (EN2/IN3/IN4). */
export class MotorDriver {
  constructor(params) {
    this.left = new DCMotor(params)
    this.right = new DCMotor(params)
  }

  configure(patch) {
    this.left.configure(patch)
    this.right.configure(patch)
  }

  setCommands(leftPwm, rightPwm) {
    this.left.setCommand(leftPwm)
    this.right.setCommand(rightPwm)
  }

  stop() {
    this.setCommands(0, 0)
  }

  update(dt) {
    this.left.update(dt)
    this.right.update(dt)
  }

  reset() {
    this.left.reset()
    this.right.reset()
  }

  stall() {
    this.left.stall()
    this.right.stall()
  }
}

/**
 * Builds DCMotor parameters from the simulation config. A payload (kg) scales acceleration
 * and deceleration by robotMass / (robotMass + payload): the same motor force moves more
 * mass. Without a payload the factor is exactly 1.
 */
export function motorParamsFromConfig(config, payloadKg = 0) {
  const factor = payloadKg > 0 && config.robotMassKg ? config.robotMassKg / (config.robotMassKg + payloadKg) : 1
  return {
    maxSpeed: config.maxSpeed,
    acceleration: config.motorAcceleration * factor,
    deceleration: config.motorDeceleration * factor,
    wheelRadius: config.wheelRadius,
  }
}
