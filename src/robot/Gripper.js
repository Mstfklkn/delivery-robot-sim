/**
 * Servo-controlled gripper (logic only — the meshes live in RobotModel).
 *
 * The SG90-style servo on D8 is commanded with Servo.write(deg) like the Arduino Servo
 * library and slews toward the target at a finite rate. A simple linkage converts the
 * servo angle into the claw-jaw yaw: at gripperClosedDeg the jaws are parallel (gripping),
 * at gripperOpenDeg they are spread open.
 *
 * Phase 5 contact model: when the jaws close on a package, the package is a mechanical stop
 * (setObstruction): the servo cannot travel past the angle at which the pads touch it and
 * stalls there, holding the package with gripperForceN. halt() freezes a movement in
 * progress (Emergency Stop) but never loosens a grip.
 */
import { rampToward } from '../simulation/Physics.js'

const SERVO_MIN_DEG = 0
const SERVO_MAX_DEG = 180
const ARRIVAL_TOLERANCE_DEG = 0.5
/** Jaw yaw per degree of servo travel away from the closed position (linkage ratio). */
const LINKAGE_RATIO = 0.6

/** Jaw yaw (rad, 0 = parallel) produced by a servo angle. */
export function jawYawForServo(config, deg) {
  return (Math.max(0, config.gripperClosedDeg - deg) * LINKAGE_RATIO * Math.PI) / 180
}

/** Servo angle that produces a jaw yaw (rad). Inverse of jawYawForServo. */
export function servoForJawYaw(config, yaw) {
  return config.gripperClosedDeg - (yaw * 180) / (Math.PI * LINKAGE_RATIO)
}

export const GRIPPER_STATES = Object.freeze({
  OPEN: 'OPEN', OPENING: 'OPENING', CLOSING: 'CLOSING', CLOSED: 'CLOSED', HOLDING: 'HOLDING', STOPPED: 'STOPPED',
})

export class Servo {
  constructor({ initialDeg, speedDegPerSec }) {
    this.speedDegPerSec = speedDegPerSec
    this.state = Object.freeze({ angle: initialDeg, target: initialDeg })
    this.limitDeg = null // mechanical stop while increasing the angle (an object between the jaws)
  }

  /** Commands a new target angle (clamped to 0–180°). */
  write(deg) {
    if (typeof deg !== 'number' || !Number.isFinite(deg)) {
      throw new Error(`Servo angle must be a finite number (got ${String(deg)})`)
    }
    const target = Math.max(SERVO_MIN_DEG, Math.min(SERVO_MAX_DEG, deg))
    this.state = Object.freeze({ ...this.state, target })
  }

  /** Returns the servo to `deg` immediately (simulation reset), keeping this instance. */
  reset(deg) {
    this.state = Object.freeze({ angle: deg, target: deg })
  }

  update(dt) {
    const previous = this.state.angle
    let angle = rampToward(previous, this.state.target, this.speedDegPerSec * dt)
    const limit = this.limitDeg
    // Blocked by an object: stall at the contact angle (never jump back if already past it)
    if (limit !== null && angle > limit && this.state.target > limit) angle = Math.max(limit, Math.min(previous, angle))
    if (angle !== previous) this.state = Object.freeze({ ...this.state, angle })
  }

  /** True when the servo pushes against its mechanical stop (commanded beyond it). */
  get isStalled() {
    return this.limitDeg !== null && this.state.target > this.limitDeg + ARRIVAL_TOLERANCE_DEG
      && this.state.angle >= this.limitDeg - ARRIVAL_TOLERANCE_DEG
  }

  get angle() { return this.state.angle }
  get target() { return this.state.target }
  get isMoving() { return Math.abs(this.state.angle - this.state.target) > 1e-9 }
}

export class Gripper {
  /** @param {{gripperOpenDeg:number, gripperClosedDeg:number, servoSpeedDegPerSec:number}} config */
  constructor(config) {
    this.config = config
    this.servo = new Servo({ initialDeg: config.gripperOpenDeg, speedDegPerSec: config.servoSpeedDegPerSec })
  }

  applyConfig(config) {
    const target = this.servo.target
    const wasClosing = target === this.config.gripperClosedDeg
    const wasOpening = target === this.config.gripperOpenDeg
    this.config = config
    this.servo.speedDegPerSec = config.servoSpeedDegPerSec
    // A halted (E-stop) position is kept: a parameter change must never move the jaws
    this.servo.write(wasClosing ? config.gripperClosedDeg : wasOpening ? config.gripperOpenDeg : target)
  }

  open() { this.servo.write(this.config.gripperOpenDeg) }
  close() { this.servo.write(this.config.gripperClosedDeg) }
  toggle() { return this.isCommandedClosed ? this.open() : this.close() }
  update(dt) { this.servo.update(dt) }

  reset() {
    this.servo.speedDegPerSec = this.config.servoSpeedDegPerSec
    this.servo.reset(this.config.gripperOpenDeg)
    this.servo.limitDeg = null
  }

  /**
   * Contact stop for the closing jaws: the servo angle at which the pads touch an object
   * between them (null = nothing between the jaws).
   */
  setObstruction(deg) {
    this.servo.limitDeg = deg === null || deg === undefined ? null : Math.min(deg, this.config.gripperClosedDeg + 1)
  }

  get obstructionDeg() { return this.servo.limitDeg }

  /** Jaws commanded closed and pressing on an object (the servo stalls at the contact angle). */
  get isHolding() {
    const limit = this.servo.limitDeg
    return this.isCommandedClosed && limit !== null && this.servo.angle >= limit - ARRIVAL_TOLERANCE_DEG
  }

  /** Clamping force on the held object (N); zero unless holding. */
  gripForce() {
    return this.isHolding ? this.config.gripperForceN : 0
  }

  /**
   * Freezes a movement in progress where it is (Emergency Stop). A gripper that is holding
   * an object keeps its holding torque: stopping must never drop a package.
   * @returns {boolean} true if a movement was stopped
   */
  halt() {
    if (this.isHolding || !this.servo.isMoving) return false
    this.servo.write(this.servo.angle)
    return true
  }

  get state() {
    if (this.isHolding) return GRIPPER_STATES.HOLDING
    if (this.isClosed) return GRIPPER_STATES.CLOSED
    if (this.isOpen) return GRIPPER_STATES.OPEN
    const target = this.servo.target
    if (target !== this.config.gripperClosedDeg && target !== this.config.gripperOpenDeg && !this.servo.isMoving) {
      return GRIPPER_STATES.STOPPED
    }
    return this.isCommandedClosed ? GRIPPER_STATES.CLOSING : GRIPPER_STATES.OPENING
  }

  get isCommandedClosed() { return this.servo.target === this.config.gripperClosedDeg }

  /** True once the servo has physically reached the open angle. */
  get isOpen() {
    return !this.isCommandedClosed && Math.abs(this.servo.angle - this.config.gripperOpenDeg) <= ARRIVAL_TOLERANCE_DEG
  }

  /** True once the servo has physically reached the closed angle. */
  get isClosed() {
    return this.isCommandedClosed && Math.abs(this.servo.angle - this.config.gripperClosedDeg) <= ARRIVAL_TOLERANCE_DEG
  }

  /** Yaw of each jaw away from parallel (rad). 0 = closed/parallel, positive = spread open. */
  get jawYaw() {
    return jawYawForServo(this.config, this.servo.angle)
  }
}
