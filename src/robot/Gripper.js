/**
 * Servo-controlled gripper (logic only — the meshes live in RobotModel).
 *
 * The SG90-style servo on D8 is commanded with Servo.write(deg) like the Arduino Servo
 * library and slews toward the target at a finite rate. A simple linkage converts the
 * servo angle into the claw-jaw yaw: at gripperClosedDeg the jaws are parallel (gripping),
 * at gripperOpenDeg they are spread open.
 */
import { rampToward } from '../simulation/Physics.js'

const SERVO_MIN_DEG = 0
const SERVO_MAX_DEG = 180
const ARRIVAL_TOLERANCE_DEG = 0.5
/** Jaw yaw per degree of servo travel away from the closed position (linkage ratio). */
const LINKAGE_RATIO = 0.6

export class Servo {
  constructor({ initialDeg, speedDegPerSec }) {
    this.speedDegPerSec = speedDegPerSec
    this.state = Object.freeze({ angle: initialDeg, target: initialDeg })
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
    const angle = rampToward(this.state.angle, this.state.target, this.speedDegPerSec * dt)
    this.state = Object.freeze({ ...this.state, angle })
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
    const wasClosing = this.servo.target === this.config.gripperClosedDeg
    this.config = config
    this.servo.speedDegPerSec = config.servoSpeedDegPerSec
    this.servo.write(wasClosing ? config.gripperClosedDeg : config.gripperOpenDeg)
  }

  open() { this.servo.write(this.config.gripperOpenDeg) }
  close() { this.servo.write(this.config.gripperClosedDeg) }
  toggle() { return this.isCommandedClosed ? this.open() : this.close() }
  update(dt) { this.servo.update(dt) }

  reset() {
    this.servo.speedDegPerSec = this.config.servoSpeedDegPerSec
    this.servo.reset(this.config.gripperOpenDeg)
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
    const degFromClosed = Math.max(0, this.config.gripperClosedDeg - this.servo.angle)
    return (degFromClosed * LINKAGE_RATIO * Math.PI) / 180
  }
}
