/**
 * Line-following controller for two LDRs straddling a narrow black line.
 *
 * Input: LDR readings only (raw ADC + thresholded black flag). Output: left/right PWM,
 * which the caller submits through the ControlArbiter → MotorDriver → physics.
 *
 * Modes
 *   SIMPLE (default, Arduino-style, deterministic):
 *     left black → steer left · right black → steer right · otherwise straight
 *   PID: normalised analog error e = (right − left) / (white − black) ∈ [−1, 1]
 *     steer = Kp·e + Ki·∫e + Kd·de/dt
 *
 * Line presence (isLineInView): the sensors straddle the line, so "both white" is normal.
 * Their analog readings still dip when the line is near (partial coverage of the field of
 * view), so the line counts as "in view" while a reading is below linePresenceLevel —
 * except when both readings are uniformly mid-grey, which is a plain darker floor
 * (concrete outside the mat), not a line edge.
 * Loss & recovery: out of view for lineLossMs → LINE_LOST; pivot toward the side the
 * line was last seen (SEARCHING) until it is re-acquired, or stop (FAILED) after
 * lineSearchTimeoutMs.
 *
 * Safety holds (Phase 3): while the safety layer blocks motion the follower waits in
 * OBSTACLE_WAIT or SENSOR_FAULT with zero output and frozen timers, remembering whether it
 * was FOLLOWING or SEARCHING; resumeFromSafety() returns to exactly that state. All status
 * changes go through FOLLOWER_TRANSITIONS — anything else throws.
 */
import { LDR_MODEL, LINE_CONTROLLER_MODES } from '../utils/Constants.js'
import { mixDifferential } from './RobotController.js'

export const FOLLOWER_STATUS = Object.freeze({
  DISABLED: 'DISABLED',
  FOLLOWING: 'FOLLOWING',
  SEARCHING: 'SEARCHING',
  AT_MARKER: 'AT_MARKER',
  FAILED: 'FAILED',
  OBSTACLE_WAIT: 'OBSTACLE_WAIT',
  SENSOR_FAULT: 'SENSOR_FAULT',
})

const S = FOLLOWER_STATUS

/** Allowed status transitions (start()/stop() are hard resets to DISABLED first). */
export const FOLLOWER_TRANSITIONS = Object.freeze({
  DISABLED: Object.freeze([S.FOLLOWING]),
  FOLLOWING: Object.freeze([S.SEARCHING, S.AT_MARKER, S.OBSTACLE_WAIT, S.SENSOR_FAULT, S.DISABLED]),
  SEARCHING: Object.freeze([S.FOLLOWING, S.FAILED, S.OBSTACLE_WAIT, S.SENSOR_FAULT, S.DISABLED]),
  OBSTACLE_WAIT: Object.freeze([S.FOLLOWING, S.SEARCHING, S.SENSOR_FAULT, S.DISABLED]),
  SENSOR_FAULT: Object.freeze([S.FOLLOWING, S.SEARCHING, S.OBSTACLE_WAIT, S.DISABLED]),
  AT_MARKER: Object.freeze([S.DISABLED]),
  FAILED: Object.freeze([S.DISABLED]),
})

const HOLD_FOR = Object.freeze({ OBSTACLE_STOP: S.OBSTACLE_WAIT, INITIALIZING: S.OBSTACLE_WAIT, SENSOR_FAULT: S.SENSOR_FAULT })
const isHold = (status) => status === S.OBSTACLE_WAIT || status === S.SENSOR_FAULT
const ADC_SPAN = LDR_MODEL.whiteAdc - LDR_MODEL.blackAdc
const SIDE_DEADBAND_ADC = 5
/** Straddling a line keeps at least one reading above this; uniform floors below it are not a line. */
const LINE_DIP_FLOOR_ADC = 680
/** Readings closer than this (plus 3σ of noise) are "uniform", i.e. no line edge between them. */
const UNIFORM_TOLERANCE_ADC = 60

/**
 * True if the line is within the sensors' field of view.
 * @param {{left:{raw:number,black:boolean}, right:{raw:number,black:boolean}}} reading
 */
export function isLineInView(reading, config) {
  const { left, right } = reading
  if (left.black || right.black) return true
  if (Math.min(left.raw, right.raw) >= config.linePresenceLevel) return false
  const uniform = Math.abs(left.raw - right.raw) < UNIFORM_TOLERANCE_ADC + 3 * config.ldrNoise
  const uniformGrey = uniform && Math.max(left.raw, right.raw) < LINE_DIP_FLOOR_ADC
  return !uniformGrey
}
const STOP = Object.freeze({ left: 0, right: 0 })
const EVENT_HISTORY = 200

export class LineFollower {
  constructor() {
    this.mode = 'SIMPLE'
    this.events = [] // recent event history (newest last)
    this.pending = [] // events not yet drained by the owner
    this.reset()
  }

  reset() {
    this.status = S.DISABLED
    this.lostMs = 0 // time the line has been out of view
    this.searchMs = 0
    this.lastSide = 1 // +1 = line last seen on the left, −1 = right (default search: left)
    this.integral = 0
    this.prevError = null
    this.resumeStatus = null
    this.lastOutput = Object.freeze({ ...STOP, error: 0, lineDetected: false })
  }

  /** @param {'SIMPLE'|'PID'} mode */
  start(mode = this.mode) {
    if (!LINE_CONTROLLER_MODES.includes(mode)) throw new Error(`Unknown line controller mode "${mode}"`)
    const keepSide = this.lastSide
    this.reset()
    this.lastSide = keepSide
    this.mode = mode
    this.transition(S.FOLLOWING)
  }

  stop() {
    this.reset()
  }

  /** Validated status change. */
  transition(to) {
    if (!FOLLOWER_TRANSITIONS[this.status].includes(to)) {
      throw new Error(`Invalid line-follower transition ${this.status} → ${to}`)
    }
    this.status = to
  }

  holdAtMarker() {
    this.transition(S.AT_MARKER)
  }

  get holding() {
    return isHold(this.status)
  }

  /**
   * Stops for a safety condition, preserving the line-following context.
   * @param {'OBSTACLE_STOP'|'INITIALIZING'|'SENSOR_FAULT'} safetyState
   */
  holdForSafety(safetyState) {
    const target = HOLD_FOR[safetyState]
    if (!target) throw new Error(`Unknown safety state "${safetyState}"`)
    if (this.status === target) return
    if (!isHold(this.status)) this.resumeStatus = this.status
    this.transition(target)
    this.prevError = null
  }

  /** Returns to FOLLOWING or SEARCHING, whichever was active before the hold. */
  resumeFromSafety() {
    if (!isHold(this.status)) throw new Error(`Invalid line-follower transition ${this.status} → resume`)
    this.transition(this.resumeStatus ?? S.FOLLOWING)
    this.prevError = null
  }

  /** Returns and clears events not yet consumed (LINE_LOST, LINE_REACQUIRED, SEARCH_FAILED). */
  drainEvents() {
    const drained = this.pending
    this.pending = []
    return drained
  }

  emit(name) {
    this.events = [...this.events, name].slice(-EVENT_HISTORY)
    this.pending = [...this.pending, name]
  }

  /**
   * @param {{left:{raw:number,black:boolean}, right:{raw:number,black:boolean}}} reading
   * @param {object} config - simulation config (gains, speeds, timings)
   * @param {number} dt - time since the previous update (s)
   * @returns {{left:number, right:number, error:number, lineDetected:boolean}}
   */
  update(reading, config, dt) {
    const lineDetected = isLineInView(reading, config)
    if (lineDetected) {
      const diff = reading.right.raw - reading.left.raw
      if (Math.abs(diff) > SIDE_DEADBAND_ADC) this.lastSide = Math.sign(diff)
    }
    const output = this.compute(reading, config, dt, lineDetected)
    this.lastOutput = Object.freeze({ ...output, lineDetected })
    return this.lastOutput
  }

  compute(reading, config, dt, lineDetected) {
    if (this.status === S.DISABLED || this.status === S.AT_MARKER || this.status === S.FAILED || isHold(this.status)) {
      return { ...STOP, error: 0 } // safety holds freeze the loss/search timers
    }
    if (this.status === S.SEARCHING) return this.search(config, dt, lineDetected, reading)

    this.lostMs = lineDetected ? 0 : this.lostMs + dt * 1000
    if (this.lostMs >= config.lineLossMs) {
      this.transition(S.SEARCHING)
      this.searchMs = 0
      this.emit('LINE_LOST')
      return this.search(config, 0, false, reading)
    }
    return this.mode === 'PID' ? this.pid(reading, config, dt) : this.simple(reading, config)
  }

  simple(reading, config) {
    const { left, right } = reading
    const error = left.black === right.black ? 0 : left.black ? 1 : -1
    return { ...mixDifferential(config.lineBasePwm, error * config.lineSteerPwm), error }
  }

  pid(reading, config, dt) {
    const error = (reading.right.raw - reading.left.raw) / ADC_SPAN
    this.integral = Math.max(-1, Math.min(1, this.integral + error * dt)) // anti-windup clamp
    const derivative = this.prevError === null || dt <= 0 ? 0 : (error - this.prevError) / dt
    this.prevError = error
    const steer = config.pidKp * error + config.pidKi * this.integral + config.pidKd * derivative
    return { ...mixDifferential(config.lineBasePwm, steer), error }
  }

  search(config, dt, lineDetected, reading) {
    if (lineDetected) {
      this.transition(S.FOLLOWING)
      this.lostMs = 0
      this.integral = 0
      this.prevError = null
      this.emit('LINE_REACQUIRED')
      return this.mode === 'PID' ? this.pid(reading, config, dt) : this.simple(reading, config)
    }
    this.searchMs += dt * 1000
    if (this.searchMs >= config.lineSearchTimeoutMs) {
      this.transition(S.FAILED)
      this.emit('SEARCH_FAILED')
      return { ...STOP, error: 0 }
    }
    const pwm = config.lineSearchPwm
    return { left: -this.lastSide * pwm, right: this.lastSide * pwm, error: this.lastSide }
  }
}
