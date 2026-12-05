/**
 * Low-level junction maneuvers, expressed as wheel-PWM requests (submitted by the caller
 * through the ControlArbiter, so every safety layer still applies):
 *
 *   APPROACH  drive straight a given signed distance (by odometry) — puts the axle on the
 *             node after the sensors (12.5 cm ahead) detected it, or backs up onto a node the
 *             robot has just passed
 *   ARC_TURN  LEFT / RIGHT on an arc of radius ldrForwardOffset started with the sensors on
 *             the node: the arc ends with the axle on the new branch (used when an obstacle
 *             beyond the junction makes driving onto the node unsafe)
 *   TURN      pivot on the spot (LEFT / RIGHT / U_TURN) until the LDRs acquire the new line:
 *             after a minimum rotation the leading sensor must cross the tape and the line
 *             must settle between the sensors. Fails if no line appears by a maximum angle.
 */
import { isLineInView } from '../robot/LineFollower.js'

const DEG = Math.PI / 180
const TURN_LIMITS = Object.freeze({
  LEFT: { dir: 1, min: 55 * DEG, max: 160 * DEG },
  RIGHT: { dir: -1, min: 55 * DEG, max: 160 * DEG },
  U_TURN: { dir: 1, min: 145 * DEG, max: 250 * DEG },
})

export class ManeuverExecutor {
  constructor() {
    this.active = null
  }

  startApproach(odometry, distance) {
    this.active = { type: 'APPROACH', target: odometry.distance + distance, dir: Math.sign(distance) }
  }

  startTurn(odometry, direction) {
    const limits = TURN_LIMITS[direction]
    if (!limits) throw new Error(`Unknown turn "${direction}"`)
    this.active = { type: 'TURN', direction, ...limits, start: odometry.heading, sawLine: false }
  }

  /** Arc turn of the given radius (inner wheel slower): same line-acquisition rule as TURN. */
  startArcTurn(odometry, direction, radius) {
    if (direction !== 'LEFT' && direction !== 'RIGHT') throw new Error(`Arc turns are LEFT or RIGHT (got "${direction}")`)
    this.startTurn(odometry, direction)
    this.active = { ...this.active, arcRadius: radius }
  }

  /**
   * @returns {{command: {left:number,right:number}, done?: boolean, failed?: string}}
   */
  update(reading, odometry, config) {
    const m = this.active
    if (!m) return { command: { left: 0, right: 0 }, done: true }
    if (m.type === 'APPROACH') {
      if (m.dir === 0 || m.dir * (m.target - odometry.distance) <= 0) return this.finish()
      const pwm = m.dir * config.lineBasePwm
      return { command: { left: pwm, right: pwm } }
    }
    const rotated = Math.abs(odometry.heading - m.start)
    if (rotated >= m.max) {
      this.active = null
      return { command: { left: 0, right: 0 }, failed: `${m.direction}: no line found within ${Math.round(m.max / DEG)}°` }
    }
    if (rotated >= m.min) {
      const leading = m.dir > 0 ? reading.left : reading.right // the sensor sweeping toward the new line
      if (leading.black) m.sawLine = true
      else if (m.sawLine && isLineInView(reading, config)) return this.finish()
    }
    const p = config.navTurnPwm
    if (m.arcRadius !== undefined) {
      // Outer wheel at p, inner at p·(R − b/2)/(R + b/2) → turn centre R from the axle midpoint
      const half = config.wheelBase / 2
      const inner = (p * (m.arcRadius - half)) / (m.arcRadius + half)
      return { command: m.dir > 0 ? { left: inner, right: p } : { left: p, right: inner } }
    }
    return { command: { left: -m.dir * p, right: m.dir * p } }
  }

  finish() {
    this.active = null
    return { command: { left: 0, right: 0 }, done: true }
  }
}
