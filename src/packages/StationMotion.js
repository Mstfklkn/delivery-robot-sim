/**
 * Slow, precise station moves for package handling, closed-loop on wheel odometry:
 *
 *   STRAIGHT  drive a signed distance (forward / reverse)
 *   PIVOT     turn on the spot by a signed angle
 *
 * A proportional law with a minimum duty (so the robot does not creep forever) and a
 * maximum of pickupApproachPwm. A move is done once the error is inside the tolerance and
 * the wheels have stopped. Output is a wheel-PWM request: the caller submits it through the
 * ControlArbiter, so the Emergency Stop and obstacle safety layers always apply.
 */
const STRAIGHT = Object.freeze({ gain: 3000, minPwm: 45, tolerance: 0.003 }) // PWM per m, m
const PIVOT = Object.freeze({ gain: 450, minPwm: 40, maxPwm: 80, tolerance: 0.007 }) // PWM per rad, rad
const ZERO = Object.freeze({ left: 0, right: 0 })

function clampDuty(value, min, max) {
  const magnitude = Math.min(max, Math.max(min, Math.abs(value)))
  return Math.sign(value) * magnitude
}

export class StationMotion {
  constructor() {
    this.active = null
  }

  /** @param {import('../navigation/Odometry.js').Odometry} odometry */
  straight(odometry, distance) {
    this.active = { type: 'STRAIGHT', target: odometry.distance + distance }
  }

  pivot(odometry, angle) {
    this.active = { type: 'PIVOT', target: odometry.heading + angle }
  }

  stop() {
    this.active = null
  }

  /**
   * @param {{isMoving: boolean}} robot
   * @returns {{command: {left:number,right:number}, done: boolean, error: number}}
   */
  update(odometry, robot, config) {
    const m = this.active
    if (!m) return { command: ZERO, done: true, error: 0 }
    if (m.type === 'STRAIGHT') {
      const error = m.target - odometry.distance
      if (Math.abs(error) <= STRAIGHT.tolerance) return { command: ZERO, done: !robot.isMoving, error }
      const pwm = clampDuty(error * STRAIGHT.gain, STRAIGHT.minPwm, config.pickupApproachPwm)
      return { command: { left: pwm, right: pwm }, done: false, error }
    }
    const error = m.target - odometry.heading
    if (Math.abs(error) <= PIVOT.tolerance) return { command: ZERO, done: !robot.isMoving, error }
    const pwm = clampDuty(error * PIVOT.gain, PIVOT.minPwm, Math.min(PIVOT.maxPwm, config.pickupApproachPwm))
    return { command: { left: -pwm, right: pwm }, done: false, error }
  }
}
