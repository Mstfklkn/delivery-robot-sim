/**
 * Robot control policies. Phase 1 provides manual (teleoperation) control; the
 * line-following controller is added in Phase 2.
 *
 * Controllers never move the robot directly — they only produce left/right PWM commands
 * that are fed to the MotorDriver, so all motion goes through the differential-drive model.
 */
import { PWM_MAX } from './Motors.js'

const clampPwm = (pwm) => Math.max(-PWM_MAX, Math.min(PWM_MAX, pwm))

const FORWARD_KEYS = ['KeyW', 'ArrowUp']
const REVERSE_KEYS = ['KeyS', 'ArrowDown']
const LEFT_KEYS = ['KeyA', 'ArrowLeft']
const RIGHT_KEYS = ['KeyD', 'ArrowRight']

const anyPressed = (pressed, keys) => keys.some((key) => pressed.has(key))

/**
 * Converts the set of currently held keyboard codes into manual drive axes.
 * @param {Set<string>} pressed - KeyboardEvent.code values
 * @returns {{forward:-1|0|1, turn:-1|0|1}} turn +1 = left (counter-clockwise)
 */
export function keysToManualInput(pressed) {
  const forward = Number(anyPressed(pressed, FORWARD_KEYS)) - Number(anyPressed(pressed, REVERSE_KEYS))
  const turn = Number(anyPressed(pressed, LEFT_KEYS)) - Number(anyPressed(pressed, RIGHT_KEYS))
  return { forward, turn }
}

/**
 * Maps manual drive axes to motor PWM commands.
 *  - forward only: both wheels at drivePwm
 *  - turn only:    pivot in place (wheels counter-rotate at pivotPwm)
 *  - both:         arc; turn=+1 always yields counter-clockwise rotation (right wheel faster)
 * @param {{forward:number, turn:number}} input
 * @param {{drivePwm:number, turnPwm:number, pivotPwm:number}} settings
 * @returns {{left:number, right:number}}
 */
export function computeManualCommand({ forward, turn }, { drivePwm, turnPwm, pivotPwm }) {
  if (forward === 0 && turn === 0) return { left: 0, right: 0 }
  if (forward === 0) {
    return { left: clampPwm(-turn * pivotPwm), right: clampPwm(turn * pivotPwm) }
  }
  return mixDifferential(forward * drivePwm, turn * turnPwm)
}

/**
 * Differential mix: left = base - steer, right = base + steer (steer > 0 turns left/CCW).
 * If a wheel would exceed the PWM range, both are shifted toward zero so the steering
 * differential (and therefore the turn rate) is preserved. Shared by all controllers.
 */
export function mixDifferential(base, steer) {
  const left = base - steer
  const right = base + steer
  const excess = Math.max(0, Math.max(Math.abs(left), Math.abs(right)) - PWM_MAX)
  const shift = Math.sign(base) * excess
  return { left: clampPwm(left - shift), right: clampPwm(right - shift) }
}

/** Extracts manual-control settings from the simulation config. */
export function manualSettingsFromConfig(config) {
  return {
    drivePwm: config.manualDrivePwm,
    turnPwm: config.manualTurnPwm,
    pivotPwm: config.manualPivotPwm,
  }
}
