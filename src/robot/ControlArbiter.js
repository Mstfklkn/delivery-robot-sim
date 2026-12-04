/**
 * Basic control-mode arbitration (Phase 2).
 *
 * Exactly one source owns the motors at a time. Commands from any other source are
 * rejected, so manual and autonomous control can never issue conflicting PWM in the same
 * step. Every mode change stops both motors first.
 *
 * This is NOT the final safety architecture: obstacle interlocks and a latched emergency
 * stop that every source must respect are added by the Phase 3 safety supervisor.
 */
export const CONTROL_MODES = Object.freeze({ MANUAL: 'MANUAL', AUTO: 'AUTO' })

const VALID = new Set(Object.values(CONTROL_MODES))

export class ControlArbiter {
  /** @param {import('./Motors.js').MotorDriver} motors */
  constructor(motors) {
    this.motors = motors
    this.mode = CONTROL_MODES.MANUAL
    this.listeners = []
  }

  /** @returns {() => void} unsubscribe */
  onModeChange(listener) {
    this.listeners = [...this.listeners, listener]
    return () => {
      this.listeners = this.listeners.filter((l) => l !== listener)
    }
  }

  setMode(mode, reason = '') {
    if (!VALID.has(mode)) throw new Error(`Unknown control mode "${mode}"`)
    if (mode === this.mode) return
    const from = this.mode
    this.motors.stop()
    this.mode = mode
    this.listeners.forEach((listener) => listener({ from, to: mode, reason }))
  }

  /**
   * Operator stop: zeroes both motors regardless of which source owns them (ownership is
   * unchanged). Phase 3 extends this into a latched emergency stop.
   */
  stop(reason = '') {
    this.motors.stop()
    this.lastStopReason = reason
  }

  /**
   * Applies a motor command if `source` currently owns the motors.
   * @returns {boolean} true if applied, false if rejected
   */
  submit(source, leftPwm, rightPwm) {
    if (!VALID.has(source)) throw new Error(`Unknown control source "${source}"`)
    if (source !== this.mode) return false
    this.motors.setCommands(leftPwm, rightPwm)
    return true
  }
}
