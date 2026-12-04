/**
 * Centralized control arbitration and safety pipeline — the single authoritative path to
 * the motors. No other module may call MotorDriver.setCommands()/stop() (enforced by a
 * source-scan test).
 *
 * Priority model (lower number wins; no lower layer can override a higher stop):
 *   1 EMERGENCY_STOP     latched; manual reset only          (EmergencyStopController)
 *   2 OBSTACLE_SAFETY    obstacle / sensor-fault stop        (ObstacleSafetyController)
 *   3 CONTROL_SOURCE     exactly one owner: MANUAL | AUTONOMOUS | ARDUINO
 *   4 MOTOR_CONTROLLER   MotorDriver → DC motor model → physics
 *
 *   submit(source, l, r) → owner check (3) → layers in priority order (1, 2) → motors (4)
 *
 * The owner's last requested command is re-evaluated every physics step (enforce()), so a
 * safety stop takes effect immediately even if the source does not submit again. Mode
 * changes stop the motors and discard the previous request before ownership transfers.
 */
export const CONTROL_SOURCES = Object.freeze({ MANUAL: 'MANUAL', AUTONOMOUS: 'AUTONOMOUS', ARDUINO: 'ARDUINO' })
/** Alias kept for readability where "mode" reads better than "source". */
export const CONTROL_MODES = CONTROL_SOURCES

export const SAFETY_PRIORITY = Object.freeze({
  EMERGENCY_STOP: 1,
  OBSTACLE_SAFETY: 2,
  CONTROL_SOURCE: 3,
  MOTOR_CONTROLLER: 4,
})

const VALID = new Set(Object.values(CONTROL_SOURCES))
/**
 * Command watchdog: a held request from these sources is dropped if the source has not
 * re-sent it within the timeout (an external link may die silently). The internal MANUAL
 * and AUTONOMOUS loops resubmit every step / sensor sample.
 */
const WATCHDOG_MS = Object.freeze({ ARDUINO: 300 })
const ZERO = Object.freeze({ left: 0, right: 0 })

export class ControlArbiter {
  /**
   * @param {import('./Motors.js').MotorDriver} motors
   * @param {{logger?: import('../utils/Logger.js').Logger, clock?: () => number}} [options]
   *   clock: simulation time in seconds (used by the command watchdog)
   */
  constructor(motors, { logger = null, clock = () => 0 } = {}) {
    this.motors = motors
    this.logger = logger
    this.clock = clock
    this.requestTime = 0
    this.lastStopReason = null
    this.mode = CONTROL_SOURCES.MANUAL
    this.layers = []
    this.listeners = []
    this.requested = null // last command from the owner {left, right}
    this.applied = ZERO // what the motors were last told
    this.blockedBy = null // name of the highest-priority layer currently blocking
    this.blockReason = null
    this.lastLogged = null // throttles repeated rejection logs
  }

  /**
   * Adds a safety layer: { name, priority, evaluate(source, cmd, ctx) → {reason}|null,
   * canEnterMode?(mode) → boolean, onModeEntered?(mode) }. Layers are kept sorted by priority.
   */
  addSafetyLayer(layer) {
    this.layers = [...this.layers, layer].sort((a, b) => a.priority - b.priority)
  }

  /** @returns {() => void} unsubscribe */
  onModeChange(listener) {
    this.listeners = [...this.listeners, listener]
    return () => {
      this.listeners = this.listeners.filter((l) => l !== listener)
    }
  }

  log(level, message) {
    this.logger?.log(level, 'safety', message)
  }

  /**
   * Transfers motor ownership. Motors are stopped and the previous request discarded first.
   * @returns {boolean} false if a safety layer forbids entering `mode` (e.g. E-stop latched)
   */
  setMode(mode, reason = '') {
    if (!VALID.has(mode)) throw new Error(`Unknown control mode "${mode}"`)
    const veto = this.layers.find((layer) => layer.canEnterMode && !layer.canEnterMode(mode))
    if (veto) {
      this.log('warn', `Mode change to ${mode} rejected: ${veto.name} active`)
      return false
    }
    if (mode === this.mode) return true // no change: does not (re-)arm anything
    this.layers.forEach((layer) => layer.onModeEntered?.(mode))
    const from = this.mode
    this.requested = null
    this.mode = mode
    this.lastLogged = null
    this.apply(false)
    this.listeners.forEach((listener) => listener({ from, to: mode, reason }))
    return true
  }

  /**
   * Requests a motor command from `source`.
   * @returns {boolean} true if `source` owns the motors (the command may still be reduced to
   *   zero by a safety layer — see blockedBy), false if the source is inactive and ignored.
   */
  submit(source, leftPwm, rightPwm) {
    if (!VALID.has(source)) throw new Error(`Unknown control source "${source}"`)
    if (source !== this.mode) {
      this.logOnce(`inactive:${source}`, 'debug', `Command from inactive source ${source} ignored (owner: ${this.mode})`)
      return false
    }
    if (!Number.isFinite(leftPwm) || !Number.isFinite(rightPwm)) {
      throw new Error(`Motor command must be finite numbers (got ${leftPwm}, ${rightPwm})`)
    }
    this.requested = Object.freeze({ left: leftPwm, right: rightPwm })
    this.requestTime = this.clock()
    this.apply(true)
    return true
  }

  /** Ordinary (non-latched) stop: discards the owner's request and commands zero. */
  stop(reason = '') {
    this.requested = null
    this.apply(false)
    this.lastStopReason = reason
  }

  /** Re-evaluates the held request against the current safety state (every physics step). */
  enforce() {
    const timeoutMs = WATCHDOG_MS[this.mode]
    if (this.requested && timeoutMs !== undefined && (this.clock() - this.requestTime) * 1000 > timeoutMs) {
      this.requested = null
      this.log('warn', `${this.mode} command timed out (no update for ${timeoutMs} ms) — motors stopped`)
    }
    this.apply(false)
  }

  apply(explicit) {
    const wanted = this.requested ?? ZERO
    let command = wanted
    let blocker = null
    for (const layer of this.layers) {
      const verdict = layer.evaluate(this.mode, wanted, { explicit })
      if (verdict) {
        blocker = { name: layer.name, reason: verdict.reason }
        command = ZERO
        break
      }
    }
    this.blockedBy = blocker?.name ?? null
    this.blockReason = blocker?.reason ?? null
    if (blocker && explicit) {
      this.logOnce(`blocked:${this.mode}:${blocker.reason}`, 'warn',
        `${this.mode} command rejected: ${blocker.reason}${blocker.name === 'EMERGENCY_STOP' ? '' : ` (${blocker.name})`}`)
    } else if (!blocker && explicit && (wanted.left !== 0 || wanted.right !== 0)) {
      this.lastLogged = null
    }
    this.applied = command
    this.motors.setCommands(command.left, command.right)
  }

  logOnce(key, level, message) {
    if (this.lastLogged === key) return
    this.lastLogged = key
    this.log(level, message)
  }
}
