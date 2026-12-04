/**
 * Global Emergency Stop (priority 1 — overrides every control source and every other
 * safety layer).
 *
 * - activate(): latches immediately; every non-zero motor command from any source is
 *   blocked (the arbiter applies zero output).
 * - The latch survives mode changes; while latched only MANUAL may be entered.
 * - reset({ confirmed: true }) is the only way out. It restarts nothing: every source is
 *   disarmed and must first submit a neutral (zero) command — or be deliberately selected
 *   again by the operator — before a new drive command is accepted.
 * - Activation, reset and the first rejected command per source are reported to listeners.
 *
 * Distinct from the ordinary Space stop (which only zeroes the current command and is not
 * latched) and from the obstacle stop (which releases automatically when the path clears).
 */
export class EmergencyStopController {
  constructor() {
    this.name = 'EMERGENCY_STOP'
    this.priority = 1
    this.latched = false
    this.reason = null
    this.rejectedCount = 0
    this.rejectedSources = new Set()
    this.armedSources = null // null = every source armed (no reset has happened yet)
    this.listeners = []
  }

  /** @param {(event: {type: string, reason?: string, source?: string}) => void} listener */
  onChange(listener) {
    this.listeners = [...this.listeners, listener]
  }

  emit(event) {
    this.listeners.forEach((listener) => listener(event))
  }

  /** Latches the E-stop. @returns {boolean} false if it was already latched */
  activate(reason = 'unspecified') {
    if (this.latched) return false
    this.latched = true
    this.reason = reason
    this.rejectedCount = 0
    this.rejectedSources = new Set()
    this.emit({ type: 'ACTIVATED', reason })
    return true
  }

  /**
   * Releases the latch. Requires an explicit confirmation flag so that no code path can
   * reset it accidentally. @returns {boolean} true if the latch was released
   */
  reset({ confirmed = false } = {}) {
    if (!this.latched || confirmed !== true) return false
    this.latched = false
    this.armedSources = new Set() // nobody may drive until they re-arm
    this.emit({ type: 'RESET', reason: this.reason })
    this.reason = null
    return true
  }

  isArmed(source) {
    return this.armedSources === null || this.armedSources.has(source)
  }

  arm(source) {
    if (this.armedSources !== null) this.armedSources = new Set([...this.armedSources, source])
  }

  /** The operator deliberately selected a source: that selection arms it. */
  onModeEntered(mode) {
    if (!this.latched) this.arm(mode)
  }

  canEnterMode(mode) {
    return !this.latched || mode === 'MANUAL'
  }

  /**
   * Safety-layer interface used by the ControlArbiter.
   * @param {{explicit?: boolean}} [context] - true when the source itself just submitted
   */
  evaluate(source, command, { explicit = false } = {}) {
    const zero = command.left === 0 && command.right === 0
    if (this.latched) {
      if (zero) return null
      if (explicit) {
        this.rejectedCount += 1
        if (!this.rejectedSources.has(source)) {
          this.rejectedSources = new Set([...this.rejectedSources, source])
          this.emit({ type: 'REJECTED', source })
        }
      }
      return { reason: 'EMERGENCY_STOP' }
    }
    if (this.isArmed(source)) return null
    if (zero) {
      if (explicit) this.arm(source) // a neutral command from the source re-arms it
      return null
    }
    return { reason: 'REARM_REQUIRED' }
  }
}
