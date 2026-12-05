/**
 * Tracks an active recovery (turning back after a blocked route or a broken line, or
 * leaving a dead end) and enforces the recovery timeout. A recovery ends when the robot
 * reaches a known node again; if that takes longer than navRecoveryTimeoutMs it fails.
 */
export class RecoveryController {
  constructor() {
    this.reset()
  }

  reset() {
    this.active = false
    this.reason = null
    this.elapsedMs = 0
    this.attempts = 0
  }

  start(reason) {
    this.active = true
    this.reason = reason
    this.elapsedMs = 0
    this.attempts += 1
  }

  /** @returns {boolean} true if the recovery has timed out */
  tick(dtMs, config) {
    if (!this.active) return false
    this.elapsedMs += dtMs
    return this.elapsedMs >= config.navRecoveryTimeoutMs
  }

  finish() {
    this.active = false
    this.reason = null
    this.elapsedMs = 0
  }

  get snapshot() {
    return Object.freeze({ active: this.active, reason: this.reason, elapsedMs: this.elapsedMs, attempts: this.attempts })
  }
}
