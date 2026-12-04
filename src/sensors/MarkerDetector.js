/**
 * Delivery-marker recognition: both LDRs must read black continuously for the dwell time
 * (default 600 ms). The event fires once per marker; the detector re-arms only after the
 * both-black condition has been false for REARM_MS, so a noisy flicker while standing on
 * the marker cannot trigger it again. Short both-black blips (intersections) never reach
 * the dwell time.
 */
export const REARM_MS = 200

export class MarkerDetector {
  constructor() {
    this.reset()
  }

  reset() {
    this.progressMs = 0 // time the current both-black run has lasted (until detection)
    this.clearMs = 0 // time the condition has been false since the last detection
    this.detected = false // latched after an event until re-armed
  }

  get candidate() {
    return this.progressMs > 0 && !this.detected
  }

  /**
   * @param {boolean} bothBlack - both sensors currently read black
   * @param {number} dtMs - time since the previous update (ms)
   * @param {number} dwellMs - required continuous both-black time
   * @returns {{event: boolean}}
   */
  update(bothBlack, dtMs, dwellMs) {
    if (this.detected) {
      this.clearMs = bothBlack ? 0 : this.clearMs + dtMs
      if (this.clearMs >= REARM_MS) this.reset()
      return { event: false }
    }
    if (!bothBlack) {
      this.progressMs = 0
      return { event: false }
    }
    this.progressMs += dtMs
    if (this.progressMs + 1e-9 >= dwellMs) {
      this.detected = true
      this.clearMs = 0
      return { event: true }
    }
    return { event: false }
  }
}
