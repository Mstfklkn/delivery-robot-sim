/**
 * Recognises junction patterns in the two LDR readings (no map knowledge).
 *
 *   BOTH      both sensors black for ≥ 30 ms       — a crossing bar under the robot
 *   LEFT      only the left sensor black ≥ 45 ms   — a branch (or a correction) on the left
 *   RIGHT     only the right sensor black ≥ 45 ms
 *   LINE_END  the line out of view for ≥ 120 ms    — the tape ended
 *
 * Each pattern fires once per continuous occurrence. One-sided pulses are ambiguous on
 * their own (normal steering corrections look the same); the NavigationController only
 * accepts them inside a narrow odometry window around a node where the map predicts them.
 */
import { isLineInView } from '../robot/LineFollower.js'

export const JUNCTION_TIMING = Object.freeze({ bothMs: 30, sideMs: 45, lineEndMs: 120 })

export class IntersectionDetector {
  constructor() {
    this.reset()
  }

  reset() {
    this.runs = { BOTH: 0, LEFT: 0, RIGHT: 0, LINE_END: 0 }
    this.fired = { BOTH: false, LEFT: false, RIGHT: false, LINE_END: false }
  }

  /**
   * @param {{left:{black:boolean,raw:number}, right:{black:boolean,raw:number}}} reading
   * @param {number} dtMs
   * @param {object} config - for the line-presence level
   * @returns {string[]} patterns that fired on this sample
   */
  update(reading, dtMs, config) {
    const { left, right } = reading
    const active = {
      BOTH: left.black && right.black,
      LEFT: left.black && !right.black,
      RIGHT: right.black && !left.black,
      LINE_END: !isLineInView(reading, config),
    }
    const limit = { BOTH: JUNCTION_TIMING.bothMs, LEFT: JUNCTION_TIMING.sideMs, RIGHT: JUNCTION_TIMING.sideMs, LINE_END: JUNCTION_TIMING.lineEndMs }
    const events = []
    for (const key of Object.keys(active)) {
      if (!active[key]) {
        this.runs = { ...this.runs, [key]: 0 }
        this.fired = { ...this.fired, [key]: false }
        continue
      }
      this.runs = { ...this.runs, [key]: this.runs[key] + dtMs }
      if (!this.fired[key] && this.runs[key] + 1e-9 >= limit[key]) {
        this.fired = { ...this.fired, [key]: true }
        events.push(key)
      }
    }
    return events
  }
}
