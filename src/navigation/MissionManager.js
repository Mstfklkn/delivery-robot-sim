/**
 * Missions: an ordered list of named stations, e.g. START → PICKUP → DELIVERY → END.
 * Each leg is a navigation to the next station; at intermediate stations the robot dwells
 * for navStationDwellMs (package handling itself is Phase 5). Any navigation failure or an
 * operator/E-stop interruption ends the mission.
 */
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'
import { NAV_STATUS } from './NavigationController.js'

export const MISSION_STATUS = Object.freeze({
  IDLE: 'IDLE', RUNNING: 'RUNNING', DWELLING: 'DWELLING', COMPLETE: 'COMPLETE', FAILED: 'FAILED', ABORTED: 'ABORTED',
})
const M = MISSION_STATUS

export class MissionManager {
  /** @param {{navigation: import('./NavigationController.js').NavigationController, logger}} deps */
  constructor({ navigation, logger }) {
    this.navigation = navigation
    this.logger = logger
    this.reset()
  }

  reset() {
    this.status = M.IDLE
    this.stations = []
    this.legIndex = 0
    this.dwellLeftMs = 0
    this.reason = null
  }

  get target() {
    return this.stations[this.legIndex] ?? null
  }

  /**
   * @param {string[]} stations - visit order; the robot is expected at stations[0]
   * @returns {boolean} false if the first leg could not be planned
   */
  start(stations) {
    if (!Array.isArray(stations) || stations.length < 2) throw new Error('A mission needs at least two stations')
    this.reset()
    this.stations = [...stations]
    this.legIndex = 1
    this.status = M.RUNNING
    this.logger.info(CAT.MISSION, `Mission started: ${stations.join(' → ')}`)
    return this.startLeg()
  }

  startLeg() {
    const ok = this.navigation.navigateTo(this.target)
    if (!ok) this.finish(M.FAILED, `cannot navigate to ${this.target}: ${this.navigation.reason}`)
    return ok
  }

  /** Called on every sensor sample while navigation is active. */
  update(dtMs, config) {
    if (this.status === M.RUNNING) {
      const nav = this.navigation.status
      if (nav === NAV_STATUS.FAILED || nav === NAV_STATUS.UNREACHABLE) {
        this.finish(M.FAILED, `${this.target}: ${this.navigation.reason}`)
      } else if (nav === NAV_STATUS.ARRIVED) {
        this.logger.info(CAT.MISSION, `Mission: reached ${this.target} (${this.legIndex}/${this.stations.length - 1})`)
        if (this.legIndex === this.stations.length - 1) {
          this.finish(M.COMPLETE, null)
        } else {
          this.status = M.DWELLING
          this.dwellLeftMs = config.navStationDwellMs
        }
      }
    } else if (this.status === M.DWELLING) {
      this.dwellLeftMs -= dtMs
      if (this.dwellLeftMs <= 0) {
        this.legIndex += 1
        this.status = M.RUNNING
        this.startLeg()
      }
    }
  }

  finish(status, reason) {
    this.status = status
    this.reason = reason
    const message = status === M.COMPLETE ? `Mission complete: ${this.stations.join(' → ')}` : `Mission ${status.toLowerCase()}: ${reason}`
    this.logger.log(status === M.COMPLETE ? 'info' : 'error', CAT.MISSION, message)
  }

  abort(reason) {
    if (this.status === M.RUNNING || this.status === M.DWELLING) this.finish(M.ABORTED, reason)
  }

  get snapshot() {
    return Object.freeze({
      status: this.status, stations: [...this.stations], legIndex: this.legIndex, target: this.target,
      dwellLeftMs: Math.max(0, this.dwellLeftMs), reason: this.reason,
    })
  }
}
