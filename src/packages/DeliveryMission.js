/**
 * Package delivery missions: the Phase 4 MissionManager extended with package handling.
 *
 *   IDLE → NAVIGATING_TO_PICKUP → PICKUP_IN_PROGRESS → PACKAGE_SECURED
 *        → NAVIGATING_TO_DELIVERY → DELIVERY_IN_PROGRESS → DELIVERY_CONFIRMED
 *        → NAVIGATING_TO_END → COMPLETED
 *   any active state → FAILED (navigation / pickup / delivery failure) or ABORTED (operator,
 *   E-stop, control-source change). Nothing ever restarts on its own.
 *
 * A mission for a package the robot already carries (e.g. after an abort) starts at
 * NAVIGATING_TO_DELIVERY: no second pickup. Station tours (Phase 4 start(stations)) keep
 * working unchanged; the coarse `status` (RUNNING / COMPLETE / FAILED / ABORTED) is kept for
 * both kinds of mission, `state` is the explicit delivery state.
 */
import { MissionManager, MISSION_STATUS } from '../navigation/MissionManager.js'
import { NAV_STATUS } from '../navigation/NavigationController.js'
import { PICKUP_PHASE } from './PickupController.js'
import { DELIVERY_PHASE } from './DeliveryController.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export const MISSION_STATE = Object.freeze({
  IDLE: 'IDLE',
  NAVIGATING_TO_PICKUP: 'NAVIGATING_TO_PICKUP',
  PICKUP_IN_PROGRESS: 'PICKUP_IN_PROGRESS',
  PACKAGE_SECURED: 'PACKAGE_SECURED',
  NAVIGATING_TO_DELIVERY: 'NAVIGATING_TO_DELIVERY',
  DELIVERY_IN_PROGRESS: 'DELIVERY_IN_PROGRESS',
  DELIVERY_CONFIRMED: 'DELIVERY_CONFIRMED',
  NAVIGATING_TO_END: 'NAVIGATING_TO_END',
  COMPLETED: 'COMPLETED',
  FAILED: 'FAILED',
  ABORTED: 'ABORTED',
})
const S = MISSION_STATE
const ENDS = [S.FAILED, S.ABORTED]

/** Valid transitions. Terminal states only lead back to IDLE (reset / new mission). */
export const MISSION_TRANSITIONS = Object.freeze({
  [S.IDLE]: Object.freeze([S.NAVIGATING_TO_PICKUP, S.PICKUP_IN_PROGRESS, S.NAVIGATING_TO_DELIVERY]),
  [S.NAVIGATING_TO_PICKUP]: Object.freeze([S.PICKUP_IN_PROGRESS, ...ENDS]),
  [S.PICKUP_IN_PROGRESS]: Object.freeze([S.PACKAGE_SECURED, ...ENDS]),
  [S.PACKAGE_SECURED]: Object.freeze([S.NAVIGATING_TO_DELIVERY, ...ENDS]),
  [S.NAVIGATING_TO_DELIVERY]: Object.freeze([S.DELIVERY_IN_PROGRESS, ...ENDS]),
  [S.DELIVERY_IN_PROGRESS]: Object.freeze([S.DELIVERY_CONFIRMED, ...ENDS]),
  [S.DELIVERY_CONFIRMED]: Object.freeze([S.NAVIGATING_TO_END, S.COMPLETED, ...ENDS]),
  [S.NAVIGATING_TO_END]: Object.freeze([S.COMPLETED, ...ENDS]),
  [S.COMPLETED]: Object.freeze([S.IDLE]),
  [S.FAILED]: Object.freeze([S.IDLE]),
  [S.ABORTED]: Object.freeze([S.IDLE]),
})

/** Mission progress steps shown on the dashboard (START → … → END). */
export const PROGRESS_STEPS = Object.freeze(['START', 'PICKUP', 'GRAB', 'TRANSPORT', 'DELIVERY', 'RELEASE', 'END'])
const PROGRESS_INDEX = Object.freeze({
  [S.IDLE]: 0, [S.NAVIGATING_TO_PICKUP]: 1, [S.PICKUP_IN_PROGRESS]: 2, [S.PACKAGE_SECURED]: 3,
  [S.NAVIGATING_TO_DELIVERY]: 3, [S.DELIVERY_IN_PROGRESS]: 4, [S.DELIVERY_CONFIRMED]: 5, [S.NAVIGATING_TO_END]: 6,
  [S.COMPLETED]: 7,
})
const ACTIVE = new Set([
  S.NAVIGATING_TO_PICKUP, S.PICKUP_IN_PROGRESS, S.PACKAGE_SECURED, S.NAVIGATING_TO_DELIVERY,
  S.DELIVERY_IN_PROGRESS, S.DELIVERY_CONFIRMED, S.NAVIGATING_TO_END,
])
const HANDOFF_MS = 500 // pause on PACKAGE_SECURED / DELIVERY_CONFIRMED (visible on the dashboard)
const STOP = Object.freeze({ left: 0, right: 0, error: 0, lineDetected: false })
const HISTORY = 30

export class DeliveryMissionManager extends MissionManager {
  /**
   * @param {{navigation, logger, handling: import('./PackageSystem.js').PackageSystem}} deps
   */
  constructor({ navigation, logger, handling }) {
    super({ navigation, logger })
    this.handling = handling
  }

  clearIgnoredEchoes() {
    if (this.navigation?.ignoredEchoIds) this.navigation.ignoredEchoIds = new Set()
  }

  reset() {
    super.reset()
    this.clearIgnoredEchoes()
    this.state = S.IDLE
    this.job = null
    this.handoffMs = 0
    this.history = []
    this.progress = 0
  }

  get isDeliveryActive() {
    return ACTIVE.has(this.state)
  }

  setState(to, note = null) {
    if (!MISSION_TRANSITIONS[this.state].includes(to)) {
      throw new Error(`Mission: invalid transition ${this.state} → ${to}`)
    }
    this.history = [...this.history, Object.freeze({ time: this.logger.clock(), from: this.state, to, note })].slice(-HISTORY)
    // The collected package is ignored by the stand-off only on the way to collect it
    if (this.state === S.NAVIGATING_TO_PICKUP) this.clearIgnoredEchoes()
    this.state = to
    if (PROGRESS_INDEX[to] !== undefined) this.progress = PROGRESS_INDEX[to]
    this.logger.info(CAT.MISSION, `Mission state: ${to}${note ? ` (${note})` : ''}`)
  }

  /**
   * Starts a delivery mission for `job.packageId` (validated by the package system).
   * @param {{packageId: string, destination?: string, end?: string}} job
   * @returns {boolean} false if refused (this.reason says why) or the first leg failed
   */
  startDelivery(job) {
    const check = this.handling.validateJob(job)
    if (!check.ok) {
      if (this.isDeliveryActive || this.status === MISSION_STATUS.RUNNING) return false
      this.reason = check.reason
      this.logger.warn(CAT.MISSION, `Delivery mission refused: ${check.reason}`)
      return false
    }
    const here = this.navigation.localise?.()?.nodeId ?? 'here'
    super.reset()
    this.state = S.IDLE
    this.history = []
    this.job = Object.freeze({ ...check.job })
    this.handling.applyJob?.(this.job)
    const { pickup, destination, end, packageId } = this.job
    const legs = check.carrying ? [destination] : [pickup, destination]
    this.stations = [here, ...legs, ...(end && end !== destination ? [end] : [])]
    this.legIndex = 1
    this.status = MISSION_STATUS.RUNNING
    this.logger.info(CAT.MISSION, `Delivery mission ${packageId}: ${this.stations.join(' → ')}${check.carrying ? ' (already carrying it)' : ''}`)
    if (check.resumePickup) return this.resumePickup()
    this.setState(check.carrying ? S.NAVIGATING_TO_DELIVERY : S.NAVIGATING_TO_PICKUP)
    return this.startLeg()
  }

  /** The robot already stands at the package: pick it up here instead of navigating onto it. */
  resumePickup() {
    const { packageId, pickup } = this.job
    this.navigation.anchorAt?.(pickup)
    this.setState(S.PICKUP_IN_PROGRESS, 'resumed at the package')
    if (!this.handling.pickup.start(packageId, pickup, this.handling.robot.config)) {
      this.fail(this.handling.pickup.reason)
      return false
    }
    return true
  }

  startLeg() {
    this.handling.prepareLeg(this.navigation, { target: this.target, collect: this.state === S.NAVIGATING_TO_PICKUP ? this.job.packageId : null })
    return super.startLeg()
  }

  /** Motion request while the robot handles a package (null: navigation drives). */
  taskCommand(dtMs, config) {
    if (!this.job) return null
    if (this.state === S.PICKUP_IN_PROGRESS) return { ...this.handling.pickup.update(dtMs, config), error: 0, lineDetected: false }
    if (this.state === S.DELIVERY_IN_PROGRESS) return { ...this.handling.delivery.update(dtMs, config), error: 0, lineDetected: false }
    if (this.state === S.PACKAGE_SECURED || this.state === S.DELIVERY_CONFIRMED) return STOP
    return null
  }

  update(dtMs, config) {
    if (!this.job) {
      super.update(dtMs, config)
      return
    }
    switch (this.state) {
      case S.NAVIGATING_TO_PICKUP:
      case S.NAVIGATING_TO_DELIVERY:
      case S.NAVIGATING_TO_END: return this.updateLeg(config)
      case S.PICKUP_IN_PROGRESS: return this.updatePickup()
      case S.DELIVERY_IN_PROGRESS: return this.updateDelivery()
      case S.PACKAGE_SECURED:
      case S.DELIVERY_CONFIRMED: return this.updateHandoff(dtMs)
      default: return undefined
    }
  }

  updateLeg(config) {
    const nav = this.navigation.status
    if (nav === NAV_STATUS.FAILED || nav === NAV_STATUS.UNREACHABLE) return this.fail(`${this.target}: ${this.navigation.reason}`)
    if (nav !== NAV_STATUS.ARRIVED) return undefined
    this.logger.info(CAT.MISSION, `Mission: reached ${this.target} (${this.legIndex}/${this.stations.length - 1})`)
    if (this.state === S.NAVIGATING_TO_END) return this.complete()
    if (this.state === S.NAVIGATING_TO_PICKUP) {
      this.setState(S.PICKUP_IN_PROGRESS)
      if (!this.handling.pickup.start(this.job.packageId, this.target, config)) this.fail(this.handling.pickup.reason)
      return undefined
    }
    this.setState(S.DELIVERY_IN_PROGRESS)
    if (!this.handling.delivery.start(this.job.packageId, this.target)) this.fail(this.handling.delivery.reason)
    return undefined
  }

  updatePickup() {
    const { phase, reason } = this.handling.pickup
    if (phase === PICKUP_PHASE.SECURED) {
      this.setState(S.PACKAGE_SECURED, this.job.packageId)
      this.handoffMs = HANDOFF_MS
    } else if (phase === PICKUP_PHASE.FAILED) {
      this.fail(reason)
    }
  }

  updateDelivery() {
    const { phase, reason } = this.handling.delivery
    if (phase === DELIVERY_PHASE.DONE) {
      this.setState(S.DELIVERY_CONFIRMED, this.job.packageId)
      this.handoffMs = HANDOFF_MS
    } else if (phase === DELIVERY_PHASE.FAILED) {
      this.fail(reason)
    }
  }

  updateHandoff(dtMs) {
    this.handoffMs -= dtMs
    if (this.handoffMs > 0) return
    this.legIndex += 1
    if (this.state === S.DELIVERY_CONFIRMED && !this.target) {
      this.complete()
      return
    }
    this.setState(this.state === S.PACKAGE_SECURED ? S.NAVIGATING_TO_DELIVERY : S.NAVIGATING_TO_END)
    this.startLeg()
  }

  complete() {
    this.setState(S.COMPLETED)
    this.finish(MISSION_STATUS.COMPLETE, null)
  }

  /** Leg could not start (base class) or a leg / handling step failed. */
  finish(status, reason) {
    if (this.job && status === MISSION_STATUS.FAILED && this.isDeliveryActive) {
      this.setState(S.FAILED, reason)
    }
    super.finish(status, reason)
  }

  fail(reason) {
    this.finish(MISSION_STATUS.FAILED, reason)
  }

  /** Operator stop, E-stop or loss of motor ownership: stop handling where it is. */
  abort(reason) {
    if (this.job && this.isDeliveryActive) {
      this.handling.abortHandling(reason)
      this.setState(S.ABORTED, reason)
    }
    super.abort(reason)
  }

  get snapshot() {
    return Object.freeze({
      ...super.snapshot,
      state: this.state,
      job: this.job,
      progress: this.progress,
      progressSteps: PROGRESS_STEPS,
      history: this.history,
    })
  }
}
