/**
 * Wires navigation into the simulation: builds the graph from the track, owns the
 * NavigationController and MissionManager, and plugs into LineFollowingSystem as its
 * navigator. Navigation runs only while AUTONOMOUS owns the motors; losing ownership (Space,
 * E-stop, another source) halts it and aborts any mission.
 */
import { buildNavigationGraph } from './NavigationGraph.js'
import { NavigationController } from './NavigationController.js'
import { MissionManager, MISSION_STATUS } from './MissionManager.js'
import { CONTROL_SOURCES } from '../robot/ControlArbiter.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export class NavigationSystem {
  /**
   * @param {{track, robot, arbiter, line, logger, defaultMission?: string[],
   *          createMission?: (deps: {navigation, logger}) => MissionManager,
   *          defaultJob?: () => object|null, guard?: () => string|null}} deps
   *   guard: reason an autonomous start must be refused (e.g. a package in the jaws)
   *   createMission: Phase 5 supplies a DeliveryMissionManager; defaultJob: the package
   *   delivery "Start mission" runs in a scene with packages (null → station tour)
   */
  constructor({
    track, robot, arbiter, line, logger, defaultMission = [], createMission = null, defaultJob = () => null, guard = () => null,
  }) {
    this.line = line
    this.robot = robot
    this.logger = logger
    this.defaultMission = defaultMission
    this.graph = buildNavigationGraph(track)
    this.controller = new NavigationController({ graph: this.graph, track, robot, logger })
    this.mission = createMission
      ? createMission({ navigation: this.controller, logger })
      : new MissionManager({ navigation: this.controller, logger })
    this.defaultJob = defaultJob
    this.guard = guard
    this.lastTarget = null
    line.setNavigator(this)
    arbiter.onModeChange(({ to, reason }) => {
      if (to === CONTROL_SOURCES.AUTONOMOUS) return
      this.mission.abort(reason || `control passed to ${to}`)
      this.controller.halt(reason || `control passed to ${to}`)
    })
  }

  /** Navigator interface: navigating, or handling a package at a station (Phase 5). */
  get active() {
    return this.controller.active || Boolean(this.mission.isDeliveryActive)
  }

  /** Navigator interface used by LineFollowingSystem. */
  onSample(ctx) {
    // While the mission handles a package (pickup / delivery) it drives the station moves
    const task = this.mission.taskCommand?.(ctx.dtMs, ctx.config) ?? null
    const command = task ?? this.controller.onSample(ctx)
    this.mission.update(ctx.dtMs, ctx.config)
    return command
  }

  onSafetyHold(dtMs, config, safetyState, ultrasonic) {
    this.controller.onSafetyHold(dtMs, config, safetyState, ultrasonic)
  }

  /** @returns {boolean} true if a guard refuses autonomous motion (logged) */
  refusedByGuard() {
    const reason = this.guard()
    if (reason) this.logger.warn(CAT.MISSION, `Navigation refused: ${reason}`)
    return Boolean(reason)
  }

  /** A new operator command replaces a running mission: end it cleanly first. */
  endRunningMission(reason) {
    const { status } = this.mission
    if (status === MISSION_STATUS.RUNNING || status === MISSION_STATUS.DWELLING) this.mission.abort(reason)
  }

  /**
   * Operator command: hands the motors to AUTONOMOUS (if allowed) and navigates to a station
   * or node. Starts with every segment available again (a new attempt re-checks old blockages;
   * marks from obstacles met during this navigation still apply).
   */
  navigateTo(targetId) {
    if (!targetId || !this.graph.nodeIndex.has(targetId)) {
      this.logger.warn(CAT.MISSION, `Unknown navigation destination "${targetId}"`)
      return false
    }
    if (this.refusedByGuard()) return false
    if (!this.line.enable()) return false
    this.endRunningMission('replaced by a navigation command')
    this.mission.reset()
    this.lastTarget = targetId
    this.controller.unavailable = new Set()
    this.controller.ignoredEchoIds = new Set() // every echo counts again
    return this.controller.navigateTo(targetId)
  }

  startMission(stations = this.defaultMission) {
    const job = stations === this.defaultMission ? this.defaultJob() : null
    if (job) return this.startDelivery(job)
    if (!Array.isArray(stations) || stations.length < 2) {
      this.logger.warn(CAT.MISSION, 'No mission defined for this scene')
      return false
    }
    if (this.refusedByGuard()) return false
    if (!this.line.enable()) return false
    this.endRunningMission('replaced by a new mission')
    this.lastTarget = null
    this.controller.unavailable = new Set()
    this.controller.ignoredEchoIds = new Set()
    return this.mission.start(stations)
  }

  /**
   * Operator command (Phase 5): package delivery mission. The job is validated before the
   * motors are taken over, so a refused job never sets the robot in motion.
   * @param {{packageId: string, destination?: string, end?: string}} job
   */
  startDelivery(job) {
    if (!this.mission.startDelivery) {
      this.logger.warn(CAT.MISSION, 'This scene has no package handling')
      return false
    }
    const check = this.mission.handling.validateJob(job)
    if (!check.ok) {
      this.mission.reason = check.reason
      this.logger.warn(CAT.MISSION, `Delivery mission refused: ${check.reason}`)
      return false
    }
    if (!this.line.enable()) return false
    this.endRunningMission('replaced by a new mission')
    this.lastTarget = null
    this.controller.unavailable = new Set()
    return this.mission.startDelivery(job)
  }

  /**
   * Re-localises from the current pose and restarts the last navigation goal, or the mission
   * from its current leg.
   */
  restart() {
    this.controller.position = null
    const { stations, legIndex, job } = this.mission
    if (this.lastTarget) return this.navigateTo(this.lastTarget)
    if (job) return this.startDelivery({ packageId: job.packageId, destination: job.destination, end: job.end })
    if (stations.length > 1) return this.startMission(stations.slice(Math.max(0, legIndex - 1)))
    return false
  }

  /**
   * Operator "Reset mission": stops a running mission (no automatic resume), returns the
   * mission to IDLE and releases package reservations. A carried package stays carried.
   */
  resetMission() {
    if (this.controller.active || this.mission.status === MISSION_STATUS.RUNNING) this.stop('mission reset')
    this.endRunningMission('mission reset')
    this.mission.reset()
    this.mission.handling?.releaseReservations()
    this.lastTarget = null
    this.logger.info(CAT.MISSION, 'Mission reset — IDLE')
  }

  stop(reason = 'operator') {
    this.line.disable(reason) // mode change → halt + abort
  }

  get snapshot() {
    return Object.freeze({ ...this.controller.snapshot, mission: this.mission.snapshot })
  }
}
