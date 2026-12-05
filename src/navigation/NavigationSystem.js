/**
 * Wires navigation into the simulation: builds the graph from the track, owns the
 * NavigationController and MissionManager, and plugs into LineFollowingSystem as its
 * navigator. Navigation runs only while AUTONOMOUS owns the motors; losing ownership (Space,
 * E-stop, another source) halts it and aborts any mission.
 */
import { buildNavigationGraph } from './NavigationGraph.js'
import { NavigationController } from './NavigationController.js'
import { MissionManager } from './MissionManager.js'
import { CONTROL_SOURCES } from '../robot/ControlArbiter.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export class NavigationSystem {
  /**
   * @param {{track, robot, arbiter, line, logger, defaultMission?: string[]}} deps
   */
  constructor({ track, robot, arbiter, line, logger, defaultMission = [] }) {
    this.line = line
    this.robot = robot
    this.logger = logger
    this.defaultMission = defaultMission
    this.graph = buildNavigationGraph(track)
    this.controller = new NavigationController({ graph: this.graph, track, robot, logger })
    this.mission = new MissionManager({ navigation: this.controller, logger })
    this.lastTarget = null
    line.setNavigator(this)
    arbiter.onModeChange(({ to, reason }) => {
      if (to === CONTROL_SOURCES.AUTONOMOUS) return
      this.mission.abort(reason || `control passed to ${to}`)
      this.controller.halt(reason || `control passed to ${to}`)
    })
  }

  get active() {
    return this.controller.active
  }

  /** Navigator interface used by LineFollowingSystem. */
  onSample(ctx) {
    const command = this.controller.onSample(ctx)
    this.mission.update(ctx.dtMs, ctx.config)
    return command
  }

  onSafetyHold(dtMs, config, safetyState, ultrasonic) {
    this.controller.onSafetyHold(dtMs, config, safetyState, ultrasonic)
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
    if (!this.line.enable()) return false
    this.mission.reset()
    this.lastTarget = targetId
    this.controller.unavailable = new Set()
    return this.controller.navigateTo(targetId)
  }

  startMission(stations = this.defaultMission) {
    if (!Array.isArray(stations) || stations.length < 2) {
      this.logger.warn(CAT.MISSION, 'No mission defined for this scene')
      return false
    }
    if (!this.line.enable()) return false
    this.lastTarget = null
    this.controller.unavailable = new Set()
    return this.mission.start(stations)
  }

  /**
   * Re-localises from the current pose and restarts the last navigation goal, or the mission
   * from its current leg.
   */
  restart() {
    this.controller.position = null
    const { stations, legIndex } = this.mission
    if (this.lastTarget) return this.navigateTo(this.lastTarget)
    if (stations.length > 1) return this.startMission(stations.slice(Math.max(0, legIndex - 1)))
    return false
  }

  stop(reason = 'operator') {
    this.line.disable(reason) // mode change → halt + abort
  }

  get snapshot() {
    return Object.freeze({ ...this.controller.snapshot, mission: this.mission.snapshot })
  }
}
