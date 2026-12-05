/**
 * Navigation controller: follows a planned route through the NavigationGraph.
 *
 * Decisions live here; motion is produced by the existing LineFollower (along edges) and
 * the ManeuverExecutor (junction turns, U-turns). The controller only returns wheel-PWM
 * requests to LineFollowingSystem, which submits them through the ControlArbiter — so the
 * Emergency Stop and obstacle safety layers always apply.
 *
 * Localisation along an edge fuses wheel odometry with LDR observations: the map predicts
 * where the next node is and what the sensors will see there (expectedSignature); an
 * observation inside a small window around the prediction confirms the node and corrects
 * the odometry. Missing a mandatory observation (a crossing bar, a dead end) is a deviation.
 *
 * Status: IDLE · FOLLOWING · APPROACHING · TURNING · BLOCKED · ARRIVED · UNREACHABLE · FAILED
 */
import { expectedSignature, SIGNATURE, TURN, NODE_TYPES } from './NavigationGraph.js'
import { planRoute } from './PathPlanner.js'
import { IntersectionDetector } from './IntersectionDetector.js'
import { Odometry } from './Odometry.js'
import { ManeuverExecutor } from './ManeuverExecutor.js'
import { RecoveryController } from './RecoveryController.js'
import { FOLLOWER_STATUS } from '../robot/LineFollower.js'
import { ULTRASONIC_STATUS } from '../sensors/Ultrasonic.js'
import { effectiveStandoffCm, ROBOT_DIMENSIONS } from '../utils/Constants.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export const NAV_STATUS = Object.freeze({
  IDLE: 'IDLE',
  FOLLOWING: 'FOLLOWING',
  APPROACHING: 'APPROACHING',
  TURNING: 'TURNING',
  BLOCKED: 'BLOCKED',
  ARRIVED: 'ARRIVED',
  UNREACHABLE: 'UNREACHABLE',
  FAILED: 'FAILED',
})

const S = NAV_STATUS
const STOP = Object.freeze({ left: 0, right: 0, error: 0, lineDetected: false })
const ARRIVE = 'ARRIVE' // pseudo-decision shown for the final step
/** Odometry windows (m) around the predicted sensor arrival, per expected observation. */
const WINDOW = Object.freeze({
  BOTH: [0.1, 0.1], LINE_END: [0.1, 0.1], LEFT: [0.05, 0.05], RIGHT: [0.05, 0.05], MARKER: [0.15, 0.4], NONE: [0, 0],
})
const CLEAR_SAMPLES_TO_RESUME = 3
const STANDOFF_HYSTERESIS_CM = 5
const NODE_SNAP = 0.06 // m, localisation: robot within this of a node is "at" it
const REPLAN_AT_NODE = 0.2 // m, re-planning this close past a node starts from the node itself
const JUNCTION_MARGIN_CM = 3 // keep this much beyond the safety stop distance at junctions
const JUNCTION_CORRIDOR = 0.15 // m either side of the incoming line: "straight ahead" at a junction
const BLOCK = Object.freeze({ ROUTE: 'ROUTE', JUNCTION: 'JUNCTION' })
const MOVING = new Set([S.FOLLOWING, S.APPROACHING, S.TURNING])
const MOVING_OR_BLOCKED = new Set([S.FOLLOWING, S.APPROACHING, S.TURNING, S.BLOCKED])
const EVENT_HISTORY = 50

export class NavigationController {
  /**
   * @param {{graph, track, robot, logger}} deps
   */
  constructor({ graph, track, robot, logger }) {
    this.graph = graph
    this.track = track
    this.robot = robot
    this.logger = logger
    this.odometry = new Odometry(robot)
    this.detector = new IntersectionDetector()
    this.maneuver = new ManeuverExecutor()
    this.recovery = new RecoveryController()
    this.unavailable = new Set()
    this.ignoredEchoIds = new Set() // Phase 5: the package being collected is a target, not an obstruction
    this.events = [] // route (re)calculation history
    this.listeners = []
    this.reset()
  }

  reset() {
    this.status = S.IDLE
    this.target = null
    this.plan = null
    this.stepIndex = 0
    this.edgeStart = 0
    this.position = null // { nodeId, heading } when stopped at a known node
    this.completed = [] // traversed edge ids
    this.blockedMs = 0
    this.blockedEdge = null
    this.blockKind = null
    this.waitingNoAlternative = false
    this.holdMs = 0
    this.inHold = false
    this.lastUltrasonic = null
    this.turnAlong = 0
    this.pendingTurn = null
    this.clearSamples = 0
    this.reason = null
    this.maneuver.active = null
    this.recovery.reset()
    this.detector.reset()
  }

  get active() {
    return this.status !== S.IDLE
  }

  onChange(listener) {
    this.listeners = [...this.listeners, listener]
  }

  setStatus(status, reason = null) {
    if (status === this.status && reason === this.reason) return
    this.status = status
    this.reason = reason
    this.listeners.forEach((l) => l({ status, reason }))
  }

  log(level, message) {
    this.logger.log(level, CAT.MISSION, message)
  }

  recordEvent(message) {
    this.events = [...this.events, Object.freeze({ time: this.logger.clock(), message })].slice(-EVENT_HISTORY)
    this.log('info', message)
  }

  get step() {
    return this.plan?.steps[this.stepIndex] ?? null
  }

  get edge() {
    return this.step ? this.graph.edge(this.step.edgeId) : null
  }

  /** Axle distance along the current edge from its start node. */
  get travelled() {
    return this.odometry.distance - this.edgeStart
  }

  // ------------------------------------------------------------------ localisation & planning

  /** Where the robot is on the map: a known node, or a position along an edge (map matching). */
  localise() {
    if (this.position) return this.position
    const { x, y, theta } = this.robot.pose
    const near = this.graph.nodes.find((n) => Math.hypot(n.x - x, n.y - y) < NODE_SNAP)
    if (near) return { nodeId: near.id, heading: theta }
    let best = null
    for (const edge of this.graph.edges) {
      const { s, distance } = this.track.projectToPath(edge.pathId, x, y)
      const lo = Math.min(edge.sFrom, edge.sTo)
      const hi = Math.max(edge.sFrom, edge.sTo)
      if (s < lo || s > hi || distance > 0.05) continue
      const aligned = Math.cos(theta - this.track.pathPose(edge.pathId, s).theta) * edge.direction
      if (aligned < 0.5) continue // the robot faces the other way: the reverse edge matches
      if (!best || distance < best.distance) best = { edgeId: edge.id, travelled: Math.abs(s - edge.sFrom), distance }
    }
    return best
  }

  /**
   * Records that the robot stands at (or near) `nodeId` — e.g. when a package pickup is
   * resumed there without navigating first — with its real offset along its heading.
   */
  anchorAt(nodeId) {
    const node = this.graph.node(nodeId)
    const { x, y, theta } = this.robot.pose
    this.odometry.update()
    const along = (x - node.x) * Math.cos(theta) + (y - node.y) * Math.sin(theta)
    this.position = { nodeId, heading: theta, nodeOdo: this.odometry.distance - along }
  }

  /**
   * Starts navigation to `targetId` from the current position.
   * @returns {boolean} false if the robot cannot be localised or the target is unreachable
   */
  navigateTo(targetId) {
    this.graph.node(targetId)
    this.odometry.update() // include any motion since the last sample (e.g. station moves)
    const start = this.localise()
    // A known node position carries the robot's real offset from it (it stops a little short)
    const along = start?.nodeOdo !== undefined ? this.odometry.distance - start.nodeOdo : 0
    this.reset()
    this.target = targetId
    if (!start) {
      this.setStatus(S.FAILED, 'robot is not on the track network')
      this.log('error', 'Navigation: robot is not on the track network')
      return false
    }
    if (start.nodeOdo === undefined) this.odometry.reset()
    return this.planAndStart(start, `Route to ${targetId}`, along)
  }

  /**
   * @param {number} [nodeAlong] - for a node start: axle position relative to the node
   *   along the travel direction (negative = short of it)
   */
  planAndStart(start, label, nodeAlong = 0) {
    const plan = planRoute(this.graph, start, this.target, { unavailable: this.unavailable })
    if (!plan) {
      this.plan = null
      this.recovery.finish()
      this.setStatus(S.UNREACHABLE, `${this.target} is unreachable`)
      this.log('error', `Navigation: ${this.target} is unreachable with ${this.unavailable.size / 2} blocked segment(s)`)
      return false
    }
    this.plan = plan
    this.stepIndex = 0
    this.recordEvent(`${label}: ${plan.nodes.filter(Boolean).join(' → ')} (${plan.length.toFixed(2)} m)`)
    if (plan.steps.length === 0) {
      this.arrive(start.nodeId, start.heading, this.odometry.distance - nodeAlong)
      return true
    }
    const first = plan.steps[0]
    const edge = this.graph.edge(first.edgeId)
    if (start.nodeId === undefined) {
      // Part-way along an edge: continue, or U-turn and run back along the reverse edge
      const along = edge.length - first.length
      this.edgeStart = this.odometry.distance - along
      this.turnAlong = along
      this.beginStep(first.decision)
      return true
    }
    // At (or slightly short of) a node
    if (first.decision === TURN.STRAIGHT) {
      this.edgeStart = this.odometry.distance - nodeAlong
      this.beginStep(TURN.STRAIGHT)
    } else if (first.decision === TURN.U_TURN) {
      this.turnAlong = -nodeAlong // after turning round, the node is behind the axle by this much
      this.beginStep(TURN.U_TURN)
    } else {
      this.turnAlong = 0 // drive (or back) the axle onto the node first, then turn
      this.edgeStart = this.odometry.distance - nodeAlong
      this.maneuver.startApproach(this.odometry, -nodeAlong)
      this.pendingTurn = first.decision
      this.setStatus(S.APPROACHING, first.decision)
    }
    return true
  }

  beginStep(decision) {
    this.detector.reset()
    if (decision === TURN.STRAIGHT || decision === 'CONTINUE') {
      this.setStatus(S.FOLLOWING)
    } else {
      this.maneuver.startTurn(this.odometry, decision)
      this.setStatus(S.TURNING, decision)
    }
  }

  /** Expected observation at the end of the current edge. */
  get expected() {
    const edge = this.edge
    if (!edge) return null
    const node = this.graph.node(edge.to)
    if (edge.to === this.target && node.type === NODE_TYPES.STATION && !node.marker) return SIGNATURE.NONE
    return expectedSignature(this.graph, edge.to, edge.headingIn)
  }

  get nextDecision() {
    return this.plan?.steps[this.stepIndex + 1]?.decision ?? (this.step ? ARRIVE : null)
  }

  // ------------------------------------------------------------------ per-sample control

  /**
   * Called by LineFollowingSystem on every sensor sample while navigation is active (and the
   * safety layer allows motion).
   * @returns {{left:number, right:number, error:number, lineDetected:boolean}}
   */
  onSample({ reading, dtMs, config, follower, ultrasonic, markerEvent }) {
    this.odometry.update()
    this.lastUltrasonic = ultrasonic
    if (this.inHold) {
      // A safety hold just ended: separate holds must not add up to a "blocked" timeout
      this.inHold = false
      this.holdMs = 0
      if (this.status !== S.BLOCKED) this.blockedMs = 0
    }
    // The recovery timer only runs while the robot is actually manoeuvring or driving
    if (MOVING.has(this.status) && this.recovery.tick(dtMs, config)) {
      return this.fail(`recovery timed out (${this.recovery.reason})`)
    }
    switch (this.status) {
      case S.FOLLOWING: return this.follow(reading, dtMs, config, follower, ultrasonic, markerEvent)
      case S.APPROACHING:
      case S.TURNING: return this.runManeuver(reading, config, follower)
      case S.BLOCKED: return this.blocked(dtMs, config, ultrasonic)
      default: return STOP
    }
  }

  follow(reading, dtMs, config, follower, ultrasonic, markerEvent) {
    const command = follower.update(reading, config, dtMs / 1000)
    if (follower.status === FOLLOWER_STATUS.FAILED) return this.fail('line lost and not found again')

    const edge = this.edge
    const expected = this.expected
    const travelled = this.travelled
    const sensorArrival = edge.length - config.ldrForwardOffset
    const [before, after] = WINDOW[expected]
    const inWindow = travelled >= sensorArrival - before && travelled <= sensorArrival + after
    const patterns = this.detector.update(reading, dtMs, config)

    // 1. Node arrival (checked first so a pattern seen on this sample is never lost)
    if (expected === SIGNATURE.NONE) {
      if (travelled >= (edge.to === this.target ? edge.length : sensorArrival)) return this.reachNode('odometry', config, command)
      // The tape may end just after the final station: once the sensors are past it, that is expected
      const sensorsPastTarget = edge.to === this.target && travelled >= sensorArrival
      if (sensorsPastTarget && (follower.status === FOLLOWER_STATUS.SEARCHING || patterns.includes(SIGNATURE.LINE_END))) {
        return this.reachNode('odometry', config, command)
      }
    } else if (expected === SIGNATURE.MARKER) {
      if (markerEvent && inWindow) return this.reachNode('marker', config, command)
      if (travelled > sensorArrival + after) return this.reachNode('odometry', config, command)
    } else {
      if (inWindow && patterns.includes(expected)) return this.reachNode('sensor', config, command)
      if (travelled > sensorArrival + after) {
        if (expected === SIGNATURE.LEFT || expected === SIGNATURE.RIGHT) return this.reachNode('odometry', config, command)
        return this.fail(`deviation: expected ${expected} at ${edge.to} was not observed`)
      }
    }

    // 2. Obstacles: on the route (stand-off), or near the junction where we must turn
    const sensorToNode = sensorArrival - travelled
    const blockedEdge = this.blockedEdgeAhead(ultrasonic, config, sensorToNode)
    if (blockedEdge) return this.enterBlocked(BLOCK.ROUTE, blockedEdge, ultrasonic)
    if (this.junctionObstructed(ultrasonic, config)) {
      return this.enterBlocked(BLOCK.JUNCTION, null, ultrasonic)
    }

    // 3. The tape ended where the map has a segment
    if (follower.status === FOLLOWER_STATUS.SEARCHING && !(expected === SIGNATURE.LINE_END && inWindow)) {
      return this.lineBroken()
    }
    return command
  }

  /**
   * The edge an obstacle blocks if it is on the route within the stand-off distance: before
   * the next node (current edge), or beyond it when we continue straight (next edge).
   * Pure: no state is changed. @returns {string|null} edge id
   */
  blockedEdgeAhead(ultrasonic, config, sensorToNode) {
    if (ultrasonic?.status !== ULTRASONIC_STATUS.VALID || ultrasonic.distanceCm > effectiveStandoffCm(config)) return null
    if (this.ignoredEchoIds.has(ultrasonic.hitId)) return null
    if (ultrasonic.distanceCm / 100 <= sensorToNode + 0.05) return this.edge.id
    if (this.nextDecision === TURN.STRAIGHT) return this.plan.steps[this.stepIndex + 1].edgeId
    return null
  }

  /**
   * Distance (cm) of the echo beyond the end node, measured along the incoming heading, if
   * it lies straight ahead within the robot's corridor; otherwise null (behind the node, on
   * a side branch, or off to the side — not something a junction manoeuvre would drive into).
   */
  echoBeyondNodeCm(ultrasonic, arrivalEdge = this.edge) {
    const hit = ultrasonic?.status === ULTRASONIC_STATUS.VALID && !this.ignoredEchoIds.has(ultrasonic.hitId) ? ultrasonic.hitPoint : null
    if (!hit) return null
    const node = this.graph.node(arrivalEdge.to)
    const h = arrivalEdge.headingIn
    const dx = hit.x - node.x
    const dy = hit.y - node.y
    const along = dx * Math.cos(h) + dy * Math.sin(h)
    const lateral = -dx * Math.sin(h) + dy * Math.cos(h)
    return along > 0 && Math.abs(lateral) <= JUNCTION_CORRIDOR ? along * 100 : null
  }

  /** How far forward of the node (cm) the transducer face reaches during a pivot / an arc turn. */
  turnReachCm(config) {
    const face = ROBOT_DIMENSIONS.ultrasonicForwardOffset
    return {
      pivot: face * 100, // axle driven onto the node, face 14.5 cm beyond it
      arc: (Math.hypot(face, config.ldrForwardOffset) - config.ldrForwardOffset) * 100, // ≈ 6.7 cm
    }
  }

  /**
   * An obstacle straight ahead beyond a junction where we turn, so close that no turn
   * manoeuvre can be done without entering the safety stop distance: stop early and wait.
   */
  junctionObstructed(ultrasonic, config) {
    const decision = this.nextDecision
    if (decision !== TURN.LEFT && decision !== TURN.RIGHT && decision !== TURN.U_TURN) return false
    const beyond = this.echoBeyondNodeCm(ultrasonic)
    if (beyond === null) return false
    const reach = this.turnReachCm(config)
    const needed = decision === TURN.U_TURN ? reach.pivot : reach.arc
    return beyond - needed < config.obstacleThresholdCm + JUNCTION_MARGIN_CM
  }

  enterBlocked(kind, edgeId, ultrasonic) {
    this.blockKind = kind
    this.blockedEdge = edgeId
    this.blockedMs = 0
    this.clearSamples = 0
    const what = ultrasonic?.hitId ?? 'an obstacle'
    const reason = kind === BLOCK.ROUTE ? `${what} ${ultrasonic.distanceCm} cm ahead` : `junction obstructed by ${what}`
    this.setStatus(S.BLOCKED, reason)
    this.log('warn', `Navigation: ${kind === BLOCK.ROUTE ? 'route blocked' : 'junction obstructed'} by ${what} at ${ultrasonic.distanceCm} cm — waiting`)
    return STOP
  }

  /** The sensors have reached the end node of the current edge. */
  reachNode(source, config, followCommand) {
    const edge = this.edge
    // A junction pattern re-anchors odometry (the node is ldrForwardOffset ahead of the axle).
    // Markers confirm only after 600 ms on the pad, so for them — and for odometry-only nodes —
    // the odometry estimate from the last confirmed junction is the better node position.
    const nodeAt = source === 'sensor'
      ? this.odometry.distance + config.ldrForwardOffset
      : this.edgeStart + edge.length
    this.completed = [...this.completed, edge.id]
    if (this.recovery.active) {
      this.recovery.finish()
      this.log('info', `Navigation: recovery complete at ${edge.to}`)
    }
    if (edge.to === this.target) return this.arrive(edge.to, edge.headingIn, nodeAt)

    this.stepIndex += 1
    const next = this.step
    this.log('debug', `Navigation: ${edge.to} (${source}) → ${next.decision}`)
    this.edgeStart = nodeAt
    if (next.decision === TURN.STRAIGHT) {
      this.beginStep(TURN.STRAIGHT)
      return followCommand // keep following straight through the junction
    }
    return this.startJunctionTurn(next.decision, nodeAt - this.odometry.distance, config, edge)
  }

  /**
   * Turns at a node the axle is `approach` metres short of: drive onto the node and pivot.
   * If an obstacle beyond the junction would come inside the stop distance during the
   * approach, swing round on an arc of radius ldrForwardOffset instead (no approach needed:
   * the arc ends with the axle on the new branch); a blocked U-turn waits.
   */
  startJunctionTurn(decision, approach, config, arrivalEdge) {
    const u = this.lastUltrasonic
    const limit = config.obstacleThresholdCm + JUNCTION_MARGIN_CM
    const beyond = this.echoBeyondNodeCm(u, arrivalEdge) // measured from the node just reached
    const reach = this.turnReachCm(config)
    const obstructed = beyond !== null && beyond - reach.pivot < limit
    const arcSafe = beyond !== null && beyond - reach.arc >= limit
    if (obstructed && arcSafe && decision !== TURN.U_TURN) {
      this.maneuver.startArcTurn(this.odometry, decision, config.ldrForwardOffset)
      this.turnAlong = config.ldrForwardOffset
      this.setStatus(S.TURNING, `${decision} (arc)`)
      this.log('info', `Navigation: ${decision} as an arc turn — obstacle beyond the junction`)
      return STOP
    }
    if (obstructed) return this.enterBlocked(BLOCK.JUNCTION, null, u)
    this.maneuver.startApproach(this.odometry, approach)
    this.turnAlong = 0
    this.pendingTurn = decision
    this.setStatus(S.APPROACHING, decision)
    return STOP
  }

  runManeuver(reading, config, follower) {
    const result = this.maneuver.update(reading, this.odometry, config)
    if (result.failed) return this.fail(`turn failed — ${result.failed}`)
    if (!result.done) return { ...result.command, error: 0, lineDetected: false }
    if (this.status === S.APPROACHING) {
      this.maneuver.startTurn(this.odometry, this.pendingTurn)
      this.setStatus(S.TURNING, this.pendingTurn)
      return STOP
    }
    // Turn complete: the axle is turnAlong metres along the current step's edge (0 after a
    // junction pivot, ldrForwardOffset after an arc turn, part-way after a mid-edge U-turn)
    this.edgeStart = this.odometry.distance - this.turnAlong
    follower.start(follower.mode)
    this.detector.reset()
    this.setStatus(S.FOLLOWING)
    return STOP
  }

  blocked(dtMs, config, ultrasonic) {
    const stillBlocked = this.blockKind === BLOCK.ROUTE
      ? ultrasonic?.status === ULTRASONIC_STATUS.VALID && ultrasonic.distanceCm <= effectiveStandoffCm(config) + STANDOFF_HYSTERESIS_CM
      : this.junctionObstructed(ultrasonic, config)
    this.clearSamples = stillBlocked ? 0 : this.clearSamples + 1
    if (this.clearSamples >= CLEAR_SAMPLES_TO_RESUME) {
      this.log('info', 'Navigation: path clear — continuing')
      this.detector.reset() // re-arm: the next bar may already be under the sensors
      this.setStatus(S.FOLLOWING)
      return STOP
    }
    return this.accumulateBlocked(dtMs, config)
  }

  /**
   * Called while the safety layer holds the robot. Only an obstacle stop counts as a
   * blocked route; a sensor fault (or start-up validation) just waits.
   */
  onSafetyHold(dtMs, config, safetyState, ultrasonic) {
    this.inHold = true
    if (safetyState !== 'OBSTACLE_STOP') return
    if (this.status === S.FOLLOWING || this.status === S.BLOCKED) {
      const sensorToNode = this.edge.length - config.ldrForwardOffset - this.travelled
      const edgeId = this.blockedEdgeAhead(ultrasonic, config, sensorToNode)
      if (edgeId) {
        if (this.blockKind !== BLOCK.ROUTE || this.blockedEdge !== edgeId) this.blockedMs = 0
        this.blockKind = BLOCK.ROUTE
        this.blockedEdge = edgeId
        this.accumulateBlocked(dtMs, config)
        return
      }
    }
    // Held off the route or in the middle of a manoeuvre: bounded wait, then fail clearly
    this.holdMs += dtMs
    if (this.holdMs >= config.navRecoveryTimeoutMs && MOVING_OR_BLOCKED.has(this.status)) {
      this.fail(this.status === S.FOLLOWING || this.status === S.BLOCKED
        ? 'junction obstructed by an obstacle off the route'
        : 'held by the obstacle safety stop during a junction manoeuvre')
    }
  }

  accumulateBlocked(dtMs, config) {
    this.blockedMs += dtMs
    if (this.blockKind === BLOCK.JUNCTION) {
      if (this.blockedMs >= config.navRecoveryTimeoutMs) return this.fail('junction obstructed by an obstacle off the route')
      return STOP
    }
    if (this.blockedMs < config.navBlockTimeoutMs) return STOP
    const blocked = this.graph.edge(this.blockedEdge ?? this.edge.id)
    const unavailable = new Set([...this.unavailable, blocked.id, blocked.reverseId])
    const { start, along } = this.currentStart()
    if (!planRoute(this.graph, start, this.target, { unavailable })) {
      // No way round: a temporarily blocked aisle is better waited out than abandoned
      if (!this.waitingNoAlternative) this.log('warn', `Navigation: no alternative to ${blocked.from}–${blocked.to} — waiting for it to clear`)
      this.waitingNoAlternative = true
      this.blockedMs = 0
      return STOP
    }
    this.waitingNoAlternative = false
    this.unavailable = unavailable
    this.recordEvent(`Segment ${blocked.from}–${blocked.to} unavailable (blocked ${(this.blockedMs / 1000).toFixed(1)} s) — recalculating`)
    this.replan('route blocked', start, along)
    return STOP
  }

  /** The tape ended where the map has a segment: treat it as broken and turn back. */
  lineBroken() {
    const edge = this.edge
    this.unavailable = new Set([...this.unavailable, edge.id, edge.reverseId])
    this.recordEvent(`Line ended unexpectedly on ${edge.from}–${edge.to} — segment unavailable, recalculating`)
    const { start, along } = this.currentStart()
    this.replan('unexpected line end', start, along)
    return STOP
  }

  /** Planner start for the robot's current position on the current edge. */
  currentStart() {
    const edge = this.edge
    const travelled = this.travelled
    if (travelled < REPLAN_AT_NODE) {
      // At (or just past / short of) the node we left — e.g. blocked right after a turn: decide there
      return { start: { nodeId: edge.from, heading: edge.headingOut }, along: travelled }
    }
    return { start: { edgeId: edge.id, travelled: Math.min(edge.length, travelled) }, along: 0 }
  }

  replan(reason, start, along) {
    this.recovery.start(reason)
    this.blockedMs = 0
    this.blockedEdge = null
    this.blockKind = null
    this.planAndStart(start, `Recalculated (${reason})`, along)
  }

  /** @param {number} [nodeOdo] - odometry reading at which the axle is on the node */
  arrive(nodeId, heading, nodeOdo = this.odometry.distance) {
    this.position = { nodeId, heading, nodeOdo }
    this.recovery.finish()
    this.setStatus(S.ARRIVED, nodeId)
    this.log('info', `Navigation: arrived at ${nodeId}`)
    return STOP
  }

  fail(reason) {
    this.maneuver.active = null
    this.recovery.finish() // report once; no further timeouts
    this.setStatus(S.FAILED, reason)
    this.log('error', `Navigation failed: ${reason}`)
    return STOP
  }

  /** Stops navigating (operator stop, E-stop, mode change). The position becomes unknown. */
  halt(reason) {
    if (!this.active) return
    this.log('info', `Navigation stopped (${reason})`)
    this.reset()
  }

  /** Forgets blocked segments (e.g. after the operator cleared the aisle). */
  clearUnavailable() {
    this.unavailable = new Set()
    this.recordEvent('All segments marked available again')
  }

  get snapshot() {
    const edge = this.edge
    return Object.freeze({
      status: this.status,
      reason: this.reason,
      target: this.target,
      route: this.plan ? this.plan.nodes.filter(Boolean) : [],
      routeEdges: this.plan ? this.plan.steps.map((s) => s.edgeId) : [],
      stepIndex: this.stepIndex,
      segment: edge ? `${this.step.from ?? 'here'} → ${edge.to}` : null,
      nextDecision: this.status === S.ARRIVED ? null : this.nextDecision,
      expected: this.status === S.FOLLOWING ? this.expected : null,
      travelled: edge ? this.travelled : null,
      recovery: this.recovery.snapshot,
      unavailable: [...this.unavailable],
      recalculations: this.events.length,
      lastEvent: this.events.at(-1) ?? null,
    })
  }
}

