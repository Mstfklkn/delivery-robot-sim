/**
 * Simulated Arduino 1 telemetry source: observes the simulated robot every control period and
 * makes the calls Arduino 1's RobotController makes on its Telemetry (firmware/arduino1/src/
 * RobotController.h: begin() and report()), in the same order:
 *
 *   begin:   E:BOOT, S:<state>, (E:ESTOP_UNAVAILABLE when no E-stop is installed)
 *   report:  the control step's events → S:<state> if it changed → D:/H schedule → S: repeat
 *
 * Event order within one control step follows RobotController::tick: safety (E-stop, HC-SR04),
 * then the operator's start / stop, then line and route events, then package events.
 *
 * Event mapping (simulator observation → firmware event, as the firmware raises them):
 *   E-stop latched / released                        ESTOP / ESTOP_RESET            (EmergencyStop.h)
 *   obstacle layer → OBSTACLE_STOP / SENSOR_FAULT     OBSTACLE / SENSOR_FAULT        (ObstacleSafety.h)
 *   obstacle layer → CLEAR (from a fault: SENSOR_OK)  CLEAR / SENSOR_OK
 *   line follower FOLLOWING → SEARCHING               LINE_LOST                      (LineFollower.h)
 *     (line and route events only while a mission is active: the firmware drives only then)
 *   line follower SEARCHING → FOLLOWING / → FAILED    LINE_FOUND / LINE_FAILED
 *   station marker confirmed                          MARKER                         (JunctionDetector.h)
 *   route node passed (navigation step advanced)      JUNCTION
 *   mission leaves IDLE                               START                          (RobotController.h)
 *   → PACKAGE_SECURED                                 GRIP_UNVERIFIED (GRIP_VERIFIED with a grip sensor)
 *   → DELIVERY_CONFIRMED                              RELEASE_UNVERIFIED (…_VERIFIED with a grip sensor)
 *   PICKUP / DELIVERY_IN_PROGRESS → FAILED            PICKUP_FAILED / RELEASE_FAILED (PackageHandler.h)
 *   → ABORTED by the operator                         OPERATOR_STOP                  (requestStop)
 *   → ABORTED by the E-stop                           none: E:ESTOP, then S:ABORTED  (onEstop)
 * D: carries the raw LDR readings and the HC-SR04 distance like RobotController::distanceCm():
 * the median of the last three valid readings, -1 no echo within range, -2 no valid reading /
 * sensor fault.
 */
import { STATE, EVENT, DISTANCE } from './protocol.js'

const ADC_MAX = 1023
const FILTER_SIZE = 3
const IDLE_STATES = new Set([STATE.IDLE, STATE.COMPLETED, STATE.FAILED, STATE.ABORTED])

const clampAdc = (v) => Math.max(0, Math.min(ADC_MAX, Math.round(v ?? 0)))

/** The firmware's mission state of the simulator (navigation-only missions have none: IDLE). */
function missionState(navigation) {
  const index = STATE[navigation?.mission?.state]
  return index ?? STATE.IDLE
}

/** ObstacleSafety::filteredMm(): median of the last three valid distances (mm), 0 if none. */
export function medianMm(history) {
  if (history.length === 0) return 0
  if (history.length < FILTER_SIZE) return history.at(-1)
  return [...history].sort((a, b) => a - b)[1]
}

/**
 * RobotController::distanceCm() on the simulated HC-SR04.
 * @param {object|null} safety  the simulator's SafetySystem
 * @param {number|null} filteredMm  medianMm() of the valid readings; null: the latest reading alone
 */
export function distanceCode(safety, filteredMm = null) {
  if (!safety || safety.obstacle.state === 'SENSOR_FAULT') return DISTANCE.FAULT
  const reading = safety.latest
  if (!reading) return DISTANCE.FAULT // firmware: lastStatus starts as ECHO_NO_RESPONSE
  if (reading.status === 'NO_ECHO') return DISTANCE.NO_ECHO
  if (reading.status !== 'VALID' || reading.distanceCm === null) return DISTANCE.FAULT
  const mm = filteredMm ?? Math.floor(reading.distanceCm * 10)
  return Math.floor(mm / 10)
}

function observe({ safety, line, navigation }) {
  const controller = navigation?.controller
  return Object.freeze({
    estop: Boolean(safety?.estop.latched),
    obstacle: safety?.obstacle.state ?? 'INITIALIZING',
    follower: line?.follower.status ?? 'DISABLED',
    markers: line?.markerEvents ?? 0,
    plan: controller?.plan ?? null,
    stepIndex: controller?.stepIndex ?? 0,
    history: navigation?.mission?.history ?? [],
    state: missionState(navigation),
  })
}

function safetyEvents(before, now) {
  const events = []
  if (!before.estop && now.estop) events.push(EVENT.ESTOP)
  if (before.estop && !now.estop) events.push(EVENT.ESTOP_RESET)
  if (before.obstacle !== now.obstacle) {
    if (now.obstacle === 'OBSTACLE_STOP') events.push(EVENT.OBSTACLE)
    else if (now.obstacle === 'SENSOR_FAULT') events.push(EVENT.SENSOR_FAULT)
    else if (now.obstacle === 'CLEAR') events.push(before.obstacle === 'SENSOR_FAULT' ? EVENT.SENSOR_OK : EVENT.CLEAR)
  }
  return events
}

function lineEvents(before, now) {
  const events = []
  if (before.follower !== now.follower) {
    if (before.follower === 'FOLLOWING' && now.follower === 'SEARCHING') events.push(EVENT.LINE_LOST)
    if (before.follower === 'SEARCHING' && now.follower === 'FOLLOWING') events.push(EVENT.LINE_FOUND)
    if (now.follower === 'FAILED') events.push(EVENT.LINE_FAILED)
  }
  if (now.plan === before.plan && now.stepIndex > before.stepIndex) events.push(EVENT.JUNCTION)
  if (now.markers > before.markers) events.push(EVENT.MARKER)
  return events
}

/** Mission transitions recorded since the previous control step (history entries are frozen). */
function newTransitions(before, now) {
  if (now.history === before.history) return []
  const last = before.history.at(-1)
  const at = last ? now.history.lastIndexOf(last) : -1
  return at >= 0 ? now.history.slice(at + 1) : now.history
}

/** The operator's start / stop (RobotController::sense → requestStart / requestStop). */
function operatorEvents(transitions, estop) {
  return transitions.flatMap(({ from, to }) => {
    if (from === 'IDLE' && to !== 'IDLE') return [EVENT.START]
    // onEstop() ends the mission with EV_NONE: the E-stop itself is the reported cause
    if (to === 'ABORTED' && !estop) return [EVENT.OPERATOR_STOP]
    return []
  })
}

/** Grip / release reports and package failures (PackageHandler). */
function packageEvents(transitions, gripSensorInstalled) {
  return transitions.flatMap(({ from, to }) => {
    const events = []
    if (to === 'PACKAGE_SECURED') events.push(gripSensorInstalled ? EVENT.GRIP_VERIFIED : EVENT.GRIP_UNVERIFIED)
    if (to === 'DELIVERY_CONFIRMED') events.push(gripSensorInstalled ? EVENT.RELEASE_VERIFIED : EVENT.RELEASE_UNVERIFIED)
    if (to === 'FAILED' && from === 'PICKUP_IN_PROGRESS') events.push(EVENT.PICKUP_FAILED)
    if (to === 'FAILED' && from === 'DELIVERY_IN_PROGRESS') events.push(EVENT.RELEASE_FAILED)
    return events
  })
}

export class TelemetryBridge {
  /**
   * @param {{telemetry: import('./Arduino1Telemetry.js').Arduino1Telemetry,
   *          sources: {safety?: object, line?: object, navigation?: object},
   *          estopInstalled?: boolean, gripSensorInstalled?: boolean}} options
   *   estopInstalled: the simulator has an E-stop (Esc / button), the firmware's optional A4 input
   *   gripSensorInstalled: false like the firmware default — grip and release are "unverified"
   */
  constructor({ telemetry, sources, estopInstalled = true, gripSensorInstalled = false }) {
    this.telemetry = telemetry
    this.sources = sources
    this.estopInstalled = estopInstalled
    this.gripSensorInstalled = gripSensorInstalled
    this.last = null
    this.distanceHistory = Object.freeze([]) // valid HC-SR04 distances in mm, newest last
    this.lastReading = null
    this.sentState = STATE.IDLE
    this.lastEvents = Object.freeze([])
  }

  /** RobotController::begin() */
  begin(nowMs) {
    this.last = observe(this.sources)
    this.sentState = this.last.state
    this.telemetry.reset(nowMs)
    this.telemetry.sendEvent(EVENT.BOOT)
    this.telemetry.sendState(this.sentState)
    if (!this.estopInstalled) this.telemetry.sendEvent(EVENT.ESTOP_UNAVAILABLE)
  }

  /** One control step's RobotController::report(). @returns {readonly number[]} events sent */
  report(nowMs) {
    if (!this.last) this.begin(nowMs)
    const now = observe(this.sources)
    const transitions = newTransitions(this.last, now)
    const driving = !IDLE_STATES.has(this.last.state) || !IDLE_STATES.has(now.state)
    const events = [
      ...safetyEvents(this.last, now),
      ...operatorEvents(transitions, now.estop),
      ...(driving ? lineEvents(this.last, now) : []),
      ...packageEvents(transitions, this.gripSensorInstalled),
    ]
    events.forEach((e) => this.telemetry.sendEvent(e))
    if (now.state !== this.sentState) {
      this.telemetry.sendState(now.state)
      this.sentState = now.state
    }
    const reading = this.sources.line?.latest
    const distance = distanceCode(this.sources.safety, this.filteredMm())
    this.telemetry.schedule(nowMs, clampAdc(reading?.left?.raw), clampAdc(reading?.right?.raw), distance)
    this.telemetry.refreshState(nowMs, now.state)
    this.last = now
    this.lastEvents = Object.freeze(events)
    return this.lastEvents
  }

  /** Feeds each new valid HC-SR04 reading into the median filter, like ObstacleSafety::remember. */
  filteredMm() {
    const reading = this.sources.safety?.latest ?? null
    if (reading && reading !== this.lastReading && reading.status === 'VALID' && Number.isFinite(reading.distanceCm)) {
      this.distanceHistory = Object.freeze([...this.distanceHistory, Math.floor(reading.distanceCm * 10)].slice(-FILTER_SIZE))
    }
    this.lastReading = reading
    return this.distanceHistory.length > 0 ? medianMm(this.distanceHistory) : null
  }
}
