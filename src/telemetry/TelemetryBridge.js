/**
 * Simulated Arduino 1 telemetry source: observes the simulated robot every control period and
 * makes the calls Arduino 1's RobotController makes on its Telemetry (firmware/arduino1/src/
 * RobotController.h: begin() and report()), in the same order:
 *
 *   begin:   E:BOOT, S:<state>, (E:ESTOP_UNAVAILABLE when no E-stop is installed)
 *   report:  the control step's events → S:<state> if it changed → D:/H schedule → S: repeat
 *
 * Event mapping (simulator observation → firmware event, as the firmware raises them):
 *   E-stop latched / released                        ESTOP / ESTOP_RESET            (EmergencyStop.h)
 *   obstacle layer → OBSTACLE_STOP / SENSOR_FAULT     OBSTACLE / SENSOR_FAULT        (ObstacleSafety.h)
 *   obstacle layer → CLEAR (from a fault: SENSOR_OK)  CLEAR / SENSOR_OK
 *   line follower FOLLOWING → SEARCHING               LINE_LOST                      (LineFollower.h)
 *   line follower SEARCHING → FOLLOWING / → FAILED    LINE_FOUND / LINE_FAILED
 *   station marker confirmed                          MARKER                         (JunctionDetector.h)
 *   route node passed (navigation step advanced)      JUNCTION
 *   mission leaves IDLE                               START                          (RobotController.h)
 *   → PACKAGE_SECURED                                 GRIP_UNVERIFIED (GRIP_VERIFIED with a grip sensor)
 *   → DELIVERY_CONFIRMED                              RELEASE_UNVERIFIED (…_VERIFIED with a grip sensor)
 *   PICKUP / DELIVERY_IN_PROGRESS → FAILED            PICKUP_FAILED / RELEASE_FAILED (PackageHandler.h)
 *   → ABORTED                                         OPERATOR_STOP
 * D: carries the raw LDR readings and the HC-SR04 distance with the firmware's codes
 * (-1 no echo within range, -2 no valid reading / sensor fault).
 */
import { STATE, EVENT, DISTANCE } from './protocol.js'

const ADC_MAX = 1023

const clampAdc = (v) => Math.max(0, Math.min(ADC_MAX, Math.round(v ?? 0)))

/** The firmware's mission state of the simulator (navigation-only missions have none: IDLE). */
function missionState(navigation) {
  const index = STATE[navigation?.mission?.state]
  return index ?? STATE.IDLE
}

/** RobotController::distanceCm() on the simulated HC-SR04. */
export function distanceCode(safety) {
  if (!safety || safety.obstacle.state === 'SENSOR_FAULT') return DISTANCE.FAULT
  const reading = safety.latest
  if (!reading) return DISTANCE.FAULT
  if (reading.status === 'NO_ECHO') return DISTANCE.NO_ECHO
  if (reading.status !== 'VALID' || reading.distanceCm === null) return DISTANCE.FAULT
  return Math.floor(reading.distanceCm)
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

function missionEvents(transitions, gripSensorInstalled) {
  return transitions.flatMap(({ from, to }) => {
    const events = []
    if (from === 'IDLE' && to !== 'IDLE') events.push(EVENT.START)
    if (to === 'PACKAGE_SECURED') events.push(gripSensorInstalled ? EVENT.GRIP_VERIFIED : EVENT.GRIP_UNVERIFIED)
    if (to === 'DELIVERY_CONFIRMED') events.push(gripSensorInstalled ? EVENT.RELEASE_VERIFIED : EVENT.RELEASE_UNVERIFIED)
    if (to === 'FAILED' && from === 'PICKUP_IN_PROGRESS') events.push(EVENT.PICKUP_FAILED)
    if (to === 'FAILED' && from === 'DELIVERY_IN_PROGRESS') events.push(EVENT.RELEASE_FAILED)
    if (to === 'ABORTED') events.push(EVENT.OPERATOR_STOP)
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
    const events = [
      ...safetyEvents(this.last, now),
      ...lineEvents(this.last, now),
      ...missionEvents(newTransitions(this.last, now), this.gripSensorInstalled),
    ]
    events.forEach((e) => this.telemetry.sendEvent(e))
    if (now.state !== this.sentState) {
      this.telemetry.sendState(now.state)
      this.sentState = now.state
    }
    const reading = this.sources.line?.latest
    this.telemetry.schedule(nowMs, clampAdc(reading?.left?.raw), clampAdc(reading?.right?.raw), distanceCode(this.sources.safety))
    this.telemetry.refreshState(nowMs, now.state)
    this.last = now
    this.lastEvents = Object.freeze(events)
    return this.lastEvents
  }
}
