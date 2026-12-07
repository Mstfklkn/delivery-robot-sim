/**
 * The Arduino 1 → Arduino 2 telemetry protocol, as the firmware defines it.
 *
 * Every table here is a copy of a firmware table, in the same order (the order is the wire
 * contract's index). tests/unit/telemetryParity.test.js compares them textually with
 * firmware/arduino1/src/FwCommon.h and firmware/arduino2/src/RxCommon.h / FrameParser.h, so
 * the simulation cannot drift from the firmware unnoticed.
 *
 *   S:<STATE>                     mission state
 *   E:<EVENT>                     event
 *   D:<left>,<right>,<distance>   raw LDRs 0..1023, distance cm (-1 no echo, -2 fault)
 *   H                             heartbeat
 */

const freezeIndex = (names) => Object.freeze(Object.fromEntries(names.map((name, i) => [name, i])))

/** Arduino 1 MISSION_STATE_NAMES = Arduino 2 RX_STATE_NAMES. */
export const STATE_NAMES = Object.freeze([
  'IDLE', 'NAVIGATING_TO_PICKUP', 'PICKUP_IN_PROGRESS', 'PACKAGE_SECURED', 'NAVIGATING_TO_DELIVERY',
  'DELIVERY_IN_PROGRESS', 'DELIVERY_CONFIRMED', 'NAVIGATING_TO_END', 'COMPLETED', 'FAILED', 'ABORTED',
])

/** Arduino 1 EVENT_NAMES = Arduino 2 RX_EVENT_NAMES. */
export const EVENT_NAMES = Object.freeze([
  'NONE', 'BOOT', 'START', 'START_REFUSED', 'OPERATOR_STOP', 'ESTOP', 'ESTOP_RESET', 'ESTOP_UNAVAILABLE',
  'OBSTACLE', 'CLEAR', 'SENSOR_FAULT', 'SENSOR_OK', 'LINE_LOST', 'LINE_FOUND', 'LINE_FAILED', 'JUNCTION', 'MARKER',
  'LINE_END', 'JUNCTION_MISSED', 'ROUTE_MISMATCH', 'TURN_FAILED', 'GRIP_UNVERIFIED', 'GRIP_VERIFIED', 'GRIP_EMPTY',
  'PICKUP_FAILED', 'RELEASE_UNVERIFIED', 'RELEASE_VERIFIED', 'RELEASE_FAILED', 'HANDLING_TIMEOUT', 'LEG_TIMEOUT',
  'MISSION_TIMEOUT', 'GRIPPER_LOCKED', 'TLM_OVERFLOW', 'ROUTE_INVALID', 'SENSOR_UNCALIBRATED',
  'CALIBRATING', 'CALIBRATED', 'CALIBRATION_FAILED',
])

/** Arduino 2 RX_STATE_LABELS (16x2 LCD, ≤ 16 characters). */
export const STATE_LABELS = Object.freeze([
  'IDLE', 'TO PICKUP', 'PICKING UP', 'PKG SECURED', 'TO DELIVERY', 'DELIVERING', 'DELIVERED', 'TO END',
  'COMPLETED', 'FAILED', 'ABORTED',
])

/** Arduino 2 RX_EVENT_LABELS. */
export const EVENT_LABELS = Object.freeze([
  'NONE', 'BOOT', 'START', 'START REFUSED', 'OPERATOR STOP', 'E-STOP', 'E-STOP RESET', 'E-STOP N/A',
  'OBSTACLE', 'PATH CLEAR', 'SENSOR FAULT', 'SENSOR OK', 'LINE LOST', 'LINE FOUND', 'LINE FAILED', 'JUNCTION',
  'MARKER', 'LINE END', 'JUNCTION MISSED', 'ROUTE MISMATCH', 'TURN FAILED', 'GRIP UNVERIFIED', 'GRIP VERIFIED',
  'GRIP EMPTY', 'PICKUP FAILED', 'RELEASE UNVERIF.', 'RELEASE VERIFIED', 'RELEASE FAILED', 'HANDLING TIMEOUT',
  'LEG TIMEOUT', 'MISSION TIMEOUT', 'GRIPPER LOCKED', 'TELEMETRY OVERFL', 'ROUTE INVALID', 'LDR UNCALIBRATED',
  'CALIBRATING', 'CALIBRATED', 'CALIB. FAILED',
])

/** Arduino 2 RX_ERROR_CODES (Diagnostics screen), indexed by PARSE. */
export const ERROR_CODES = Object.freeze(['OK', 'FORM', 'TYPE', 'NAME', 'RNGE', 'LONG', 'BYTE'])

export const STATE = freezeIndex(STATE_NAMES)
export const EVENT = freezeIndex(EVENT_NAMES)

/** Arduino 2 RxParseResult. */
export const PARSE = Object.freeze({
  OK: 0, MALFORMED: 1, UNKNOWN_TYPE: 2, UNKNOWN_NAME: 3, OUT_OF_RANGE: 4, TOO_LONG: 5, BAD_BYTE: 6,
})

/** Arduino 2 RxFrameType. */
export const FRAME = Object.freeze({ NONE: 0, STATE: 1, EVENT: 2, DATA: 3, HEARTBEAT: 4 })

/** Arduino 2 RxLinkStatus. */
export const LINK = Object.freeze({ WAITING: 0, OK: 1, LOST: 2 })
export const LINK_NAMES = Object.freeze(['WAIT', 'OK', 'LOST'])

/** Arduino 2 RxMissionPhase. */
export const PHASE = Object.freeze({
  IDLE: 0, PICKUP: 1, CARRYING: 2, DELIVERY: 3, RETURNING: 4, COMPLETED: 5, FAILED: 6, ABORTED: 7,
})

/** Arduino 2 RxScreen, and the names the dashboard shows for them. */
export const SCREEN = Object.freeze({ MAIN: 0, SENSORS: 1, MISSION: 2, EVENTS: 3, DIAG: 4 })
export const SCREEN_COUNT = 5
export const SCREEN_NAMES = Object.freeze(['Main', 'Sensors', 'Mission', 'Events', 'Diagnostics'])

/** Distance codes of the D: frame (Arduino 1 RobotController::distanceCm()). */
export const DISTANCE = Object.freeze({ NO_ECHO: -1, FAULT: -2 })

/** millis()-wrap-safe "at least ms have passed since `since`" (uint32 arithmetic, like Rx::elapsed). */
export function elapsedMs(now, since, ms) {
  return ((now - since) >>> 0) >= ms
}

/** millis()-wrap-safe age (Rx::age). */
export function ageMs(now, since) {
  return (now - since) >>> 0
}
