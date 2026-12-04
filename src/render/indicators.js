/**
 * Colour logic for the robot's visual indicators (pure functions, unit-tested).
 */
export const LED_COLORS = Object.freeze({
  paused: 0xffb300, // amber
  idle: 0x2979ff, // blue: manual, stationary
  manualMoving: 0x00b0ff, // light blue: manual, moving
  following: 0x00e676, // green: autonomous line following
  searching: 0xff9100, // orange: line lost, searching
  failed: 0xff1744, // red: search failed
  atMarker: 0xd500f9, // magenta: stopped at the delivery marker
  obstacle: 0xffab00, // amber: obstacle stop (any control source)
  fault: 0xaa00ff, // violet: ultrasonic sensor fault
  emergency: 0xff0000, // blinking red: emergency stop latched
  off: 0x220000,
})

export const CONE_COLORS = Object.freeze({
  clear: 0x29b6f6,
  obstacle: 0xffab00,
  fault: 0xaa00ff,
  emergency: 0xff1744,
})

const BLINK_PERIOD_S = 0.6

/** Ultrasonic cone colour for the overall safety state. */
export function coneColor(safetyState) {
  if (safetyState === 'EMERGENCY_STOP') return CONE_COLORS.emergency
  if (safetyState === 'OBSTACLE_STOP') return CONE_COLORS.obstacle
  if (safetyState === 'CLEAR') return CONE_COLORS.clear
  return CONE_COLORS.fault // SENSOR_FAULT / INITIALIZING: no confirmed reading
}

export const SPOT_COLORS = Object.freeze({
  black: 0xff1744, // reading below threshold
  near: 0xffc400, // white, but the line is in the field of view (analog dip)
  white: 0x00e676,
  idle: 0x9e9e9e, // no reading yet
})

/**
 * Status LED colour. Priority: emergency stop (blinking, even while paused) > paused >
 * sensor fault > obstacle stop > follower state > manual motion.
 */
export function statusLedColor({ paused, mode, followerStatus, moving, safetyState = 'CLEAR', time = 0 }) {
  if (safetyState === 'EMERGENCY_STOP') {
    return (time % BLINK_PERIOD_S) < BLINK_PERIOD_S / 2 ? LED_COLORS.emergency : LED_COLORS.off
  }
  if (paused) return LED_COLORS.paused
  if (safetyState === 'SENSOR_FAULT') return LED_COLORS.fault
  if (safetyState === 'OBSTACLE_STOP') return LED_COLORS.obstacle
  if (mode === 'AUTONOMOUS') {
    if (followerStatus === 'SEARCHING') return LED_COLORS.searching
    if (followerStatus === 'FAILED') return LED_COLORS.failed
    if (followerStatus === 'AT_MARKER') return LED_COLORS.atMarker
    return LED_COLORS.following
  }
  return moving ? LED_COLORS.manualMoving : LED_COLORS.idle
}

/** Ground-spot colour for one LDR reading. */
export function ldrSpotColor(sensor, presenceLevel) {
  if (!sensor) return SPOT_COLORS.idle
  if (sensor.black) return SPOT_COLORS.black
  return sensor.raw < presenceLevel ? SPOT_COLORS.near : SPOT_COLORS.white
}
