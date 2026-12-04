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
})

export const SPOT_COLORS = Object.freeze({
  black: 0xff1744, // reading below threshold
  near: 0xffc400, // white, but the line is in the field of view (analog dip)
  white: 0x00e676,
  idle: 0x9e9e9e, // no reading yet
})

/** Status LED colour for the current robot/controller situation. */
export function statusLedColor({ paused, mode, followerStatus, moving }) {
  if (paused) return LED_COLORS.paused
  if (mode === 'AUTO') {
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
