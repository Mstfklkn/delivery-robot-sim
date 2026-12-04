import { describe, it, expect } from 'vitest'
import { statusLedColor, ldrSpotColor, coneColor, LED_COLORS, SPOT_COLORS, CONE_COLORS } from '../../src/render/indicators.js'

describe('statusLedColor', () => {
  const base = { paused: false, mode: 'MANUAL', followerStatus: 'DISABLED', moving: false }

  it('shows paused above everything else', () => {
    expect(statusLedColor({ ...base, paused: true, mode: 'AUTONOMOUS' })).toBe(LED_COLORS.paused)
  })

  it('distinguishes manual idle and moving', () => {
    expect(statusLedColor(base)).toBe(LED_COLORS.idle)
    expect(statusLedColor({ ...base, moving: true })).toBe(LED_COLORS.manualMoving)
  })

  it('reflects the autonomous follower state', () => {
    const auto = { ...base, mode: 'AUTONOMOUS' }
    expect(statusLedColor({ ...auto, followerStatus: 'FOLLOWING' })).toBe(LED_COLORS.following)
    expect(statusLedColor({ ...auto, followerStatus: 'SEARCHING' })).toBe(LED_COLORS.searching)
    expect(statusLedColor({ ...auto, followerStatus: 'FAILED' })).toBe(LED_COLORS.failed)
    expect(statusLedColor({ ...auto, followerStatus: 'AT_MARKER' })).toBe(LED_COLORS.atMarker)
  })
})

describe('ldrSpotColor', () => {
  it('colours black, near-line and white readings differently', () => {
    expect(ldrSpotColor(null, 870)).toBe(SPOT_COLORS.idle)
    expect(ldrSpotColor({ raw: 100, black: true }, 870)).toBe(SPOT_COLORS.black)
    expect(ldrSpotColor({ raw: 760, black: false }, 870)).toBe(SPOT_COLORS.near)
    expect(ldrSpotColor({ raw: 920, black: false }, 870)).toBe(SPOT_COLORS.white)
  })
})

describe('safety indicators (Phase 3)', () => {

  it('LED: emergency stop blinks red/off and outranks everything; obstacle wait is amber', () => {
    const base = { paused: false, mode: 'AUTONOMOUS', followerStatus: 'FOLLOWING', moving: true }
    expect(statusLedColor({ ...base, safetyState: 'EMERGENCY_STOP', time: 0.1 })).toBe(LED_COLORS.emergency)
    expect(statusLedColor({ ...base, safetyState: 'EMERGENCY_STOP', time: 0.4 })).toBe(LED_COLORS.off)
    expect(statusLedColor({ ...base, paused: true, safetyState: 'EMERGENCY_STOP', time: 0.1 })).toBe(LED_COLORS.emergency)
    expect(statusLedColor({ ...base, followerStatus: 'OBSTACLE_WAIT', safetyState: 'OBSTACLE_STOP' })).toBe(LED_COLORS.obstacle)
    expect(statusLedColor({ ...base, mode: 'MANUAL', safetyState: 'OBSTACLE_STOP' })).toBe(LED_COLORS.obstacle)
    expect(statusLedColor({ ...base, safetyState: 'SENSOR_FAULT' })).toBe(LED_COLORS.fault)
  })

  it('cone colour follows the safety state', () => {
    expect(coneColor('CLEAR')).toBe(CONE_COLORS.clear)
    expect(coneColor('OBSTACLE_STOP')).toBe(CONE_COLORS.obstacle)
    expect(coneColor('SENSOR_FAULT')).toBe(CONE_COLORS.fault)
    expect(coneColor('EMERGENCY_STOP')).toBe(CONE_COLORS.emergency)
    expect(coneColor('INITIALIZING')).toBe(CONE_COLORS.fault)
  })
})
