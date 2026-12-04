import { describe, it, expect } from 'vitest'
import { statusLedColor, ldrSpotColor, LED_COLORS, SPOT_COLORS } from '../../src/render/indicators.js'

describe('statusLedColor', () => {
  const base = { paused: false, mode: 'MANUAL', followerStatus: 'DISABLED', moving: false }

  it('shows paused above everything else', () => {
    expect(statusLedColor({ ...base, paused: true, mode: 'AUTO' })).toBe(LED_COLORS.paused)
  })

  it('distinguishes manual idle and moving', () => {
    expect(statusLedColor(base)).toBe(LED_COLORS.idle)
    expect(statusLedColor({ ...base, moving: true })).toBe(LED_COLORS.manualMoving)
  })

  it('reflects the autonomous follower state', () => {
    const auto = { ...base, mode: 'AUTO' }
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
