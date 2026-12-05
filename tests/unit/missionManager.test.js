import { describe, it, expect, vi } from 'vitest'
import { MissionManager, MISSION_STATUS as M } from '../../src/navigation/MissionManager.js'
import { Logger } from '../../src/utils/Logger.js'
import { DEFAULT_CONFIG } from '../../src/utils/Constants.js'

/** Stand-in navigation controller: the mission logic is tested here, physics in integration. */
function fakeNav() {
  return { status: 'IDLE', reason: null, navigateTo: vi.fn(function () { this.status = 'FOLLOWING'; return true }) }
}

describe('MissionManager', () => {
  it('runs legs in order with a dwell at intermediate stations', () => {
    const nav = fakeNav()
    const m = new MissionManager({ navigation: nav, logger: new Logger() })
    m.start(['START', 'PICKUP', 'DELIVERY'])
    expect(nav.navigateTo).toHaveBeenLastCalledWith('PICKUP')
    nav.status = 'ARRIVED'
    m.update(20, DEFAULT_CONFIG)
    expect(m.status).toBe(M.DWELLING)
    m.update(DEFAULT_CONFIG.navStationDwellMs, DEFAULT_CONFIG)
    expect(nav.navigateTo).toHaveBeenLastCalledWith('DELIVERY')
    expect(m.status).toBe(M.RUNNING)
    nav.status = 'ARRIVED'
    m.update(20, DEFAULT_CONFIG)
    expect(m.status).toBe(M.COMPLETE)
  })

  it('fails when a leg fails or is unreachable, and when the first leg cannot start', () => {
    const nav = fakeNav()
    const m = new MissionManager({ navigation: nav, logger: new Logger() })
    m.start(['START', 'PICKUP'])
    Object.assign(nav, { status: 'UNREACHABLE', reason: 'blocked' })
    m.update(20, DEFAULT_CONFIG)
    expect(m.status).toBe(M.FAILED)
    expect(m.snapshot.reason).toMatch(/blocked/)

    const nav2 = { ...fakeNav(), navigateTo: vi.fn(() => false), reason: 'not on track' }
    const m2 = new MissionManager({ navigation: nav2, logger: new Logger() })
    expect(m2.start(['START', 'END'])).toBe(false)
    expect(m2.status).toBe(M.FAILED)
  })

  it('aborts only a running mission and validates input', () => {
    const m = new MissionManager({ navigation: fakeNav(), logger: new Logger() })
    m.abort('nothing running')
    expect(m.status).toBe(M.IDLE)
    m.start(['A', 'B'])
    m.abort('E-stop')
    expect(m.status).toBe(M.ABORTED)
    expect(() => m.start(['A'])).toThrow(/two stations/)
  })
})
