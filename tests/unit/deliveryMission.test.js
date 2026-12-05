import { describe, it, expect, vi } from 'vitest'
import {
  DeliveryMissionManager, MISSION_STATE as S, MISSION_TRANSITIONS, PROGRESS_STEPS,
} from '../../src/packages/DeliveryMission.js'
import { MISSION_STATUS as M } from '../../src/navigation/MissionManager.js'
import { PICKUP_PHASE } from '../../src/packages/PickupController.js'
import { DELIVERY_PHASE } from '../../src/packages/DeliveryController.js'
import { Logger } from '../../src/utils/Logger.js'
import { DEFAULT_CONFIG } from '../../src/utils/Constants.js'

/**
 * Stand-ins for navigation and the package system: the state machine is tested here; the
 * physical behaviour (driving, grasping, releasing) in tests/integration/delivery*.test.js.
 */
function setup({ carrying = false, valid = true } = {}) {
  const nav = {
    status: 'IDLE', reason: null,
    navigateTo: vi.fn(function () { this.status = 'FOLLOWING'; return true }),
    localise: () => ({ nodeId: 'START' }),
  }
  const pickup = { phase: PICKUP_PHASE.IDLE, reason: null, start: vi.fn(() => true), update: vi.fn(() => ({ left: 40, right: 40 })) }
  const delivery = { phase: DELIVERY_PHASE.IDLE, reason: null, start: vi.fn(() => true), update: vi.fn(() => ({ left: -40, right: -40 })) }
  const handling = {
    pickup, delivery,
    validateJob: vi.fn((job) => (valid
      ? { ok: true, carrying, job: { packageId: job.packageId, pickup: 'PICKUP', destination: job.destination ?? 'DELIVERY', end: 'END' } }
      : { ok: false, reason: 'package PKG-9 does not exist' })),
    prepareLeg: vi.fn(),
    abortHandling: vi.fn(),
  }
  const m = new DeliveryMissionManager({ navigation: nav, logger: new Logger(), handling })
  const tick = (ms = 20) => m.update(ms, DEFAULT_CONFIG)
  return { m, nav, pickup, delivery, handling, tick }
}

describe('DeliveryMissionManager state machine', () => {
  it('defines transitions for every state; terminal states only lead back to IDLE', () => {
    expect(Object.keys(MISSION_TRANSITIONS).sort()).toEqual(Object.values(S).sort())
    for (const end of [S.COMPLETED, S.FAILED, S.ABORTED]) expect(MISSION_TRANSITIONS[end]).toEqual([S.IDLE])
    expect(PROGRESS_STEPS).toEqual(['START', 'PICKUP', 'GRAB', 'TRANSPORT', 'DELIVERY', 'RELEASE', 'END'])
  })

  it('runs START → PICKUP → (grab) → DELIVERY → (release) → END through every explicit state', () => {
    const { m, nav, pickup, delivery, handling, tick } = setup()
    expect(m.startDelivery({ packageId: 'PKG-1' })).toBe(true)
    expect(m.state).toBe(S.NAVIGATING_TO_PICKUP)
    expect(m.status).toBe(M.RUNNING)
    expect(m.stations).toEqual(['START', 'PICKUP', 'DELIVERY', 'END'])
    expect(handling.prepareLeg).toHaveBeenLastCalledWith(nav, { target: 'PICKUP', collect: 'PKG-1' })
    expect(m.taskCommand(20, DEFAULT_CONFIG)).toBeNull() // navigation drives

    nav.status = 'ARRIVED'
    tick()
    expect(m.state).toBe(S.PICKUP_IN_PROGRESS)
    expect(pickup.start).toHaveBeenCalledWith('PKG-1', 'PICKUP', DEFAULT_CONFIG)
    expect(m.taskCommand(20, DEFAULT_CONFIG)).toMatchObject({ left: 40, right: 40 })
    pickup.phase = PICKUP_PHASE.SECURED
    tick()
    expect(m.state).toBe(S.PACKAGE_SECURED)
    expect(m.taskCommand(20, DEFAULT_CONFIG)).toMatchObject({ left: 0, right: 0 })
    tick(600)
    expect(m.state).toBe(S.NAVIGATING_TO_DELIVERY)
    expect(nav.navigateTo).toHaveBeenLastCalledWith('DELIVERY')
    expect(handling.prepareLeg).toHaveBeenLastCalledWith(nav, { target: 'DELIVERY', collect: null })

    nav.status = 'ARRIVED'
    tick()
    expect(m.state).toBe(S.DELIVERY_IN_PROGRESS)
    expect(delivery.start).toHaveBeenCalledWith('PKG-1', 'DELIVERY')
    expect(m.taskCommand(20, DEFAULT_CONFIG)).toMatchObject({ left: -40 })
    delivery.phase = DELIVERY_PHASE.DONE
    tick()
    expect(m.state).toBe(S.DELIVERY_CONFIRMED)
    tick(600)
    expect(m.state).toBe(S.NAVIGATING_TO_END)
    nav.status = 'ARRIVED'
    tick()
    expect(m.state).toBe(S.COMPLETED)
    expect(m.status).toBe(M.COMPLETE)
    expect(m.snapshot.progress).toBe(7)
    expect(m.history.map((h) => h.to)).toEqual([
      S.NAVIGATING_TO_PICKUP, S.PICKUP_IN_PROGRESS, S.PACKAGE_SECURED, S.NAVIGATING_TO_DELIVERY,
      S.DELIVERY_IN_PROGRESS, S.DELIVERY_CONFIRMED, S.NAVIGATING_TO_END, S.COMPLETED,
    ])
  })

  it('starts at NAVIGATING_TO_DELIVERY when the package is already on board', () => {
    const { m } = setup({ carrying: true })
    m.startDelivery({ packageId: 'PKG-1' })
    expect(m.state).toBe(S.NAVIGATING_TO_DELIVERY)
    expect(m.stations).toEqual(['START', 'DELIVERY', 'END'])
  })

  it('completes right after the release when the destination is the end station', () => {
    const { m, nav, pickup, delivery, tick } = setup()
    m.startDelivery({ packageId: 'PKG-1', destination: 'END' })
    expect(m.stations).toEqual(['START', 'PICKUP', 'END'])
    nav.status = 'ARRIVED'
    tick()
    pickup.phase = PICKUP_PHASE.SECURED
    tick()
    tick(600)
    nav.status = 'ARRIVED'
    tick()
    delivery.phase = DELIVERY_PHASE.DONE
    tick()
    tick(600)
    expect(m.state).toBe(S.COMPLETED)
  })

  it('refuses invalid jobs without changing state', () => {
    const { m, nav } = setup({ valid: false })
    expect(m.startDelivery({ packageId: 'PKG-9' })).toBe(false)
    expect(m.state).toBe(S.IDLE)
    expect(m.reason).toMatch(/does not exist/)
    expect(nav.navigateTo).not.toHaveBeenCalled()
  })

  it('fails on navigation, pickup or delivery failure', () => {
    const nav1 = setup()
    nav1.m.startDelivery({ packageId: 'PKG-1' })
    Object.assign(nav1.nav, { status: 'UNREACHABLE', reason: 'blocked' })
    nav1.tick()
    expect(nav1.m.state).toBe(S.FAILED)
    expect(nav1.m.status).toBe(M.FAILED)

    const pick = setup()
    pick.m.startDelivery({ packageId: 'PKG-1' })
    pick.nav.status = 'ARRIVED'
    pick.tick()
    Object.assign(pick.pickup, { phase: PICKUP_PHASE.FAILED, reason: 'pickup failed after 3 attempt(s)' })
    pick.tick()
    expect(pick.m.state).toBe(S.FAILED)
    expect(pick.m.reason).toMatch(/3 attempt/)

    const refused = setup()
    refused.pickup.start = vi.fn(() => false)
    refused.pickup.reason = 'already carrying PKG-2'
    refused.m.startDelivery({ packageId: 'PKG-1' })
    refused.nav.status = 'ARRIVED'
    refused.tick()
    expect(refused.m.state).toBe(S.FAILED)

    const drop = setup({ carrying: true })
    drop.m.startDelivery({ packageId: 'PKG-1' })
    drop.nav.status = 'ARRIVED'
    drop.tick()
    Object.assign(drop.delivery, { phase: DELIVERY_PHASE.FAILED, reason: 'would land outside' })
    drop.tick()
    expect(drop.m.state).toBe(S.FAILED)
  })

  it('aborts handling, never resumes, and resets to IDLE', () => {
    const { m, nav, handling, tick } = setup()
    m.startDelivery({ packageId: 'PKG-1' })
    nav.status = 'ARRIVED'
    tick()
    m.abort('E-stop')
    expect(m.state).toBe(S.ABORTED)
    expect(m.status).toBe(M.ABORTED)
    expect(handling.abortHandling).toHaveBeenCalledWith('E-stop')
    tick(5000)
    expect(m.state).toBe(S.ABORTED)
    expect(() => m.setState(S.NAVIGATING_TO_END)).toThrow(/invalid transition ABORTED → NAVIGATING_TO_END/)
    m.reset()
    expect(m.state).toBe(S.IDLE)
    expect(m.job).toBeNull()
  })

  it('still runs Phase 4 station tours without a job', () => {
    const { m, nav, tick } = setup()
    m.start(['START', 'PICKUP'])
    expect(nav.navigateTo).toHaveBeenLastCalledWith('PICKUP')
    nav.status = 'ARRIVED'
    tick()
    expect(m.status).toBe(M.COMPLETE)
    expect(m.state).toBe(S.IDLE)
    expect(m.taskCommand(20, DEFAULT_CONFIG)).toBeNull()
  })
})
