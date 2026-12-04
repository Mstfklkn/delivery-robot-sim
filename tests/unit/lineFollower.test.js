import { describe, it, expect } from 'vitest'
import { LineFollower, FOLLOWER_STATUS as S, isLineInView } from '../../src/robot/LineFollower.js'
import { DEFAULT_CONFIG, mergeConfig, LDR_MODEL } from '../../src/utils/Constants.js'

// Unit tests use synthetic readings; real sensor/track interaction is covered in integration tests.
const WHITE = LDR_MODEL.whiteAdc
const BLACK = LDR_MODEL.blackAdc
const NEAR = 820 // straddling the line: white but below the presence level
const cfg = DEFAULT_CONFIG
const reading = (leftRaw, rightRaw) => ({
  left: { raw: leftRaw, black: leftRaw < cfg.ldrThreshold },
  right: { raw: rightRaw, black: rightRaw < cfg.ldrThreshold },
})
const DT = 0.02

function started(mode = 'SIMPLE') {
  const f = new LineFollower()
  f.start(mode)
  return f
}

describe('LineFollower (SIMPLE mode)', () => {
  it('outputs zero and stays DISABLED until started', () => {
    const f = new LineFollower()
    expect(f.update(reading(NEAR, NEAR), cfg, DT)).toMatchObject({ left: 0, right: 0 })
    expect(f.status).toBe(S.DISABLED)
  })

  it('drives straight at base speed while the line is between the sensors', () => {
    const out = started().update(reading(NEAR, NEAR), cfg, DT)
    expect(out.left).toBe(cfg.lineBasePwm)
    expect(out.right).toBe(cfg.lineBasePwm)
    expect(out.error).toBe(0)
    expect(out.lineDetected).toBe(true)
  })

  it('corrects left when the left sensor sees black (right wheel faster)', () => {
    const out = started().update(reading(BLACK, WHITE), cfg, DT)
    expect(out.right).toBeGreaterThan(out.left)
    expect(out.right - out.left).toBe(2 * cfg.lineSteerPwm)
    expect(out.error).toBe(1)
  })

  it('corrects right when the right sensor sees black (left wheel faster)', () => {
    const out = started().update(reading(WHITE, BLACK), cfg, DT)
    expect(out.left).toBeGreaterThan(out.right)
    expect(out.error).toBe(-1)
  })

  it('keeps the steering differential when the faster wheel saturates', () => {
    const strong = mergeConfig(cfg, { lineBasePwm: 220, lineSteerPwm: 100 })
    const out = started().update(reading(BLACK, WHITE), strong, DT)
    expect(out.right).toBe(255)
    expect(out.right - out.left).toBe(200)
  })

  it('drives straight over both-black (intersection or marker)', () => {
    const out = started().update(reading(BLACK, BLACK), cfg, DT)
    expect(out.left).toBe(out.right)
  })
})

describe('LineFollower line loss and recovery', () => {
  it('coasts straight during the line-loss grace period', () => {
    const f = started()
    f.update(reading(BLACK, WHITE), cfg, DT) // line last seen on the left
    const out = f.update(reading(WHITE, WHITE), cfg, DT)
    expect(out.lineDetected).toBe(false)
    expect(f.status).toBe(S.FOLLOWING)
    expect(out.left).toBe(out.right)
  })

  it('declares the line lost after lineLossMs and pivots toward the side it was last seen', () => {
    const f = started()
    f.update(reading(BLACK, WHITE), cfg, DT)
    let out
    for (let t = 0; t <= cfg.lineLossMs / 1000 + DT; t += DT) out = f.update(reading(WHITE, WHITE), cfg, DT)
    expect(f.status).toBe(S.SEARCHING)
    expect(out.left).toBe(-cfg.lineSearchPwm)
    expect(out.right).toBe(cfg.lineSearchPwm)
  })

  it('searches to the right when the line was last seen on the right', () => {
    const f = started()
    f.update(reading(WHITE, NEAR), cfg, DT) // right darker => line to the right
    let out
    for (let t = 0; t <= cfg.lineLossMs / 1000 + DT; t += DT) out = f.update(reading(WHITE, WHITE), cfg, DT)
    expect(out.left).toBe(cfg.lineSearchPwm)
    expect(out.right).toBe(-cfg.lineSearchPwm)
  })

  it('recovers to FOLLOWING when the line is found again', () => {
    const f = started()
    for (let t = 0; t <= 1; t += DT) f.update(reading(WHITE, WHITE), cfg, DT)
    expect(f.status).toBe(S.SEARCHING)
    f.update(reading(NEAR, WHITE), cfg, DT)
    expect(f.status).toBe(S.FOLLOWING)
    expect(f.events.at(-1)).toBe('LINE_REACQUIRED')
  })

  it('gives up (FAILED, motors stopped) after the search timeout', () => {
    const f = started()
    let out
    const total = (cfg.lineLossMs + cfg.lineSearchTimeoutMs) / 1000 + 0.1
    for (let t = 0; t <= total; t += DT) out = f.update(reading(WHITE, WHITE), cfg, DT)
    expect(f.status).toBe(S.FAILED)
    expect(out).toMatchObject({ left: 0, right: 0 })
  })

  it('records LINE_LOST once per loss', () => {
    const f = started()
    for (let t = 0; t <= 1; t += DT) f.update(reading(WHITE, WHITE), cfg, DT)
    expect(f.events.filter((e) => e === 'LINE_LOST')).toHaveLength(1)
  })
})

describe('LineFollower holding and modes', () => {
  it('holds still at a marker until restarted', () => {
    const f = started()
    f.holdAtMarker()
    expect(f.status).toBe(S.AT_MARKER)
    expect(f.update(reading(BLACK, BLACK), cfg, DT)).toMatchObject({ left: 0, right: 0 })
    f.start('SIMPLE')
    expect(f.status).toBe(S.FOLLOWING)
  })

  it('rejects unknown controller modes', () => {
    expect(() => new LineFollower().start('FUZZY')).toThrow(/mode/)
  })

  it('PID mode: proportional analog error steers toward the darker sensor', () => {
    const f = started('PID')
    const out = f.update(reading(400, WHITE), mergeConfig(cfg, { pidKi: 0, pidKd: 0 }), DT)
    const expectedError = (WHITE - 400) / (WHITE - BLACK)
    expect(out.error).toBeCloseTo(expectedError)
    expect(out.right - out.left).toBeCloseTo(2 * cfg.pidKp * expectedError, 0)
  })

  it('PID mode: integral term accumulates and derivative reacts to change', () => {
    const iCfg = mergeConfig(cfg, { pidKp: 0, pidKi: 100, pidKd: 0 })
    const f = started('PID')
    const a = f.update(reading(600, WHITE), iCfg, DT)
    const b = f.update(reading(600, WHITE), iCfg, DT)
    expect(b.right - b.left).toBeGreaterThan(a.right - a.left)

    const dCfg = mergeConfig(cfg, { pidKp: 0, pidKi: 0, pidKd: 10 })
    const g = started('PID')
    g.update(reading(NEAR, NEAR), dCfg, DT)
    const c = g.update(reading(500, WHITE), dCfg, DT) // error jumps => derivative kick
    expect(c.right - c.left).toBeGreaterThan(0)
  })

  it('stop() disables the follower and clears controller state', () => {
    const f = started('PID')
    f.update(reading(400, WHITE), cfg, DT)
    f.stop()
    expect(f.status).toBe(S.DISABLED)
    expect(f.integral).toBe(0)
  })
})

describe('isLineInView', () => {
  const r = (l, rr, noise = 0) => [reading(l, rr), mergeConfig(cfg, { ldrNoise: noise })]

  it('sees the line when straddling it (both dip, both WHITE)', () => {
    expect(isLineInView(...r(760, 760))).toBe(true)
  })

  it('sees the line when one sensor is partly over it (contrast)', () => {
    expect(isLineInView(...r(903, 557))).toBe(true)
    expect(isLineInView(...r(851, 661))).toBe(true)
  })

  it('sees the line when any sensor reads black (including a marker)', () => {
    expect(isLineInView(...r(90, 90))).toBe(true)
  })

  it('does not see a line on plain white', () => {
    expect(isLineInView(...r(920, 920))).toBe(false)
  })

  it('does not mistake uniform grey concrete (off the mat) for the line', () => {
    expect(isLineInView(...r(547, 547))).toBe(false)
    expect(isLineInView(...r(560, 530, 20))).toBe(false) // noisy concrete
  })
})

describe('LineFollower safety holds and transitions (Phase 3)', () => {
  it('holds in OBSTACLE_WAIT with zero output and resumes the previous state', () => {
    const f = started()
    f.update(reading(NEAR, NEAR), cfg, DT)
    f.holdForSafety('OBSTACLE_STOP')
    expect(f.status).toBe(S.OBSTACLE_WAIT)
    expect(f.update(reading(NEAR, NEAR), cfg, DT)).toMatchObject({ left: 0, right: 0 })
    f.resumeFromSafety()
    expect(f.status).toBe(S.FOLLOWING)
  })

  it('preserves SEARCHING context across a hold and does not advance the search timer', () => {
    const f = started()
    for (let t = 0; t <= 0.4; t += DT) f.update(reading(WHITE, WHITE), cfg, DT)
    expect(f.status).toBe(S.SEARCHING)
    const searched = f.searchMs
    f.holdForSafety('SENSOR_FAULT')
    expect(f.status).toBe(S.SENSOR_FAULT)
    for (let t = 0; t < 10; t += DT) f.update(reading(WHITE, WHITE), cfg, DT)
    expect(f.searchMs).toBe(searched)
    f.holdForSafety('OBSTACLE_STOP') // switching hold kind keeps the context
    f.resumeFromSafety()
    expect(f.status).toBe(S.SEARCHING)
  })

  it('rejects unsafe transitions', () => {
    const f = new LineFollower()
    expect(() => f.holdForSafety('OBSTACLE_STOP')).toThrow(/transition/) // not running
    const g = started()
    g.holdForSafety('OBSTACLE_STOP')
    expect(() => g.holdAtMarker()).toThrow(/transition/) // no marker while waiting
    expect(() => new LineFollower().resumeFromSafety()).toThrow(/transition/)
  })

  it('exposes the transition table for documentation and tests', async () => {
    const { FOLLOWER_TRANSITIONS } = await import('../../src/robot/LineFollower.js')
    expect(FOLLOWER_TRANSITIONS.OBSTACLE_WAIT).toEqual(expect.arrayContaining(['FOLLOWING', 'SEARCHING', 'DISABLED']))
    expect(FOLLOWER_TRANSITIONS.FAILED).toEqual(['DISABLED'])
    expect(FOLLOWER_TRANSITIONS.AT_MARKER).not.toContain('OBSTACLE_WAIT')
  })
})
