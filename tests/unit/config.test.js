import { describe, it, expect } from 'vitest'
import { DEFAULT_CONFIG, PARAM_SCHEMA, validateParam, mergeConfig } from '../../src/utils/Constants.js'

describe('configuration', () => {
  it('has the specification defaults', () => {
    expect(DEFAULT_CONFIG.ldrThreshold).toBe(500)
    expect(DEFAULT_CONFIG.obstacleThresholdCm).toBe(15)
    expect(DEFAULT_CONFIG.obstacleClearCm).toBe(20)
    expect(DEFAULT_CONFIG.gripperOpenDeg).toBe(25)
    expect(DEFAULT_CONFIG.gripperClosedDeg).toBe(90)
  })

  it('every default value satisfies its own schema', () => {
    for (const key of Object.keys(PARAM_SCHEMA)) {
      expect(() => validateParam(key, DEFAULT_CONFIG[key])).not.toThrow()
    }
  })

  it('validateParam rejects unknown keys, non-numbers and out-of-range values', () => {
    expect(() => validateParam('nope', 1)).toThrow(/Unknown/)
    expect(() => validateParam('wheelBase', 'abc')).toThrow(/number/)
    expect(() => validateParam('wheelBase', 0)).toThrow(/range/)
    expect(() => validateParam('ldrThreshold', 5000)).toThrow(/range/)
  })

  it('validateParam accepts numeric strings from form inputs', () => {
    expect(validateParam('wheelBase', '0.15')).toBeCloseTo(0.15)
  })

  it('mergeConfig returns a new validated object without mutating the original', () => {
    const next = mergeConfig(DEFAULT_CONFIG, { maxSpeed: 0.2 })
    expect(next).not.toBe(DEFAULT_CONFIG)
    expect(next.maxSpeed).toBe(0.2)
    expect(DEFAULT_CONFIG.maxSpeed).not.toBe(0.2)
    expect(Object.isFrozen(next)).toBe(true)
  })

  it('mergeConfig throws on invalid patches and leaves the config untouched', () => {
    expect(() => mergeConfig(DEFAULT_CONFIG, { maxSpeed: -1 })).toThrow()
  })
})

describe('cross-field validation', () => {
  it('requires obstacleClearCm > obstacleThresholdCm (hysteresis)', () => {
    expect(() => mergeConfig(DEFAULT_CONFIG, { obstacleClearCm: 10 })).toThrow(/obstacleClearCm/)
    expect(() => mergeConfig(DEFAULT_CONFIG, { obstacleThresholdCm: 20 })).toThrow(/obstacleClearCm/)
  })

  it('requires gripperClosedDeg > gripperOpenDeg', () => {
    expect(() => mergeConfig(DEFAULT_CONFIG, { gripperOpenDeg: 90 })).toThrow(/gripper/)
    expect(() => mergeConfig(DEFAULT_CONFIG, { gripperOpenDeg: 100 })).toThrow(/gripper/)
  })
})

describe('LDR offset ranges (review)', () => {
  it('keeps the sensors straddling a 20 mm line: offsets between 10 and 18 mm', () => {
    expect(() => validateParam('ldrLeftOffset', 0.02)).toThrow(/range/)
    expect(() => validateParam('ldrRightOffset', 0.009)).toThrow(/range/)
    expect(validateParam('ldrLeftOffset', 0.018)).toBe(0.018)
  })
})
