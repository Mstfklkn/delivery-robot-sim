import { describe, it, expect } from 'vitest'
import { formatNumber, formatSigned, formatSimTime } from '../../src/ui/format.js'

describe('format helpers', () => {
  it('formatNumber fixes digits, hides -0 and handles invalid values', () => {
    expect(formatNumber(1.23456, 2)).toBe('1.23')
    expect(formatNumber(-0.0001, 2)).toBe('0.00')
    expect(formatNumber(NaN)).toBe('—')
    expect(formatNumber(undefined)).toBe('—')
  })

  it('formatSigned prefixes positive values', () => {
    expect(formatSigned(0.5, 1)).toBe('+0.5')
    expect(formatSigned(-0.5, 1)).toBe('-0.5')
    expect(formatSigned(0.001, 1)).toBe('0.0')
  })

  it('formatSimTime renders mm:ss.s', () => {
    expect(formatSimTime(0)).toBe('00:00.0')
    expect(formatSimTime(65.25)).toBe('01:05.3')
    expect(formatSimTime(-1)).toBe('00:00.0')
  })
})
