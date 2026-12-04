import { describe, it, expect } from 'vitest'
import { rayBoxInterval, rayCircleInterval, boxesOverlap, circleBoxOverlap } from '../../src/simulation/geometry2d.js'

const box = (x, y, length, width, theta = 0) => ({ x, y, theta, length, width })
const out = new Float64Array(2)

describe('rayBoxInterval', () => {
  it('returns entry and exit distances for a box straight ahead', () => {
    expect(rayBoxInterval(0, 0, 1, 0, box(1, 0, 0.2, 0.4), out)).toBe(true)
    expect(out[0]).toBeCloseTo(0.9)
    expect(out[1]).toBeCloseTo(1.1)
  })

  it('misses boxes beside or behind the ray', () => {
    expect(rayBoxInterval(0, 0, 1, 0, box(1, 0.5, 0.2, 0.4), out)).toBe(false)
    expect(rayBoxInterval(0, 0, 1, 0, box(-1, 0, 0.2, 0.4), out)).toBe(false)
  })

  it('handles rotated boxes', () => {
    // 45°-rotated square of side 0.2*sqrt(2): its corner points at the origin side
    const b = box(1, 0, 0.2 * Math.SQRT2, 0.2 * Math.SQRT2, Math.PI / 4)
    expect(rayBoxInterval(0, 0, 1, 0, b, out)).toBe(true)
    expect(out[0]).toBeCloseTo(0.8)
  })

  it('reports a negative entry when the origin is inside the box', () => {
    expect(rayBoxInterval(1, 0, 1, 0, box(1, 0, 0.2, 0.2), out)).toBe(true)
    expect(out[0]).toBeLessThan(0)
  })
})

describe('rayCircleInterval', () => {
  it('hits a circle ahead and misses one beside', () => {
    expect(rayCircleInterval(0, 0, 0, 1, { x: 0, y: 2, radius: 0.5 }, out)).toBe(true)
    expect(out[0]).toBeCloseTo(1.5)
    expect(out[1]).toBeCloseTo(2.5)
    expect(rayCircleInterval(0, 0, 0, 1, { x: 1, y: 2, radius: 0.5 }, out)).toBe(false)
    expect(rayCircleInterval(0, 0, 0, 1, { x: 0, y: -2, radius: 0.5 }, out)).toBe(false)
  })
})

describe('overlap tests', () => {
  it('detects overlapping and separated oriented boxes (SAT)', () => {
    expect(boxesOverlap(box(0, 0, 1, 1), box(0.9, 0, 1, 1))).toBe(true)
    expect(boxesOverlap(box(0, 0, 1, 1), box(1.1, 0, 1, 1))).toBe(false)
    // Rotated: corner-to-corner gap that only a rotated axis separates
    expect(boxesOverlap(box(0, 0, 1, 1, Math.PI / 4), box(1.3, 0, 1, 1, Math.PI / 4))).toBe(true)
    expect(boxesOverlap(box(0, 0, 1, 1, Math.PI / 4), box(1.6, 0, 1, 1, Math.PI / 4))).toBe(false)
  })

  it('detects circle–box overlap', () => {
    expect(circleBoxOverlap({ x: 0.6, y: 0, radius: 0.15 }, box(0, 0, 1, 1))).toBe(true)
    expect(circleBoxOverlap({ x: 0.7, y: 0, radius: 0.15 }, box(0, 0, 1, 1))).toBe(false)
    expect(circleBoxOverlap({ x: 0.6, y: 0.6, radius: 0.15 }, box(0, 0, 1, 1))).toBe(true)
    expect(circleBoxOverlap({ x: 0.65, y: 0.65, radius: 0.15 }, box(0, 0, 1, 1))).toBe(false)
  })
})
