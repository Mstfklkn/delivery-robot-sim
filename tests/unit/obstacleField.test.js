import { describe, it, expect } from 'vitest'
import { ObstacleField } from '../../src/environment/ObstacleField.js'
import { DEFAULT_OBSTACLES, DEFAULT_ROUTE } from '../../src/environment/routes.js'
import { buildTrack } from '../../src/environment/TrackGeometry.js'

const crate = { id: 'crate', type: 'box', x: 1, y: 0, length: 0.2, width: 0.3, height: 0.3 }
const post = { id: 'post', type: 'cylinder', x: 0, y: 1, radius: 0.05, height: 0.5 }
// Horizontal ray at z = 0.08 with a 15° cone (tan ≈ 0.268)
const Z = 0.08
const TAN = Math.tan((15 * Math.PI) / 180)

describe('ObstacleField raycast', () => {
  it('returns the nearest obstacle along a ray', () => {
    const field = new ObstacleField([crate, { ...crate, id: 'far', x: 1.5 }])
    expect(field.raycast(0, 0, 1, 0, 3, Z, TAN)).toBeCloseTo(0.9)
    expect(field.lastHitId).toBe('crate')
  })

  it('returns Infinity beyond the range or when nothing is hit', () => {
    const field = new ObstacleField([crate])
    expect(field.raycast(0, 0, 1, 0, 0.5, Z, TAN)).toBe(Infinity)
    expect(field.raycast(0, 0, -1, 0, 3, Z, TAN)).toBe(Infinity)
    expect(field.lastHitId).toBeNull()
  })

  it('hits cylinders', () => {
    const field = new ObstacleField([post])
    expect(field.raycast(0, 0, 0, 1, 3, Z, TAN)).toBeCloseTo(0.95)
  })

  it('ignores obstacles that are too low for the cone near the sensor, but sees their top further away', () => {
    // 3 cm tall slab: the cone's lower edge reaches 3 cm at (0.08-0.03)/tan15 ≈ 0.187 m
    const slab = { id: 'slab', type: 'box', x: 0.5, y: 0, length: 0.6, width: 0.3, height: 0.03 }
    const field = new ObstacleField([slab])
    expect(field.raycast(0, 0, 1, 0, 3, Z, TAN)).toBeCloseTo(0.2) // entry face is beyond 0.187
    const near = new ObstacleField([{ ...slab, x: 0.3, length: 0.1 }]) // spans 0.25–0.35
    expect(near.raycast(0, 0, 1, 0, 3, Z, TAN)).toBeCloseTo(0.25)
    const tooShort = new ObstacleField([{ ...slab, x: 0.1, length: 0.1 }]) // spans 0.05–0.15 < 0.187
    expect(tooShort.raycast(0, 0, 1, 0, 3, Z, TAN)).toBe(Infinity)
  })

  it('does not detect invisible (disabled) obstacles', () => {
    const field = new ObstacleField([{ ...crate, visible: false }])
    expect(field.raycast(0, 0, 1, 0, 3, Z, TAN)).toBe(Infinity)
    field.setVisible('crate', true)
    expect(field.raycast(0, 0, 1, 0, 3, Z, TAN)).toBeCloseTo(0.9)
  })
})

describe('ObstacleField management', () => {
  it('adds and removes obstacles, validating definitions', () => {
    const field = new ObstacleField([])
    const id = field.add({ type: 'box', x: 0, y: 0, length: 0.2, width: 0.2, height: 0.2 })
    expect(field.get(id)).toBeDefined()
    expect(field.remove(id)).toBe(true)
    expect(field.get(id)).toBeUndefined()
    expect(() => field.add({ type: 'blob', x: 0, y: 0 })).toThrow(/type/)
    expect(() => field.add({ type: 'box', x: 0, y: NaN, length: 0.2, width: 0.2, height: 0.2 })).toThrow(/finite/)
    expect(() => field.add({ type: 'cylinder', x: 0, y: 0, radius: -1, height: 0.2 })).toThrow(/radius/)
    expect(() => new ObstacleField([crate, crate])).toThrow(/duplicate/i)
  })

  it('reports footprint overlap with the robot rectangle', () => {
    const field = new ObstacleField([crate])
    const footprint = { front: 0.2, rear: 0.1, halfWidth: 0.08 }
    expect(field.overlapsFootprint({ x: 0.75, y: 0, theta: 0 }, footprint)).toBe('crate')
    expect(field.overlapsFootprint({ x: 0.6, y: 0, theta: 0 }, footprint)).toBeNull()
    expect(field.overlapsFootprint({ x: 0.6, y: 0, theta: Math.PI }, footprint)).toBeNull()
  })
})

describe('ObstacleField moving obstacles', () => {
  const cart = {
    id: 'cart', type: 'box', x: 0, y: 0, length: 0.2, width: 0.2, height: 0.3,
    motion: { path: [{ x: 0, y: 0 }, { x: 1, y: 0 }], speed: 0.5, pauseMs: 1000 },
  }

  it('moves back and forth along its path, pausing at each end', () => {
    const field = new ObstacleField([cart])
    field.update(1)
    expect(field.get('cart').x).toBeCloseTo(0.5)
    field.update(1)
    expect(field.get('cart').x).toBeCloseTo(1)
    field.update(0.5) // pausing
    expect(field.get('cart').x).toBeCloseTo(1)
    field.update(0.5 + 1) // pause over, 1 s back toward the start
    expect(field.get('cart').x).toBeCloseTo(0.5)
  })

  it('waits instead of moving into a blocked position', () => {
    const field = new ObstacleField([cart])
    field.update(1, (shape) => shape.x > 0.3)
    expect(field.get('cart').x).toBeCloseTo(0)
    expect(field.get('cart').waiting).toBe(true)
    field.update(1, () => false)
    expect(field.get('cart').x).toBeCloseTo(0.5)
  })

  it('is detected by the raycast at its current position', () => {
    const field = new ObstacleField([{ ...cart, motion: { ...cart.motion, path: [{ x: 1, y: -1 }, { x: 1, y: 1 }] } }])
    field.get('cart') // starts at the first path point (y = -1)
    expect(field.raycast(0, 0, 1, 0, 3, Z, TAN)).toBe(Infinity)
    field.update(2) // y = 0, right in front
    expect(field.raycast(0, 0, 1, 0, 3, Z, TAN)).toBeCloseTo(0.9)
  })
})

describe('DEFAULT_OBSTACLES', () => {
  const track = buildTrack(DEFAULT_ROUTE)
  const field = new ObstacleField(DEFAULT_OBSTACLES)

  it('keeps static obstacles at least 0.2 m clear of the track', () => {
    for (const o of field.obstacles.filter((ob) => !ob.motion)) {
      const pts = o.type === 'box'
        ? [[-1, -1], [-1, 1], [1, -1], [1, 1], [0, 0]].map(([a, b]) => {
          const lx = (a * o.length) / 2
          const ly = (b * o.width) / 2
          return [o.x + lx * Math.cos(o.theta) - ly * Math.sin(o.theta), o.y + lx * Math.sin(o.theta) + ly * Math.cos(o.theta)]
        })
        : [[o.x, o.y]]
      const clearance = Math.min(...pts.map(([x, y]) => track.distanceToLine(x, y))) - (o.radius ?? 0)
      expect(clearance, o.id).toBeGreaterThan(0.2)
    }
  })

  it('includes a moving cart whose aisle crosses the main line', () => {
    const cart = field.obstacles.find((o) => o.motion)
    expect(cart).toBeDefined()
    const [a, b] = cart.motion.path
    expect(Math.min(a.y, b.y)).toBeLessThan(0.05)
    expect(Math.max(a.y, b.y)).toBeGreaterThan(0.05)
  })
})
