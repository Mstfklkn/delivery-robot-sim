import { describe, it, expect } from 'vitest'
import { buildTrack, SURFACE_REFLECTANCE } from '../../src/environment/TrackGeometry.js'
import { DEFAULT_ROUTE } from '../../src/environment/routes.js'

const W = 0.02 // line width
const straightTrack = () => buildTrack({
  lineWidth: W,
  paths: [{ id: 'main', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 1 }] }],
})

describe('TrackGeometry: straight segments', () => {
  const track = straightTrack()

  it('detects the black line on its centreline', () => {
    expect(track.isBlackAt(0.5, 0)).toBe(true)
    expect(track.isBlackAt(0.0, 0)).toBe(true)
    expect(track.isBlackAt(1.0, 0)).toBe(true)
  })

  it('respects the track width boundaries', () => {
    expect(track.isBlackAt(0.5, W / 2 - 1e-4)).toBe(true)
    expect(track.isBlackAt(0.5, -(W / 2 - 1e-4))).toBe(true)
    expect(track.isBlackAt(0.5, W / 2 + 1e-4)).toBe(false)
    expect(track.isBlackAt(0.5, -(W / 2 + 1e-4))).toBe(false)
  })

  it('does not extend beyond the segment ends', () => {
    expect(track.isBlackAt(-0.02, 0)).toBe(false)
    expect(track.isBlackAt(1.02, 0)).toBe(false)
  })

  it('reports distance to the nearest line centreline', () => {
    expect(track.distanceToLine(0.5, 0.1)).toBeCloseTo(0.1)
    expect(track.distanceToLine(1.3, 0)).toBeCloseTo(0.3)
  })
})

describe('TrackGeometry: curved segments', () => {
  const left = buildTrack({
    lineWidth: W,
    paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'left', radius: 0.5, angle: 90 }] }],
  })
  const right = buildTrack({
    lineWidth: W,
    paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'right', radius: 0.5, angle: 90 }] }],
  })

  it('ends a 90° left arc at the correct pose', () => {
    const end = left.pathPose('p', left.pathLength('p'))
    expect(end.x).toBeCloseTo(0.5)
    expect(end.y).toBeCloseTo(0.5)
    expect(end.theta).toBeCloseTo(Math.PI / 2)
    expect(left.pathLength('p')).toBeCloseTo((Math.PI / 2) * 0.5)
  })

  it('ends a 90° right arc at the correct pose', () => {
    const end = right.pathPose('p', right.pathLength('p'))
    expect(end.x).toBeCloseTo(0.5)
    expect(end.y).toBeCloseTo(-0.5)
    expect(end.theta).toBeCloseTo(-Math.PI / 2)
  })

  it('detects black along the arc and white just outside its width', () => {
    // Left arc centre is (0, 0.5); the 45° point lies at radius 0.5
    const a = -Math.PI / 4
    const onArc = { x: 0.5 * Math.cos(a), y: 0.5 + 0.5 * Math.sin(a) }
    expect(left.isBlackAt(onArc.x, onArc.y)).toBe(true)
    const outward = (r) => ({ x: r * Math.cos(a), y: 0.5 + r * Math.sin(a) })
    expect(left.isBlackAt(outward(0.5 + W / 2 - 1e-4).x, outward(0.5 + W / 2 - 1e-4).y)).toBe(true)
    expect(left.isBlackAt(outward(0.5 + W / 2 + 1e-4).x, outward(0.5 + W / 2 + 1e-4).y)).toBe(false)
    expect(left.isBlackAt(outward(0.5 - W / 2 - 1e-4).x, outward(0.5 - W / 2 - 1e-4).y)).toBe(false)
  })

  it('does not detect the unswept part of the circle', () => {
    // Opposite side of the arc's circle (angle +90° from centre) is not part of the track
    expect(left.isBlackAt(0, 1.0)).toBe(false)
    expect(left.isBlackAt(-0.5, 0.5)).toBe(false)
    expect(right.isBlackAt(0, -1.0)).toBe(false)
  })

  it('interpolates poses along an arc', () => {
    const mid = left.pathPose('p', left.pathLength('p') / 2)
    expect(mid.theta).toBeCloseTo(Math.PI / 4)
    expect(Math.hypot(mid.x - 0, mid.y - 0.5)).toBeCloseTo(0.5)
  })
})

describe('TrackGeometry: connectivity, gaps and intersections', () => {
  const track = buildTrack({
    lineWidth: W,
    paths: [
      {
        id: 'main',
        start: { x: 0, y: 0, theta: 0 },
        commands: [
          { type: 'straight', length: 0.5 },
          { type: 'gap', length: 0.1 },
          { type: 'straight', length: 0.5 },
        ],
      },
      { id: 'cross', start: { x: 0.25, y: -0.3, theta: Math.PI / 2 }, commands: [{ type: 'straight', length: 0.6 }] },
    ],
  })

  it('chains connected segments tangentially', () => {
    const t = buildTrack({
      lineWidth: W,
      paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [
        { type: 'straight', length: 0.4 }, { type: 'left', radius: 0.3, angle: 90 }, { type: 'straight', length: 0.2 },
      ] }],
    })
    const end = t.pathPose('p', t.pathLength('p'))
    expect(end.x).toBeCloseTo(0.7)
    expect(end.y).toBeCloseTo(0.5)
    expect(t.segments).toHaveLength(3)
  })

  it('leaves disconnected gaps white', () => {
    expect(track.isBlackAt(0.49, 0)).toBe(true)
    expect(track.isBlackAt(0.55, 0)).toBe(false)
    expect(track.isBlackAt(0.61, 0)).toBe(true)
    expect(track.segments.filter((s) => s.pathId === 'main')).toHaveLength(2)
  })

  it('supports intersecting paths', () => {
    expect(track.isBlackAt(0.25, 0)).toBe(true) // crossing point
    expect(track.isBlackAt(0.25, 0.2)).toBe(true) // crossing line only
    expect(track.isBlackAt(0.35, 0.2)).toBe(false)
  })
})

describe('TrackGeometry: markers, stations and surfaces', () => {
  const track = buildTrack({
    lineWidth: W,
    mat: { minX: -1, maxX: 2, minY: -1, maxY: 1 },
    paths: [{ id: 'main', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 1.5 }] }],
    markers: [{ id: 'delivery', type: 'delivery', pathId: 'main', s: 1.0, length: 0.2, width: 0.1 }],
    stations: [{ id: 'start', type: 'start', pathId: 'main', s: 0.1 }],
  })

  it('renders the delivery marker as a black rectangle centred on the path', () => {
    expect(track.isBlackAt(1.0, 0.045)).toBe(true) // inside marker width, outside line width
    expect(track.isBlackAt(1.09, -0.045)).toBe(true)
    expect(track.isBlackAt(1.0, 0.055)).toBe(false)
    expect(track.isBlackAt(1.12, 0.045)).toBe(false)
    expect(track.markerAt(1.0, 0.03)?.id).toBe('delivery')
    expect(track.markerAt(0.5, 0)).toBeNull()
  })

  it('computes station poses from the path', () => {
    expect(track.stationPose('start')).toEqual({ x: 0.1, y: 0, theta: 0 })
    expect(() => track.stationPose('nope')).toThrow(/station/)
  })

  it('returns surface reflectance: line, white mat, concrete floor', () => {
    expect(track.reflectanceAt(0.5, 0)).toBe(SURFACE_REFLECTANCE.line)
    expect(track.reflectanceAt(0.5, 0.5)).toBe(SURFACE_REFLECTANCE.mat)
    expect(track.reflectanceAt(5, 5)).toBe(SURFACE_REFLECTANCE.floor)
    expect(SURFACE_REFLECTANCE.line).toBeLessThan(SURFACE_REFLECTANCE.floor)
    expect(SURFACE_REFLECTANCE.floor).toBeLessThan(SURFACE_REFLECTANCE.mat)
  })
})

describe('TrackGeometry: validation', () => {
  const base = { lineWidth: W, paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 1 }] }] }

  it('rejects malformed definitions', () => {
    expect(() => buildTrack({ ...base, lineWidth: 0 })).toThrow(/lineWidth/)
    expect(() => buildTrack({ ...base, paths: [] })).toThrow(/path/)
    expect(() => buildTrack({ ...base, paths: [{ ...base.paths[0], commands: [{ type: 'zigzag' }] }] })).toThrow(/command/)
    expect(() => buildTrack({ ...base, paths: [{ ...base.paths[0], commands: [{ type: 'straight', length: -1 }] }] })).toThrow(/length/)
    expect(() => buildTrack({ ...base, paths: [{ ...base.paths[0], commands: [{ type: 'left', radius: 0, angle: 90 }] }] })).toThrow(/radius/)
    expect(() => buildTrack({ ...base, markers: [{ id: 'm', pathId: 'missing', s: 0, length: 0.1, width: 0.1 }] })).toThrow(/path/)
    expect(() => buildTrack({ ...base, paths: [base.paths[0], base.paths[0]] })).toThrow(/duplicate/i)
  })

  it('returns a frozen track', () => {
    const track = buildTrack(base)
    expect(Object.isFrozen(track.segments)).toBe(true)
    expect(Object.isFrozen(track.segments[0])).toBe(true)
  })
})

describe('DEFAULT_ROUTE', () => {
  const track = buildTrack(DEFAULT_ROUTE)

  it('contains start, straight, left curve, right curve, straight and a delivery marker in that order', () => {
    const types = track.segments.filter((s) => s.pathId === 'main').map((s) => s.kind)
    const firstLeft = types.indexOf('left')
    const firstRight = types.indexOf('right')
    expect(types[0]).toBe('straight')
    expect(firstLeft).toBeGreaterThan(0)
    expect(firstRight).toBeGreaterThan(firstLeft)
    expect(types.lastIndexOf('straight')).toBeGreaterThan(firstRight)
    expect(track.markers.map((m) => m.type)).toContain('delivery')
    expect(track.stations.map((s) => s.type)).toEqual(expect.arrayContaining(['start', 'end']))
    const delivery = track.markers.find((m) => m.type === 'delivery')
    const lastStraight = track.segments.filter((s) => s.pathId === 'main' && s.kind === 'straight').at(-1)
    expect(delivery.s).toBeGreaterThan(lastStraight.s0)
  })

  it('has at least one intersection', () => {
    expect(track.paths.length).toBeGreaterThan(1)
  })

  it('starts the robot on the line with the sensors over the first straight', () => {
    const start = track.stationPose('start')
    expect(track.distanceToLine(start.x, start.y)).toBeLessThan(1e-9)
    const ahead = { x: start.x + 0.125 * Math.cos(start.theta), y: start.y + 0.125 * Math.sin(start.theta) }
    expect(track.isBlackAt(ahead.x, ahead.y)).toBe(true)
  })

  it('fits inside the white mat', () => {
    const { mat } = track
    for (const path of track.paths) {
      for (let s = 0; s <= track.pathLength(path.id); s += 0.05) {
        const p = track.pathPose(path.id, s)
        expect(p.x).toBeGreaterThan(mat.minX + 0.15)
        expect(p.x).toBeLessThan(mat.maxX - 0.15)
        expect(p.y).toBeGreaterThan(mat.minY + 0.15)
        expect(p.y).toBeLessThan(mat.maxY - 0.15)
      }
    }
  })
})

describe('TrackGeometry: data validation (review)', () => {
  const path = { id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 1 }] }

  it('rejects a missing or non-finite start pose', () => {
    expect(() => buildTrack({ lineWidth: 0.02, paths: [{ ...path, start: undefined }] })).toThrow(/start/)
    expect(() => buildTrack({ lineWidth: 0.02, paths: [{ ...path, start: { x: 0, y: NaN, theta: 0 } }] })).toThrow(/start/)
  })

  it('rejects marker and station positions outside the path', () => {
    const marker = (s) => ({ id: 'm', type: 'delivery', pathId: 'p', s, length: 0.1, width: 0.1 })
    expect(() => buildTrack({ lineWidth: 0.02, paths: [path], markers: [marker(NaN)] })).toThrow(/s/)
    expect(() => buildTrack({ lineWidth: 0.02, paths: [path], markers: [marker(1.5)] })).toThrow(/outside/)
    expect(() => buildTrack({ lineWidth: 0.02, paths: [path], stations: [{ id: 'st', pathId: 'p', s: -0.1 }] })).toThrow(/outside/)
    expect(() => buildTrack({ lineWidth: 0.02, paths: [path], stations: [{ id: 'st', pathId: 'zz', s: 0 }] })).toThrow(/path/)
  })
})
