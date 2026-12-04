import { describe, it, expect } from 'vitest'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { LineSensorPair, sensorWorldPosition, reflectanceToAdc } from '../../src/sensors/LDR.js'
import { DEFAULT_CONFIG, mergeConfig, LDR_MODEL } from '../../src/utils/Constants.js'
import { Robot } from '../../src/robot/Robot.js'
import { Simulation } from '../../src/simulation/Simulation.js'

const W = 0.02
// Straight line along +x at y = 0, plus a vertical line at x = 2 for rotation tests
const track = buildTrack({
  lineWidth: W,
  mat: { minX: -3, maxX: 3, minY: -3, maxY: 3 },
  paths: [
    { id: 'h', start: { x: -1, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 2 }] },
    { id: 'v', start: { x: 2, y: -1, theta: Math.PI / 2 }, commands: [{ type: 'straight', length: 2 }] },
  ],
})
const cfg = DEFAULT_CONFIG
const F = cfg.ldrForwardOffset

describe('reflectanceToAdc', () => {
  it('maps white to a high reading and black to a low reading within 0-1023', () => {
    expect(reflectanceToAdc(1)).toBe(LDR_MODEL.whiteAdc)
    expect(reflectanceToAdc(0)).toBe(LDR_MODEL.blackAdc)
    expect(LDR_MODEL.whiteAdc).toBeGreaterThan(cfg.ldrThreshold)
    expect(LDR_MODEL.blackAdc).toBeLessThan(cfg.ldrThreshold)
    expect(reflectanceToAdc(0.5)).toBe(Math.round((LDR_MODEL.whiteAdc + LDR_MODEL.blackAdc) / 2))
  })
})

describe('sensorWorldPosition', () => {
  it('places the sensing point relative to the chassis (left = +lateral)', () => {
    expect(sensorWorldPosition({ x: 1, y: 2, theta: 0 }, 0.1, 0.02)).toEqual({ x: 1.1, y: 2.02 })
  })

  it('rotates with the robot heading', () => {
    const p = sensorWorldPosition({ x: 0, y: 0, theta: Math.PI / 2 }, 0.1, 0.02)
    expect(p.x).toBeCloseTo(-0.02)
    expect(p.y).toBeCloseTo(0.1)
  })
})

describe('LineSensorPair', () => {
  it('reads white (high, not black) on the white mat', () => {
    const r = new LineSensorPair().read(track, { x: 0, y: 1, theta: 0 }, cfg)
    expect(r.left.raw).toBe(LDR_MODEL.whiteAdc)
    expect(r.right.raw).toBe(LDR_MODEL.whiteAdc)
    expect(r.left.black).toBe(false)
    expect(r.right.black).toBe(false)
  })

  it('reads black (low) when the sensing spot is fully on the line', () => {
    // Shift the robot so the LEFT sensor sits exactly over the line centre
    const pose = { x: 0, y: -cfg.ldrLeftOffset, theta: 0 }
    const r = new LineSensorPair().read(track, pose, cfg)
    expect(r.left.raw).toBeLessThan(200)
    expect(r.left.black).toBe(true)
    expect(r.right.black).toBe(false) // independent: right sensor is 32 mm away on white
    expect(r.right.raw).toBeGreaterThan(cfg.ldrThreshold)
  })

  it('reads the right sensor independently', () => {
    const r = new LineSensorPair().read(track, { x: 0, y: cfg.ldrRightOffset, theta: 0 }, cfg)
    expect(r.right.black).toBe(true)
    expect(r.left.black).toBe(false)
  })

  it('straddles the line when centred: both white but the line is still in view (analog dip)', () => {
    const r = new LineSensorPair().read(track, { x: 0, y: 0, theta: 0 }, cfg)
    expect(r.left.black).toBe(false)
    expect(r.right.black).toBe(false)
    expect(r.left.raw).toBeLessThan(cfg.linePresenceLevel)
    expect(r.right.raw).toBeLessThan(cfg.linePresenceLevel)
    expect(r.left.raw).toBe(r.right.raw) // symmetric
  })

  it('produces intermediate analog values at the line edge', () => {
    const edge = W / 2 - cfg.ldrLeftOffset // robot y that puts the left sensing centre on the line edge
    const r = new LineSensorPair().read(track, { x: 0, y: edge, theta: 0 }, cfg)
    expect(r.left.raw).toBeGreaterThan(LDR_MODEL.blackAdc + 200)
    expect(r.left.raw).toBeLessThan(LDR_MODEL.whiteAdc - 200)
  })

  it('reports sensing positions that follow robot rotation', () => {
    // Heading north next to the vertical line at x = 2: left sensor is at -x
    const pose = { x: 2 + cfg.ldrLeftOffset, y: 0, theta: Math.PI / 2 }
    const r = new LineSensorPair().read(track, pose, cfg)
    expect(r.left.x).toBeCloseTo(2)
    expect(r.left.y).toBeCloseTo(F)
    expect(r.left.black).toBe(true)
    expect(r.right.black).toBe(false)
  })

  it('applies the threshold to the analog value', () => {
    const edge = W / 2 - cfg.ldrLeftOffset
    const pose = { x: 0, y: edge, theta: 0 }
    const raw = new LineSensorPair().read(track, pose, cfg).left.raw
    const below = new LineSensorPair().read(track, pose, mergeConfig(cfg, { ldrThreshold: raw - 1 }))
    const above = new LineSensorPair().read(track, pose, mergeConfig(cfg, { ldrThreshold: raw + 1 }))
    expect(below.left.black).toBe(false)
    expect(above.left.black).toBe(true)
  })

  it('uses configurable sensor offsets', () => {
    const wide = mergeConfig(cfg, { ldrLeftOffset: 0.018, ldrRightOffset: 0.011, ldrForwardOffset: 0.1 })
    const r = new LineSensorPair().read(track, { x: 0, y: 0, theta: 0 }, wide)
    expect(r.left.y).toBeCloseTo(0.018)
    expect(r.right.y).toBeCloseTo(-0.011)
    expect(r.left.x).toBeCloseTo(0.1)
  })

  it('adds seeded measurement noise only when enabled, clamped to 0-1023', () => {
    const quiet = new LineSensorPair({ seed: 1 })
    const a = quiet.read(track, { x: 0, y: 1, theta: 0 }, cfg)
    expect(a.left.raw).toBe(LDR_MODEL.whiteAdc)
    const noisyCfg = mergeConfig(cfg, { ldrNoise: 40 })
    const n1 = new LineSensorPair({ seed: 7 })
    const n2 = new LineSensorPair({ seed: 7 })
    const values = Array.from({ length: 50 }, () => n1.read(track, { x: 0, y: 1, theta: 0 }, noisyCfg).left.raw)
    const replay = Array.from({ length: 50 }, () => n2.read(track, { x: 0, y: 1, theta: 0 }, noisyCfg).left.raw)
    expect(values).toEqual(replay) // deterministic per seed
    expect(new Set(values).size).toBeGreaterThan(5)
    expect(Math.max(...values)).toBeLessThanOrEqual(1023)
    expect(Math.min(...values)).toBeGreaterThanOrEqual(0)
  })

  it('changes readings as the robot drives across a line (physics-driven, no mocks)', () => {
    const cross = buildTrack({
      lineWidth: W,
      paths: [{ id: 'c', start: { x: 0.3, y: -1, theta: Math.PI / 2 }, commands: [{ type: 'straight', length: 2 }] }],
    })
    const robot = new Robot(mergeConfig(cfg, { motorAcceleration: 50 }), { x: 0, y: 0, theta: 0 })
    const sim = new Simulation({ robot, fixedDt: 1 / 120 })
    const sensors = new LineSensorPair()
    robot.motors.setCommands(120, 120)
    const leftReadings = []
    for (let i = 0; i < 300; i++) {
      sim.step()
      leftReadings.push(sensors.read(cross, robot.pose, cfg).left)
    }
    const firstBlack = leftReadings.findIndex((r) => r.black)
    const lastBlack = leftReadings.findLastIndex((r) => r.black)
    expect(firstBlack).toBeGreaterThan(0)
    expect(lastBlack).toBeLessThan(leftReadings.length - 1)
    expect(leftReadings[0].black).toBe(false)
    expect(leftReadings.at(-1).black).toBe(false)
    // Crossed when the sensing point (axle + forward offset) was over x = 0.3
    expect(leftReadings[firstBlack].x).toBeGreaterThan(0.3 - W / 2 - 0.01)
    expect(leftReadings[lastBlack].x).toBeLessThan(0.3 + W / 2 + 0.01)
  })
})
