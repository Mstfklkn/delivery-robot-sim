import { describe, it, expect } from 'vitest'
import { SerialLink, createRng } from '../../src/telemetry/SerialLink.js'
import { BYTE_MS } from '../../src/telemetry/config.js'

const bytes = (text) => Array.from(text, (c) => c.charCodeAt(0))
const text = (arr) => String.fromCharCode(...arr)

describe('SerialLink: the 9600-baud SoftwareSerial wire', () => {
  it('carries about 960 bytes per second (10 bits per byte)', () => {
    expect(BYTE_MS).toBeCloseTo(1000 / 960, 9)
    const link = new SerialLink()
    expect(link.slots(0)).toBe(0) // nothing can be written for zero time
    expect(link.slots(0, 100)).toBe(96)
    link.transmit(bytes('x'.repeat(96)), 0)
    expect(link.slots(50, 50)).toBe(0) // the line is busy until the bytes are out
    expect(link.slots(100, 100)).toBe(96)
  })

  it('runs at the full wire rate when saturated at the 120 Hz physics step (fractions carry over)', () => {
    const link = new SerialLink({ rxCapacity: 100000 })
    const toMs = (s) => Math.floor(s * 1000 + 1e-6)
    const steps = 1200 // 10 s
    for (let i = 0; i < steps; i += 1) {
      const now = toMs(i / 120)
      link.transmit(new Array(link.slots(now, toMs((i + 1) / 120) - now)).fill(65), now)
    }
    expect(link.stats.sent).toBeGreaterThanOrEqual(9590)
    expect(link.stats.sent).toBeLessThanOrEqual(9600)
  })

  it('never delivers a byte before it has crossed the wire, even after the line was idle', () => {
    const link = new SerialLink()
    link.transmit(bytes('H\n'), 0)
    link.deliver(100)
    link.read(64)
    link.transmit(bytes('S:IDLE\n'), 100) // idle since ≈ 2 ms: idle time is not sending capacity
    link.deliver(100)
    expect(link.available).toBe(0)
    link.deliver(103)
    expect(link.available).toBe(2) // 1.04 ms per byte
    link.deliver(108)
    expect(link.available).toBe(7)
    expect(text(link.read(3))).toBe('S:I')
    expect(text(link.read(64))).toBe('DLE\n')
    expect(link.available).toBe(0)
    expect(link.stats).toMatchObject({ sent: 9, lost: 0, corrupted: 0, dropped: 0 })
  })

  it('holds 63 bytes; later bytes are lost and set the overflow flag until it is read', () => {
    const link = new SerialLink()
    link.transmit(bytes('a'.repeat(70)), 0)
    link.deliver(80)
    expect(link.available).toBe(63)
    expect(link.stats.dropped).toBe(7)
    expect(link.takeOverflow()).toBe(true)
    expect(link.takeOverflow()).toBe(false) // overflow() clears the flag
  })

  it('loses everything sent while the wire is cut, and carries data again when restored', () => {
    const link = new SerialLink()
    link.connected = false
    link.transmit(bytes('H\n'), 10)
    link.deliver(10)
    expect(link.available).toBe(0)
    expect(link.stats.lost).toBe(2)
    link.connected = true
    link.transmit(bytes('H\n'), 20)
    link.deliver(30)
    expect(text(link.read(64))).toBe('H\n')
  })

  it('corrupts single bits deterministically when noise is on', () => {
    const run = (seed) => {
      const link = new SerialLink({ seed, rxCapacity: 10000 })
      link.noise = true
      const sent = bytes('D:512,498,34\n'.repeat(100))
      link.transmit(sent, 0)
      link.deliver(2000)
      const got = link.read(sent.length)
      return { sent, got, stats: link.stats }
    }
    const a = run(7)
    const b = run(7)
    expect(a.got).toEqual(b.got) // same seed, same corruption
    expect(a.stats.corrupted).toBeGreaterThan(10) // ≈ 3 % of 1300 bytes
    expect(a.stats.corrupted).toBeLessThan(80)
    const flipped = a.got.map((v, i) => v ^ a.sent[i]).filter((x) => x !== 0)
    expect(flipped.length).toBe(a.stats.corrupted)
    for (const x of flipped) expect([1, 2, 4, 8, 16, 32, 64, 128]).toContain(x) // exactly one bit
  })

  it('has a deterministic xorshift generator', () => {
    const r1 = createRng(42)
    const r2 = createRng(42)
    const seq = [r1(), r1(), r1()]
    expect([r2(), r2(), r2()]).toEqual(seq)
    expect(new Set(seq).size).toBe(3)
  })
})
