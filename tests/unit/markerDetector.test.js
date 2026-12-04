import { describe, it, expect } from 'vitest'
import { MarkerDetector } from '../../src/sensors/MarkerDetector.js'

/** Feeds `ms` milliseconds of a constant condition in `stepMs` increments; returns event count. */
function feed(detector, bothBlack, ms, stepMs = 20) {
  let events = 0
  for (let t = 0; t < ms - 1e-9; t += stepMs) {
    if (detector.update(bothBlack, stepMs, 600).event) events += 1
  }
  return events
}

describe('MarkerDetector', () => {
  it('does not trigger before 600 ms of both-black', () => {
    const d = new MarkerDetector()
    expect(feed(d, true, 580)).toBe(0)
    expect(d.progressMs).toBe(580)
    expect(d.candidate).toBe(true)
  })

  it('triggers exactly once at 600 ms', () => {
    const d = new MarkerDetector()
    expect(feed(d, true, 600)).toBe(1)
    expect(d.detected).toBe(true)
  })

  it('does not trigger repeatedly while remaining on the same marker', () => {
    const d = new MarkerDetector()
    expect(feed(d, true, 3000)).toBe(1)
  })

  it('resets progress when the condition breaks before the dwell time (e.g. an intersection)', () => {
    const d = new MarkerDetector()
    feed(d, true, 200)
    feed(d, false, 20)
    expect(d.progressMs).toBe(0)
    expect(feed(d, true, 500)).toBe(0)
  })

  it('ignores a brief white flicker on the marker (no re-arm) but re-arms after leaving it', () => {
    const d = new MarkerDetector()
    feed(d, true, 700)
    feed(d, false, 40) // noise flicker shorter than the re-arm time
    expect(feed(d, true, 700)).toBe(0)
    feed(d, false, 400) // genuinely left the marker
    expect(feed(d, true, 700)).toBe(1)
  })

  it('honours a configurable dwell time', () => {
    const d = new MarkerDetector()
    let events = 0
    for (let t = 0; t < 300; t += 20) events += d.update(true, 20, 300).event ? 1 : 0
    expect(events).toBe(1)
  })

  it('reset() clears all state', () => {
    const d = new MarkerDetector()
    feed(d, true, 700)
    d.reset()
    expect(d.detected).toBe(false)
    expect(feed(d, true, 600)).toBe(1)
  })
})
