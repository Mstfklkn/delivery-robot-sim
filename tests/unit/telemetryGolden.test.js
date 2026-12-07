/**
 * Phase 7: the simulation's Arduino 1 / Arduino 2 telemetry (src/telemetry/) must behave
 * exactly like the firmware. Each scenario in firmware/test_replay/scenarios/ was replayed
 * through the compiled firmware to produce its *.golden transcript (and host-tests.mjs checks
 * the firmware still produces it); here the JavaScript port replays the same scenario and must
 * print the identical transcript — every LCD frame, character count, counter and pumped byte.
 */
import { describe, it, expect } from 'vitest'
import { readFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import { replayScenario } from '../support/telemetryReplay.js'

const DIR = new URL('../../firmware/test_replay/scenarios/', import.meta.url).pathname
const scenarios = readdirSync(DIR).filter((f) => f.endsWith('.scn')).sort()

describe('telemetry golden replay: simulation port = firmware', () => {
  it('has the scenarios', () => {
    expect(scenarios.length).toBeGreaterThanOrEqual(7)
  })

  for (const file of scenarios) {
    it(`replays ${file} identically to the firmware`, () => {
      const golden = readFileSync(join(DIR, file.replace(/\.scn$/, '.golden')), 'utf8')
      const transcript = replayScenario(readFileSync(join(DIR, file), 'utf8'))
      const got = transcript.split('\n')
      const want = golden.split('\n')
      const at = got.findIndex((line, i) => line !== want[i])
      // Show the first differing line rather than two large strings
      expect(at === -1 ? null : { line: at + 1, simulation: got[at], firmware: want[at] }).toBeNull()
      expect(got.length).toBe(want.length)
    })
  }
})
