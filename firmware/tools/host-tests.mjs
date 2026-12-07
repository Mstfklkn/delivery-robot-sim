#!/usr/bin/env node
/**
 * Builds and runs the firmware host tests with the system C++ compiler (clang / g++):
 * C++11 (the Arduino dialect), all warnings as errors, AddressSanitizer + UBSan where the
 * compiler supports them. The tested code is the same header-only firmware the sketches use.
 *
 * Suites:
 *   firmware/test/           Arduino 1 (robot controller)
 *   firmware/test_arduino2/  Arduino 2 (LCD telemetry display) and the Arduino 1 → 2 link
 *
 * Then the golden replay (firmware/test_replay/): the real telemetry firmware replays every
 * scenarios/*.scn and its output must equal the committed *.golden file. The browser
 * simulation's JavaScript port replays the same files in Vitest (telemetryGolden.test.js), so
 * the simulated Arduinos and the firmware are held to the same transcript.
 *
 *   node firmware/tools/host-tests.mjs                   (npm run test:firmware)
 *   node firmware/tools/host-tests.mjs --update-golden   rewrite the *.golden files from the firmware
 */
import { execFileSync, spawnSync } from 'node:child_process'
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs'
import { join, resolve, dirname } from 'node:path'
import { fileURLToPath } from 'node:url'

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..')
const BUILD = join(ROOT, 'firmware', 'build')
const CXX = process.env.CXX || 'c++'
// Force-include Arduino.h's function-like macros so name clashes fail here too
const MACROS = join(ROOT, 'firmware', 'test', 'arduino_macros.h')
const REPLAY_DIR = join(ROOT, 'firmware', 'test_replay')
const SCENARIO_DIR = join(REPLAY_DIR, 'scenarios')
const UPDATE_GOLDEN = process.argv.includes('--update-golden')
const SUITES = [
  { name: 'Arduino 1', dir: join(ROOT, 'firmware', 'test'), out: join(BUILD, 'host-tests') },
  { name: 'Arduino 2 + link', dir: join(ROOT, 'firmware', 'test_arduino2'), out: join(BUILD, 'host-tests-arduino2') },
]

function build({ dir, out }) {
  const sources = readdirSync(dir).filter((f) => f.endsWith('.cpp')).map((f) => join(dir, f))
  const base = ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-Wshadow', '-g', '-include', MACROS, '-o', out, ...sources]
  for (const flags of [['-fsanitize=address,undefined', '-fno-omit-frame-pointer'], []]) {
    try {
      execFileSync(CXX, [...flags, ...base], { stdio: 'inherit' })
      if (flags.length === 0) process.stdout.write('(built without sanitizers)\n')
      return true
    } catch {
      if (flags.length === 0) return false
    }
  }
  return false
}

/** Replays every scenario through the firmware; compares with (or rewrites) its golden file. */
function replayGolden() {
  const out = join(BUILD, 'telemetry-replay')
  process.stdout.write('\n=== Golden telemetry replay (firmware ↔ simulation)\n')
  if (!build({ dir: REPLAY_DIR, out })) {
    process.stderr.write(`Could not compile the telemetry replay with "${CXX}"\n`)
    process.exit(1)
  }
  let mismatches = 0
  const scenarios = readdirSync(SCENARIO_DIR).filter((f) => f.endsWith('.scn')).sort()
  for (const file of scenarios) {
    const run = spawnSync(out, [join(SCENARIO_DIR, file)], { encoding: 'utf8' })
    if (run.status !== 0) {
      process.stderr.write(`  FAIL ${file}: replay exited with ${run.status}\n${run.stderr}`)
      mismatches += 1
      continue
    }
    const golden = join(SCENARIO_DIR, file.replace(/\.scn$/, '.golden'))
    if (UPDATE_GOLDEN) {
      writeFileSync(golden, run.stdout)
      process.stdout.write(`  wrote ${file.replace(/\.scn$/, '.golden')} (${run.stdout.split('\n').length - 1} lines)\n`)
      continue
    }
    let expected = null
    try {
      expected = readFileSync(golden, 'utf8')
    } catch {
      expected = null
    }
    if (expected === run.stdout) {
      process.stdout.write(`  ok   ${file} (${run.stdout.split('\n').length - 1} lines)\n`)
    } else {
      const got = run.stdout.split('\n')
      const want = (expected ?? '').split('\n')
      const at = got.findIndex((l, i) => l !== want[i])
      process.stderr.write(`  FAIL ${file}: differs from the golden file at line ${at + 1}\n    firmware: ${got[at]}\n    golden:   ${want[at]}\n`)
      mismatches += 1
    }
  }
  process.stdout.write(`${scenarios.length} scenarios, ${mismatches} mismatches\n`)
  return mismatches === 0
}

mkdirSync(BUILD, { recursive: true })
let failed = false
for (const suite of SUITES) {
  process.stdout.write(`\n=== ${suite.name} host tests\n`)
  if (!build(suite)) {
    process.stderr.write(`Could not compile the ${suite.name} host tests with "${CXX}"\n`)
    process.exit(1)
  }
  const run = spawnSync(suite.out, { stdio: 'inherit' })
  if (run.status !== 0) failed = true
}
if (!replayGolden()) failed = true
process.exit(failed ? 1 : 0)
