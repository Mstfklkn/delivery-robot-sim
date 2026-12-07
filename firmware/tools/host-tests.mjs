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
 *   node firmware/tools/host-tests.mjs        (npm run test:firmware)
 */
import { execFileSync, spawnSync } from 'node:child_process'
import { mkdirSync, readdirSync } from 'node:fs'
import { join, resolve, dirname } from 'node:path'
import { fileURLToPath } from 'node:url'

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..')
const BUILD = join(ROOT, 'firmware', 'build')
const CXX = process.env.CXX || 'c++'
// Force-include Arduino.h's function-like macros so name clashes fail here too
const MACROS = join(ROOT, 'firmware', 'test', 'arduino_macros.h')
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
process.exit(failed ? 1 : 0)
