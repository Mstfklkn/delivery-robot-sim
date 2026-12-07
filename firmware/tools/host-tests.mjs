#!/usr/bin/env node
/**
 * Builds and runs the Arduino 1 host tests with the system C++ compiler (clang / g++):
 * C++11 (the Arduino dialect), all warnings as errors, AddressSanitizer + UBSan where the
 * compiler supports them. The tested code is the same header-only firmware the sketch uses.
 *
 *   node firmware/tools/host-tests.mjs        (npm run test:firmware)
 */
import { execFileSync, spawnSync } from 'node:child_process'
import { mkdirSync, readdirSync } from 'node:fs'
import { dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..')
const TEST_DIR = join(ROOT, 'firmware', 'test')
const OUT = join(ROOT, 'firmware', 'build', 'host-tests')
const CXX = process.env.CXX || 'c++'
const sources = readdirSync(TEST_DIR).filter((f) => f.endsWith('.cpp')).map((f) => join(TEST_DIR, f))
// Force-include Arduino.h's function-like macros so name clashes fail here too
const macros = join(TEST_DIR, 'arduino_macros.h')
const base = ['-std=c++11', '-Wall', '-Wextra', '-Werror', '-Wshadow', '-g', '-include', macros, '-o', OUT, ...sources]

mkdirSync(dirname(OUT), { recursive: true })
let built = false
for (const flags of [['-fsanitize=address,undefined', '-fno-omit-frame-pointer'], []]) {
  try {
    execFileSync(CXX, [...flags, ...base], { stdio: 'inherit' })
    built = true
    if (flags.length === 0) process.stdout.write('(built without sanitizers)\n')
    break
  } catch {
    if (flags.length === 0) break
  }
}
if (!built) {
  process.stderr.write(`Could not compile the firmware host tests with "${CXX}"\n`)
  process.exit(1)
}
const run = spawnSync(OUT, { stdio: 'inherit' })
process.exit(run.status ?? 1)
