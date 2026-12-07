#!/usr/bin/env node
/**
 * Compiles both Tinkercad bundles (the exact single files pasted into Tinkercad) for the
 * Arduino Uno (ATmega328P, 16 MHz) with the installed Arduino AVR core, links each with the
 * core and its libraries, and reports flash / SRAM use against the Uno limits:
 *   Arduino 1  robot controller   SoftwareSerial, EEPROM, Servo
 *   Arduino 2  LCD display        SoftwareSerial, LiquidCrystal
 * Uses the core's own compiler flags (platform.txt), with -Wall -Wextra on the sketch.
 * It then checks each linked binary: no malloc/free/new (no dynamic memory at all).
 * If arduino-cli is installed it also builds each bundle with the real Arduino builder
 * (sketch preprocessing and prototype generation, as in the IDE and Tinkercad).
 *
 * Set up the toolchain once with `npm run firmware:setup` (pinned versions, see setup-avr.mjs).
 *
 * Toolchain discovery (override with environment variables):
 *   AVR_GCC_BIN               directory with avr-gcc / avr-g++ / avr-size
 *   ARDUINO_AVR_CORE          …/packages/arduino/hardware/avr/<version>
 *   ARDUINO_SERVO_DIR         the Servo library folder (contains src/Servo.h)
 *   ARDUINO_LIQUIDCRYSTAL_DIR the LiquidCrystal library folder (contains src/LiquidCrystal.h)
 * Defaults look in the standard Arduino15 data folder and the sketchbook libraries.
 *
 *   node firmware/tools/compile-avr.mjs        (npm run firmware:compile)
 */
import { execFileSync, spawnSync } from 'node:child_process'
import { existsSync, mkdirSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs'
import { homedir, platform } from 'node:os'
import { basename, dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import { bundleSketch, SKETCHES } from './bundle.mjs'
import { AVR_CORE_VERSION, SERVO_VERSION, LIQUIDCRYSTAL_VERSION } from './setup-avr.mjs'

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..')
const BUILD_ROOT = join(ROOT, 'firmware', 'build')
const FLASH_LIMIT = 32256 // Uno with the Optiboot bootloader (boards.txt)
const SRAM_LIMIT = 2048

function arduino15() {
  if (platform() === 'darwin') return join(homedir(), 'Library', 'Arduino15')
  if (platform() === 'win32') return join(process.env.LOCALAPPDATA ?? homedir(), 'Arduino15')
  return join(homedir(), '.arduino15')
}

// Newest version folder, compared numerically (1.8.10 > 1.8.8)
const byVersion = (a, b) => b.localeCompare(a, 'en', { numeric: true })
const newestDir = (dir) => (existsSync(dir) ? readdirSync(dir).sort(byVersion).map((d) => join(dir, d))[0] : undefined)

function findLibrary(envVar, name, header) {
  const candidates = [
    process.env[envVar],
    join(homedir(), 'Documents', 'Arduino', 'libraries', name),
    join(homedir(), 'Arduino', 'libraries', name),
    join(arduino15(), 'libraries', name),
  ].filter(Boolean)
  return candidates.find((d) => existsSync(join(d, 'src', header)))
}

function locate() {
  const packages = join(arduino15(), 'packages', 'arduino')
  const gccDir = newestDir(join(packages, 'tools', 'avr-gcc'))
  const bin = process.env.AVR_GCC_BIN ?? (gccDir && join(gccDir, 'bin'))
  const core = process.env.ARDUINO_AVR_CORE ?? newestDir(join(packages, 'hardware', 'avr'))
  const servo = findLibrary('ARDUINO_SERVO_DIR', 'Servo', 'Servo.h')
  const lcd = findLibrary('ARDUINO_LIQUIDCRYSTAL_DIR', 'LiquidCrystal', 'LiquidCrystal.h')
  const missing = []
  if (!bin || !existsSync(join(bin, 'avr-g++'))) missing.push('avr-gcc (install the "Arduino AVR Boards" core, or set AVR_GCC_BIN)')
  if (!core || !existsSync(join(core, 'cores', 'arduino', 'Arduino.h'))) missing.push('Arduino AVR core (set ARDUINO_AVR_CORE)')
  if (!servo) missing.push(`Servo library (\`npm run firmware:setup\` installs Servo@${SERVO_VERSION}, or set ARDUINO_SERVO_DIR)`)
  if (!lcd) missing.push(`LiquidCrystal library (\`npm run firmware:setup\` installs LiquidCrystal@${LIQUIDCRYSTAL_VERSION}, or set ARDUINO_LIQUIDCRYSTAL_DIR)`)
  if (missing.length) {
    process.stderr.write(`Cannot compile for AVR — missing:\n  - ${missing.join('\n  - ')}\n`)
    process.stderr.write('Run `npm run firmware:setup` (needs arduino-cli) to install the pinned toolchain.\n')
    process.exit(2)
  }
  return { bin, core, servo, lcd }
}

const { bin, core, servo, lcd } = locate()
const tool = (name) => join(bin, name)
const DEFINES = ['-mmcu=atmega328p', '-DF_CPU=16000000L', '-DARDUINO=10819', '-DARDUINO_AVR_UNO', '-DARDUINO_ARCH_AVR']
const C_FLAGS = ['-c', '-g', '-Os', '-w', '-std=gnu11', '-ffunction-sections', '-fdata-sections', '-flto', '-fno-fat-lto-objects']
const CPP_FLAGS = ['-c', '-g', '-Os', '-std=gnu++11', '-fpermissive', '-fno-exceptions', '-ffunction-sections',
  '-fdata-sections', '-fno-threadsafe-statics', '-Wno-error=narrowing', '-flto']
const S_FLAGS = ['-c', '-g', '-x', 'assembler-with-cpp', '-flto']

/** Per-sketch libraries: include directories and the sources to link. */
const LIBRARIES = {
  arduino1: [
    { include: join(core, 'libraries', 'SoftwareSerial', 'src'), sources: [join(core, 'libraries', 'SoftwareSerial', 'src', 'SoftwareSerial.cpp')] },
    { include: join(core, 'libraries', 'EEPROM', 'src'), sources: [] },
    { include: join(servo, 'src'), sources: [join(servo, 'src', 'avr', 'Servo.cpp')] },
  ],
  arduino2: [
    { include: join(core, 'libraries', 'SoftwareSerial', 'src'), sources: [join(core, 'libraries', 'SoftwareSerial', 'src', 'SoftwareSerial.cpp')] },
    { include: join(lcd, 'src'), sources: [join(lcd, 'src', 'LiquidCrystal.cpp')] },
  ],
}

function compileSource(source, object, includes, { warnings = false } = {}) {
  const ext = source.split('.').pop()
  const compiler = ext === 'cpp' ? tool('avr-g++') : tool('avr-gcc')
  const flags = ext === 'cpp' ? [...CPP_FLAGS, ...(warnings ? ['-Wall', '-Wextra'] : ['-w'])] : ext === 'S' ? S_FLAGS : C_FLAGS
  execFileSync(compiler, [...flags, ...DEFINES, ...includes, source, '-o', object], { stdio: 'inherit' })
  return object
}

/** Compiles and links one sketch; returns its flash / SRAM use. */
function buildSketch(id) {
  const sketchDir = dirname(SKETCHES[id].entry)
  const build = join(BUILD_ROOT, id === 'arduino1' ? 'avr' : `avr-${id}`)
  rmSync(build, { recursive: true, force: true })
  mkdirSync(build, { recursive: true })
  const libs = LIBRARIES[id]
  const includes = [`-I${join(core, 'cores', 'arduino')}`, `-I${join(core, 'variants', 'standard')}`, ...libs.map((l) => `-I${l.include}`)]

  // The sketch exactly as Tinkercad receives it, plus the include the Arduino builder adds
  const sketch = join(build, `${id}_tinkercad.cpp`)
  writeFileSync(sketch, `#include <Arduino.h>\n${bundleSketch(id)}`)
  const objects = [compileSource(sketch, join(build, 'sketch.o'), includes, { warnings: true })]

  // The modular sketch (Arduino IDE layout: <id>.ino + src/) must compile too — object only
  const modular = join(build, `${id}_modular.cpp`)
  writeFileSync(modular, `#include <Arduino.h>\n#include "${id}.ino"\n`)
  execFileSync(tool('avr-g++'), [...CPP_FLAGS, '-Wall', '-Wextra', ...DEFINES, ...includes, `-I${sketchDir}`,
    '-x', 'c++', modular, '-o', join(build, 'modular.o')], { stdio: 'inherit' })

  const coreDir = join(core, 'cores', 'arduino')
  for (const f of readdirSync(coreDir).filter((n) => /\.(c|cpp|S)$/.test(n))) {
    objects.push(compileSource(join(coreDir, f), join(build, `core_${basename(f)}.o`), includes))
  }
  for (const lib of libs) {
    for (const src of lib.sources) objects.push(compileSource(src, join(build, `${basename(src)}.o`), includes))
  }

  const elf = join(build, `${id}.elf`)
  execFileSync(tool('avr-gcc'), ['-w', '-Os', '-g', '-flto', '-fuse-linker-plugin', '-Wl,--gc-sections', '-mmcu=atmega328p',
    '-o', elf, ...objects, '-lm'], { stdio: 'inherit' })
  execFileSync(tool('avr-objcopy'), ['-O', 'ihex', '-R', '.eeprom', elf, join(build, `${id}.hex`)])

  // No dynamic memory: neither the firmware nor a library may pull in the allocator
  const symbols = execFileSync(tool('avr-nm'), ['-C', elf], { encoding: 'utf8' })
  const allocator = symbols.split('\n').filter((l) => /\s[TtWw]\s(malloc|free|realloc|calloc|operator new|operator delete)\b/.test(l))
  if (allocator.length) {
    process.stderr.write(`${id}: dynamic memory found in the binary:\n${allocator.join('\n')}\n`)
    process.exit(1)
  }

  const sizes = execFileSync(tool('avr-size'), ['-A', elf], { encoding: 'utf8' })
  const section = (name) => Number((sizes.match(new RegExp(`^\\${name}\\s+(\\d+)`, 'm')) ?? [])[1] ?? 0)
  return { flash: section('.text') + section('.data'), sram: section('.data') + section('.bss'), hex: join(build, `${id}.hex`) }
}

const propertyIn = (file) => (existsSync(file) ? (readFileSync(file, 'utf8').match(/^version=(.+)$/m) ?? [])[1] : undefined) ?? '?'
const version = (dir) => propertyIn(join(dir, 'library.properties'))
const coreVersion = propertyIn(join(core, 'platform.txt'))
for (const [name, have, want] of [['Arduino AVR core', coreVersion, AVR_CORE_VERSION], ['Servo', version(servo), SERVO_VERSION],
  ['LiquidCrystal', version(lcd), LIQUIDCRYSTAL_VERSION]]) {
  if (have === want) continue
  const message = `${name} ${have} found, the pinned version is ${want} (npm run firmware:setup)`
  if (process.env.CI) {
    process.stderr.write(`error: ${message}\n`) // CI must build with the pinned toolchain
    process.exit(1)
  }
  process.stdout.write(`warning: ${message}\n`)
}

const pct = (v, max) => ((100 * v) / max).toFixed(1)
const cli = spawnSync('arduino-cli', ['version'], { encoding: 'utf8' })
const TITLES = { arduino1: 'Arduino 1 — robot controller', arduino2: 'Arduino 2 — LCD telemetry display' }
let over = false
for (const id of Object.keys(SKETCHES)) {
  const { flash, sram, hex } = buildSketch(id)
  process.stdout.write(`\n${TITLES[id]}: ATmega328P (Arduino Uno), Tinkercad bundle, avr-gcc ${basename(dirname(bin))}\n`)
  process.stdout.write(`  Arduino AVR core ${coreVersion}${id === 'arduino1' ? `, Servo ${version(servo)}` : `, LiquidCrystal ${version(lcd)}`}, SoftwareSerial from the core\n`)
  process.stdout.write('  Binary check: no malloc/free/new linked (no dynamic memory)\n')
  process.stdout.write(`  Flash: ${flash} / ${FLASH_LIMIT} bytes (${pct(flash, FLASH_LIMIT)} %)\n`)
  process.stdout.write(`  SRAM (static: .data + .bss): ${sram} / ${SRAM_LIMIT} bytes (${pct(sram, SRAM_LIMIT)} %), ${SRAM_LIMIT - sram} bytes left for the stack\n`)
  process.stdout.write(`  Output: ${hex.slice(ROOT.length + 1)}\n`)
  if (flash > FLASH_LIMIT || sram > SRAM_LIMIT) {
    process.stderr.write(`${id}: over the Uno limits\n`)
    over = true
  }

  // Second opinion from the real Arduino builder (.ino preprocessing, prototype generation)
  if (cli.status !== 0) {
    process.stdout.write('  (arduino-cli not installed: skipped the Arduino-builder compile)\n')
    continue
  }
  const bundleDir = dirname(SKETCHES[id].bundle)
  const out = spawnSync('arduino-cli', ['compile', '--fqbn', 'arduino:avr:uno', '--warnings', 'all',
    '--build-path', join(BUILD_ROOT, id === 'arduino1' ? 'cli' : `cli-${id}`), bundleDir], { encoding: 'utf8' })
  if (out.status !== 0) {
    process.stderr.write(`arduino-cli compile FAILED (${id}):\n${out.stdout}${out.stderr}\n`)
    process.exit(1)
  }
  // Report warnings that come from the sketch, not from the core or the libraries
  const sketchWarnings = `${out.stdout}${out.stderr}`.split('\n').filter((l) => new RegExp(`${basename(SKETCHES[id].bundle).replace('.', '\\.')}:\\d+:\\d+: warning`).test(l))
  const summary = out.stdout.split('\n').filter((l) => /^(Sketch uses|Global variables)/.test(l))
  process.stdout.write(`  arduino-cli compile (Arduino builder, ${cli.stdout.trim().split(' Commit')[0]}):\n    ${summary.join('\n    ')}\n`)
  if (sketchWarnings.length) {
    process.stderr.write(`Sketch warnings (${id}):\n${sketchWarnings.join('\n')}\n`)
    process.exit(1)
  }
}
if (over) process.exit(1)
