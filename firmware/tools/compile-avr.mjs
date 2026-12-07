#!/usr/bin/env node
/**
 * Compiles the Tinkercad bundle (the exact single file pasted into Tinkercad) for the
 * Arduino Uno (ATmega328P, 16 MHz) with the installed Arduino AVR core, links it with the
 * core, SoftwareSerial, EEPROM and Servo, and reports flash / SRAM use against the Uno limits.
 * Uses the core's own compiler flags (platform.txt), with -Wall -Wextra on the sketch.
 * It then checks the linked binary: no malloc/free/new (no dynamic memory at all).
 * If arduino-cli is installed it also builds the bundle with the real Arduino builder
 * (sketch preprocessing and prototype generation, as in the IDE and Tinkercad).
 *
 * Set up the toolchain once with `npm run firmware:setup` (pinned versions, see setup-avr.mjs).
 *
 * Toolchain discovery (override with environment variables):
 *   AVR_GCC_BIN        directory with avr-gcc / avr-g++ / avr-size
 *   ARDUINO_AVR_CORE   …/packages/arduino/hardware/avr/<version>
 *   ARDUINO_SERVO_DIR  the Servo library folder (contains src/Servo.h)
 * Defaults look in the standard Arduino15 data folder and the sketchbook libraries.
 *
 *   node firmware/tools/compile-avr.mjs        (npm run firmware:compile)
 */
import { execFileSync, spawnSync } from 'node:child_process'
import { existsSync, mkdirSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs'
import { homedir, platform } from 'node:os'
import { basename, dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import { bundleArduino1, BUNDLE_PATH } from './bundle.mjs'
import { AVR_CORE_VERSION, SERVO_VERSION } from './setup-avr.mjs'

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..')
const BUILD = join(ROOT, 'firmware', 'build', 'avr')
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

function locate() {
  const packages = join(arduino15(), 'packages', 'arduino')
  const bin = process.env.AVR_GCC_BIN ?? (newestDir(join(packages, 'tools', 'avr-gcc')) && join(newestDir(join(packages, 'tools', 'avr-gcc')), 'bin'))
  const core = process.env.ARDUINO_AVR_CORE ?? newestDir(join(packages, 'hardware', 'avr'))
  const servoCandidates = [
    process.env.ARDUINO_SERVO_DIR,
    join(homedir(), 'Documents', 'Arduino', 'libraries', 'Servo'),
    join(homedir(), 'Arduino', 'libraries', 'Servo'),
    join(arduino15(), 'libraries', 'Servo'),
  ].filter(Boolean)
  const servo = servoCandidates.find((d) => existsSync(join(d, 'src', 'Servo.h')))
  const missing = []
  if (!bin || !existsSync(join(bin, 'avr-g++'))) missing.push('avr-gcc (install the "Arduino AVR Boards" core, or set AVR_GCC_BIN)')
  if (!core || !existsSync(join(core, 'cores', 'arduino', 'Arduino.h'))) missing.push('Arduino AVR core (set ARDUINO_AVR_CORE)')
  if (!servo) missing.push(`Servo library (\`npm run firmware:setup\` installs Servo@${SERVO_VERSION}, or set ARDUINO_SERVO_DIR)`)
  if (missing.length) {
    process.stderr.write(`Cannot compile for AVR — missing:\n  - ${missing.join('\n  - ')}\n`)
    process.stderr.write('Run `npm run firmware:setup` (needs arduino-cli) to install the pinned toolchain.\n')
    process.exit(2)
  }
  return { bin, core, servo }
}

const { bin, core, servo } = locate()
const tool = (name) => join(bin, name)
const DEFINES = ['-mmcu=atmega328p', '-DF_CPU=16000000L', '-DARDUINO=10819', '-DARDUINO_AVR_UNO', '-DARDUINO_ARCH_AVR']
const INCLUDES = [
  `-I${join(core, 'cores', 'arduino')}`, `-I${join(core, 'variants', 'standard')}`,
  `-I${join(core, 'libraries', 'SoftwareSerial', 'src')}`, `-I${join(core, 'libraries', 'EEPROM', 'src')}`,
  `-I${join(servo, 'src')}`,
]
const C_FLAGS = ['-c', '-g', '-Os', '-w', '-std=gnu11', '-ffunction-sections', '-fdata-sections', '-flto', '-fno-fat-lto-objects']
const CPP_FLAGS = ['-c', '-g', '-Os', '-std=gnu++11', '-fpermissive', '-fno-exceptions', '-ffunction-sections',
  '-fdata-sections', '-fno-threadsafe-statics', '-Wno-error=narrowing', '-flto']
const S_FLAGS = ['-c', '-g', '-x', 'assembler-with-cpp', '-flto']

function compile(source, object, { warnings = false } = {}) {
  const ext = source.split('.').pop()
  const compiler = ext === 'cpp' ? tool('avr-g++') : tool('avr-gcc')
  const flags = ext === 'cpp' ? [...CPP_FLAGS, ...(warnings ? ['-Wall', '-Wextra'] : ['-w'])] : ext === 'S' ? S_FLAGS : C_FLAGS
  execFileSync(compiler, [...flags, ...DEFINES, ...INCLUDES, source, '-o', object], { stdio: 'inherit' })
  return object
}

rmSync(BUILD, { recursive: true, force: true })
mkdirSync(BUILD, { recursive: true })

// The sketch exactly as Tinkercad receives it, plus the include the Arduino builder adds
const sketch = join(BUILD, 'arduino1_tinkercad.cpp')
writeFileSync(sketch, `#include <Arduino.h>\n${bundleArduino1()}`)

const objects = [compile(sketch, join(BUILD, 'sketch.o'), { warnings: true })]

// The modular sketch (Arduino IDE layout: arduino1.ino + src/) must compile too — object only
const modular = join(BUILD, 'arduino1_modular.cpp')
writeFileSync(modular, `#include <Arduino.h>\n#include "arduino1.ino"\n`)
execFileSync(tool('avr-g++'), [...CPP_FLAGS, '-Wall', '-Wextra', ...DEFINES, ...INCLUDES, `-I${join(ROOT, 'firmware', 'arduino1')}`,
  '-x', 'c++', modular, '-o', join(BUILD, 'modular.o')], { stdio: 'inherit' })
const coreDir = join(core, 'cores', 'arduino')
for (const f of readdirSync(coreDir).filter((n) => /\.(c|cpp|S)$/.test(n))) {
  objects.push(compile(join(coreDir, f), join(BUILD, `core_${basename(f)}.o`)))
}
objects.push(compile(join(core, 'libraries', 'SoftwareSerial', 'src', 'SoftwareSerial.cpp'), join(BUILD, 'SoftwareSerial.o')))
objects.push(compile(join(servo, 'src', 'avr', 'Servo.cpp'), join(BUILD, 'Servo.o')))

const elf = join(BUILD, 'arduino1.elf')
execFileSync(tool('avr-gcc'), ['-w', '-Os', '-g', '-flto', '-fuse-linker-plugin', '-Wl,--gc-sections', '-mmcu=atmega328p',
  '-o', elf, ...objects, '-lm'], { stdio: 'inherit' })
execFileSync(tool('avr-objcopy'), ['-O', 'ihex', '-R', '.eeprom', elf, join(BUILD, 'arduino1.hex')])

// No dynamic memory: neither the firmware nor a library may pull in the allocator
const symbols = execFileSync(tool('avr-nm'), ['-C', elf], { encoding: 'utf8' })
const allocator = symbols.split('\n').filter((l) => /\s[TtWw]\s(malloc|free|realloc|calloc|operator new|operator delete)\b/.test(l))
if (allocator.length) {
  process.stderr.write(`Dynamic memory found in the binary:\n${allocator.join('\n')}\n`)
  process.exit(1)
}

const propertyIn = (file) => (existsSync(file) ? (readFileSync(file, 'utf8').match(/^version=(.+)$/m) ?? [])[1] : undefined) ?? '?'
const version = (dir) => propertyIn(join(dir, 'library.properties'))
const coreVersion = propertyIn(join(core, 'platform.txt'))
for (const [name, have, want] of [['Arduino AVR core', coreVersion, AVR_CORE_VERSION], ['Servo', version(servo), SERVO_VERSION]]) {
  if (have === want) continue
  const message = `${name} ${have} found, the pinned version is ${want} (npm run firmware:setup)`
  if (process.env.CI) {
    process.stderr.write(`error: ${message}\n`) // CI must build with the pinned toolchain
    process.exit(1)
  }
  process.stdout.write(`warning: ${message}\n`)
}

const sizes = execFileSync(tool('avr-size'), ['-A', elf], { encoding: 'utf8' })
const section = (name) => Number((sizes.match(new RegExp(`^\\${name}\\s+(\\d+)`, 'm')) ?? [])[1] ?? 0)
const flash = section('.text') + section('.data')
const sram = section('.data') + section('.bss')
const pct = (v, max) => ((100 * v) / max).toFixed(1)
process.stdout.write(`\nATmega328P (Arduino Uno) — compiled the Tinkercad bundle with avr-gcc ${basename(dirname(bin))}\n`)
process.stdout.write(`  Arduino AVR core ${coreVersion}, Servo ${version(servo)}, SoftwareSerial + EEPROM from the core\n`)
process.stdout.write('  Binary check: no malloc/free/new linked (no dynamic memory)\n')
process.stdout.write(`  Flash: ${flash} / ${FLASH_LIMIT} bytes (${pct(flash, FLASH_LIMIT)} %)\n`)
process.stdout.write(`  SRAM (static: .data + .bss): ${sram} / ${SRAM_LIMIT} bytes (${pct(sram, SRAM_LIMIT)} %), ${SRAM_LIMIT - sram} bytes left for the stack\n`)
process.stdout.write(`  Output: ${join('firmware', 'build', 'avr', 'arduino1.hex')}\n`)
if (flash > FLASH_LIMIT || sram > SRAM_LIMIT) {
  process.stderr.write('Over the Uno limits\n')
  process.exit(1)
}

// Second opinion from the real Arduino builder (.ino preprocessing, prototype generation)
const cli = spawnSync('arduino-cli', ['version'], { encoding: 'utf8' })
if (cli.status === 0) {
  const out = spawnSync('arduino-cli', ['compile', '--fqbn', 'arduino:avr:uno', '--warnings', 'all',
    '--build-path', join(ROOT, 'firmware', 'build', 'cli'), dirname(BUNDLE_PATH)], { encoding: 'utf8' })
  // Report warnings that come from the sketch, not from the core or the libraries
  const sketchWarnings = `${out.stdout}${out.stderr}`.split('\n').filter((l) => /arduino1_tinkercad\.ino:\d+:\d+: warning/.test(l))
  if (out.status !== 0) {
    process.stderr.write(`arduino-cli compile FAILED:\n${out.stdout}${out.stderr}\n`)
    process.exit(1)
  }
  const summary = out.stdout.split('\n').filter((l) => /^(Sketch uses|Global variables)/.test(l))
  process.stdout.write(`\narduino-cli compile (Arduino builder, ${cli.stdout.trim().split(' Commit')[0]}):\n  ${summary.join('\n  ')}\n`)
  if (sketchWarnings.length) {
    process.stderr.write(`Sketch warnings:\n${sketchWarnings.join('\n')}\n`)
    process.exit(1)
  }
} else {
  process.stdout.write('\n(arduino-cli not installed: skipped the Arduino-builder compile)\n')
}
