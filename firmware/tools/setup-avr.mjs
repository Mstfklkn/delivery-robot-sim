#!/usr/bin/env node
/**
 * Installs the pinned AVR toolchain for `npm run firmware:compile` with arduino-cli:
 * the Arduino AVR core (avr-gcc, the Uno core, SoftwareSerial, EEPROM), the Servo library
 * (Arduino 1) and the LiquidCrystal library (Arduino 2).
 * Idempotent; safe to run again. Requires arduino-cli (macOS: `brew install arduino-cli`,
 * other systems: https://arduino.github.io/arduino-cli/latest/installation/).
 *
 *   node firmware/tools/setup-avr.mjs        (npm run firmware:setup)
 */
import { spawnSync } from 'node:child_process'
import { resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

export const AVR_CORE_VERSION = '1.8.8'
export const SERVO_VERSION = '1.2.2'
export const LIQUIDCRYSTAL_VERSION = '1.0.7'

function run(args) {
  process.stdout.write(`$ arduino-cli ${args.join(' ')}\n`)
  const r = spawnSync('arduino-cli', args, { stdio: 'inherit' })
  if (r.error || r.status !== 0) {
    process.stderr.write(r.error ? 'arduino-cli is not installed (macOS: brew install arduino-cli)\n' : `failed: arduino-cli ${args.join(' ')}\n`)
    process.exit(r.status || 2)
  }
}

const isMain = process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)
if (isMain) {
  run(['core', 'update-index'])
  run(['core', 'install', `arduino:avr@${AVR_CORE_VERSION}`])
  run(['lib', 'install', `Servo@${SERVO_VERSION}`])
  run(['lib', 'install', `LiquidCrystal@${LIQUIDCRYSTAL_VERSION}`])
  process.stdout.write(`\nAVR toolchain ready: arduino:avr@${AVR_CORE_VERSION}, Servo@${SERVO_VERSION}, LiquidCrystal@${LIQUIDCRYSTAL_VERSION}. Next: npm run firmware:compile\n`)
}
