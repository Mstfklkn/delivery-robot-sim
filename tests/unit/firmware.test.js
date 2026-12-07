/**
 * Phase 6: static checks on the Arduino 1 firmware sources and the generated Tinkercad
 * bundle. The firmware logic itself is tested natively (npm run test:firmware) and compiled
 * for the ATmega328P (npm run firmware:compile); these checks keep the repository honest
 * without needing a C++ or AVR toolchain.
 */
import { describe, it, expect } from 'vitest'
import { readFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import { bundleArduino1, BUNDLE_PATH } from '../../firmware/tools/bundle.mjs'

const FW = new URL('../../firmware/arduino1/', import.meta.url).pathname
const sources = [
  ['arduino1.ino', readFileSync(join(FW, 'arduino1.ino'), 'utf8')],
  ...readdirSync(join(FW, 'src')).map((f) => [`src/${f}`, readFileSync(join(FW, 'src', f), 'utf8')]),
]
const code = (text) => text.replace(/\/\/.*$/gm, '').replace(/\/\*[\s\S]*?\*\//g, '')
const config = readFileSync(join(FW, 'src', 'Config.h'), 'utf8')

describe('Tinkercad bundle', () => {
  it('is up to date with the modular sources (npm run firmware:bundle)', () => {
    expect(readFileSync(BUNDLE_PATH, 'utf8')).toBe(bundleArduino1())
  })

  it('is one self-contained sketch: no local includes, only standard libraries', () => {
    const bundle = bundleArduino1()
    expect(bundle).not.toMatch(/#include\s+"/)
    const libs = [...bundle.matchAll(/#include\s+<([^>]+)>/g)].map((m) => m[1])
    expect(new Set(libs)).toEqual(new Set(['Servo.h', 'SoftwareSerial.h', 'stdint.h', 'string.h', 'avr/pgmspace.h']))
    expect(bundle.match(/^void (setup|loop)\(\)/gm)).toEqual(['void setup()', 'void loop()'])
  })
})

describe('firmware rules', () => {
  it('uses no dynamic memory, no String, no tone() and no blocking delay()', () => {
    for (const [name, text] of sources) {
      const c = code(text)
      expect(c, name).not.toMatch(/\b(malloc|calloc|realloc|free)\s*\(/)
      expect(c, name).not.toMatch(/\bnew\s+[A-Z_a-z]|\bdelete\s/)
      expect(c, name).not.toMatch(/\bString\b/)
      expect(c, name).not.toMatch(/\btone\s*\(/)
      expect(c, name).not.toMatch(/\bdelay\s*\(/) // only delayMicroseconds for the 10 µs trigger pulse
      expect(c, name).not.toMatch(/\bpulseIn\s*\(/) // unbounded by default: the sketch times the echo itself
    }
  })

  it('drives the motors only through the controller output and never PWMs the Timer1 pins', () => {
    const ino = code(sources[0][1])
    const pwmPins = [...ino.matchAll(/analogWrite\(Pins::(\w+)/g)].map((m) => m[1])
    expect(new Set(pwmPins)).toEqual(new Set(['MOTOR_EN1', 'MOTOR_EN2']))
    for (const [name, text] of sources.slice(1)) expect(code(text), name).not.toMatch(/digitalWrite|analogWrite|pinMode/)
    // Safe pin state before anything else in setup()
    const setup = ino.slice(ino.indexOf('void setup()'))
    expect(setup.indexOf('Hal::safeMotorPins()')).toBeLessThan(setup.indexOf('pinMode'))
  })

  it('keeps the Tinkercad pin map and marks the optional E-stop / grip sensor as not installed', () => {
    const pin = (name) => Number(config.match(new RegExp(`${name} = (\\d+);`))[1])
    expect({
      LDR_LEFT: pin('LDR_LEFT'), LDR_RIGHT: pin('LDR_RIGHT'), LINK_RX: pin('LINK_RX'), LINK_TX: pin('LINK_TX'),
      START_BUTTON: pin('START_BUTTON'), MOTOR_EN1: pin('MOTOR_EN1'), MOTOR_IN1: pin('MOTOR_IN1'), MOTOR_IN2: pin('MOTOR_IN2'),
      MOTOR_IN3: pin('MOTOR_IN3'), MOTOR_IN4: pin('MOTOR_IN4'), SERVO: pin('SERVO'), STATUS_LED: pin('STATUS_LED'),
      BUZZER: pin('BUZZER'), MOTOR_EN2: pin('MOTOR_EN2'), US_TRIG: pin('US_TRIG'), US_ECHO: pin('US_ECHO'),
    }).toEqual({
      LDR_LEFT: 14, LDR_RIGHT: 15, LINK_RX: 16, LINK_TX: 17, START_BUTTON: 2, MOTOR_EN1: 3, MOTOR_IN1: 4, MOTOR_IN2: 5,
      MOTOR_IN3: 6, MOTOR_IN4: 7, SERVO: 8, STATUS_LED: 9, BUZZER: 10, MOTOR_EN2: 11, US_TRIG: 12, US_ECHO: 13,
    })
    expect(config).toMatch(/bool estopInstalled = false;/)
    expect(config).toMatch(/bool gripSensorInstalled = false;/)
  })

  it('has one name per mission state and event (telemetry tables)', () => {
    const common = readFileSync(join(FW, 'src', 'FwCommon.h'), 'utf8')
    const enumCount = (name) => code(common.slice(common.indexOf(`enum ${name}`), common.indexOf('};', common.indexOf(`enum ${name}`))))
      .split(',').filter((s) => s.trim() && !/_COUNT/.test(s)).length
    const tableCount = (name) => {
      const start = common.indexOf(`${name}[]`)
      const literal = common.slice(start, common.indexOf(';', start)).match(/"([^"]*)"/g).join('').replace(/"/g, '')
      return literal.split('\\0').length
    }
    expect(tableCount('MISSION_STATE_NAMES')).toBe(enumCount('MissionState'))
    expect(tableCount('EVENT_NAMES')).toBe(enumCount('EventCode'))
  })
})
