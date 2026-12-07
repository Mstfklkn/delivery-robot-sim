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
    expect(new Set(libs)).toEqual(new Set(['Servo.h', 'SoftwareSerial.h', 'EEPROM.h', 'stdint.h', 'string.h', 'avr/pgmspace.h']))
    expect(bundle.match(/^void (setup|loop)\(\)/gm)).toEqual(['void setup()', 'void loop()'])
  })

  it('contains every firmware module exactly once', () => {
    // (Dependency order is checked by the compilers: npm run firmware:compile builds this file)
    const modules = [...bundleArduino1().matchAll(/^\/\/ ===== (.+) =====$/gm)].map((m) => m[1])
    const headers = readdirSync(join(FW, 'src')).map((f) => `src/${f}`)
    expect([...modules].sort()).toEqual(['arduino1.ino', ...headers].sort())
  })

  it('defines every type once and no free functions besides setup() and loop()', () => {
    const c = code(bundleArduino1())
    const types = [...c.matchAll(/^(?:class|struct|enum)\s+(\w+)\s*(?::[^{;]*)?\{/gm)].map((m) => m[1])
    expect(types.length).toBeGreaterThan(20)
    expect(types.filter((t, i) => types.indexOf(t) !== i)).toEqual([])
    // The Arduino builder generates prototypes for free functions at the top of the sketch,
    // before the types they use: keep everything else inside structs / classes
    const freeFunctions = [...c.matchAll(/^[A-Za-z_][\w:<>,\s*&]*?\b(\w+)\s*\([^;{]*\)\s*(?:const\s*)?\{/gm)]
      .map((m) => m[1]).filter((n) => !['if', 'for', 'while', 'switch'].includes(n))
    expect(freeFunctions).toEqual(['setup', 'loop'])
  })

  it('uses only C++ features the Arduino AVR toolchain supports', () => {
    const c = code(bundleArduino1())
    expect(c).not.toMatch(/\b(throw|try|catch|typeid|dynamic_cast)\b/) // -fno-exceptions, no RTTI
    expect(c).not.toMatch(/\bstd::/) // no C++ standard library on AVR
    expect(c).not.toMatch(/#include\s+<(vector|string|map|functional|memory|iostream|cmath)>/)
    expect(c).not.toMatch(/\b(auto|decltype|constexpr|nullptr)\b|\[\[/) // keep to plain C++11 for older Tinkercad compilers
    expect(c).not.toMatch(/\b(double|long double)\b/) // double is float on AVR anyway: be explicit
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

  it('bounds every loop in the sketch and the echo measurement', () => {
    // The sketch's only loops walk the free RAM, bounded by the stack pointer or the end of RAM
    const ino = code(sources[0][1])
    expect(ino).not.toMatch(/\bdo\s*\{/)
    const fors = [...ino.matchAll(/for\s*\(([^;]*);([^;]*);/g)].map((m) => m[2].trim())
    expect(fors.length).toBeGreaterThan(0)
    for (const cond of fors) expect(cond, cond).toMatch(/^i < (sizeof\(\w+\)|CalibrationStore::SIZE)$/) // fixed-size arrays
    const loops = [...ino.matchAll(/while\s*\((.*)\)/g)].map((m) => m[1])
    expect(loops).toEqual(['p < limit', 'p + n < (const uint8_t *)RAMEND && p[n] == STACK_CANARY'])
    expect(ino).toMatch(/uint8_t \*limit = \(uint8_t \*\)\(SP - 32\);/)
    // At most one USB command per loop pass: serial input can never starve the control loop
    expect(ino).toMatch(/if \(Serial\.available\(\) > 0\) Hal::handleCommand\(Serial\.read\(\)\);/)
    const echo = code(readFileSync(join(FW, 'src', 'ObstacleSafety.h'), 'utf8'))
    const echoLoops = [...echo.matchAll(/while\s*\((.*)\)\s*\{/g)].map((m) => m[1])
    expect(echoLoops).toHaveLength(2)
    for (const cond of echoLoops) expect(cond).toMatch(/io\.nowUs\(\) - (t0|start)\)\)? < (cfg\.echoRiseTimeoutUs|maxWidth)/)
  })

  it('has a single motor path: only applyMotion sets motor targets, behind the safety block', () => {
    const rc = code(readFileSync(join(FW, 'src', 'RobotController.h'), 'utf8'))
    expect(rc.match(/motors_\.setTarget\(/g)).toHaveLength(1)
    const apply = rc.slice(rc.indexOf('void applyMotion('), rc.indexOf('}', rc.indexOf('void applyMotion(')))
    expect(apply).toMatch(/if \(block_ != BLOCK_NONE\) motors_\.stopNow\(\);\s*else motors_\.setTarget\(request\);/)
    // Priority order of the safety layers: E-stop, obstacle, sensor fault, mission state
    const block = rc.slice(rc.indexOf('uint8_t blockReason()'), rc.indexOf('void applyMotion('))
    const order = ['BLOCK_ESTOP', 'BLOCK_OBSTACLE', 'BLOCK_SENSOR', 'BLOCK_MISSION'].map((b) => block.indexOf(b))
    expect(order.every((v, i) => v > 0 && (i === 0 || v > order[i - 1]))).toBe(true)
  })

  it('ships the LDR placeholders as uncalibrated', () => {
    expect(config).toMatch(/bool ldrCalibrationMeasured = false;/)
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
