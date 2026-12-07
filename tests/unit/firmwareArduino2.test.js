/**
 * Phase 7: static checks on the Arduino 2 (LCD telemetry display) sources and its Tinkercad
 * bundle. The logic itself is tested natively (npm run test:firmware, suite "Arduino 2 + link")
 * and compiled for the ATmega328P (npm run firmware:compile).
 */
import { describe, it, expect } from 'vitest'
import { readFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import { bundleArduino2, BUNDLE2_PATH } from '../../firmware/tools/bundle.mjs'

const FW1 = new URL('../../firmware/arduino1/', import.meta.url).pathname
const FW2 = new URL('../../firmware/arduino2/', import.meta.url).pathname
const sources = [
  ['arduino2.ino', readFileSync(join(FW2, 'arduino2.ino'), 'utf8')],
  ...readdirSync(join(FW2, 'src')).map((f) => [`src/${f}`, readFileSync(join(FW2, 'src', f), 'utf8')]),
]
const code = (text) => text.replace(/\/\/.*$/gm, '').replace(/\/\*[\s\S]*?\*\//g, '')
const ino = code(sources[0][1])
const rxConfig = readFileSync(join(FW2, 'src', 'RxConfig.h'), 'utf8')

/** Names of a NUL-separated C string table, e.g. RX_STATE_NAMES. */
function table(text, name) {
  const start = text.indexOf(`${name}[]`)
  if (start < 0) throw new Error(`table ${name} not found`)
  const literal = text.slice(start, text.indexOf(';', start)).match(/"([^"]*)"/g).join('').replace(/"/g, '')
  return literal.split('\\0')
}

describe('Arduino 2 Tinkercad bundle', () => {
  it('is up to date with the modular sources (npm run firmware:bundle)', () => {
    expect(readFileSync(BUNDLE2_PATH, 'utf8')).toBe(bundleArduino2())
  })

  it('is one self-contained sketch: no local includes, only standard libraries', () => {
    const bundle = bundleArduino2()
    expect(bundle).not.toMatch(/#include\s+"/)
    const libs = [...bundle.matchAll(/#include\s+<([^>]+)>/g)].map((m) => m[1])
    expect(new Set(libs)).toEqual(new Set(['LiquidCrystal.h', 'SoftwareSerial.h', 'stdint.h', 'string.h', 'avr/pgmspace.h']))
    expect(bundle.match(/^void (setup|loop)\(\)/gm)).toEqual(['void setup()', 'void loop()'])
  })

  it('contains every module exactly once and no free functions besides setup() and loop()', () => {
    const bundle = bundleArduino2()
    const modules = [...bundle.matchAll(/^\/\/ ===== (.+) =====$/gm)].map((m) => m[1])
    const headers = readdirSync(join(FW2, 'src')).map((f) => `src/${f}`)
    expect([...modules].sort()).toEqual(['arduino2.ino', ...headers].sort())
    const c = code(bundle)
    const types = [...c.matchAll(/^(?:class|struct|enum)\s+(\w+)\s*(?::[^{;]*)?\{/gm)].map((m) => m[1])
    expect(types.filter((t, i) => types.indexOf(t) !== i)).toEqual([])
    const freeFunctions = [...c.matchAll(/^[A-Za-z_][\w:<>,\s*&]*?\b(\w+)\s*\([^;{]*\)\s*(?:const\s*)?\{/gm)]
      .map((m) => m[1]).filter((n) => !['if', 'for', 'while', 'switch'].includes(n))
    expect(freeFunctions).toEqual(['setup', 'loop'])
  })

  it('uses only C++ features the Arduino AVR toolchain and Tinkercad support', () => {
    const c = code(bundleArduino2())
    expect(c).not.toMatch(/\b(throw|try|catch|typeid|dynamic_cast)\b/)
    expect(c).not.toMatch(/\bstd::/)
    expect(c).not.toMatch(/\b(auto|decltype|constexpr|nullptr)\b|\[\[/)
    expect(c).not.toMatch(/\b(double|long double|float)\b/)
  })
})

describe('Arduino 2 firmware rules', () => {
  it('never blocks: no delay(), no dynamic memory, no String, no pulseIn()', () => {
    for (const [name, text] of sources) {
      const c = code(text)
      expect(c, name).not.toMatch(/\bdelay\s*\(|\bdelayMicroseconds\s*\(/)
      expect(c, name).not.toMatch(/\b(malloc|calloc|realloc|free)\s*\(|\bnew\s+[A-Z_a-z]|\bdelete\s/)
      expect(c, name).not.toMatch(/\bString\b/)
      expect(c, name).not.toMatch(/\bpulseIn\s*\(|\bwhile\s*\(\s*!?\s*link\.available/)
    }
  })

  it('bounds the receive work per loop pass and clears the LCD only once, in setup()', () => {
    const loop = ino.slice(ino.indexOf('void loop()'))
    // Only the bytes buffered when the pass starts, at most maxBytesPerLoop; the overflow is
    // checked before and after, and handled after those (pre-gap) bytes
    const snapshot = loop.indexOf('int waiting = link.available();')
    const lostBefore = loop.indexOf('bool lost = link.overflow();')
    const read = loop.indexOf('while (budget > 0) {')
    const handled = loop.indexOf('if (lost || link.overflow()) display.receiveOverflow();')
    expect(snapshot).toBeGreaterThan(-1)
    expect(snapshot < lostBefore && lostBefore < read && read < handled).toBe(true)
    expect(loop).toMatch(/budget = waiting < \(int\)config\.maxBytesPerLoop \? \(uint8_t\)waiting : config\.maxBytesPerLoop;/)
    expect(loop).toMatch(/--budget;/)
    expect(loop).toMatch(/if \(Serial\.available\(\) > 0\) Console::handle\(Serial\.read\(\)\);/)
    expect(ino.match(/lcd\.clear\(\)/g)).toHaveLength(1)
    expect(ino.slice(ino.indexOf('void setup()'), ino.indexOf('void loop()'))).toMatch(/lcd\.clear\(\)/)
    for (const [name, text] of sources.slice(1)) expect(code(text), name).not.toMatch(/digitalWrite|digitalRead|analogWrite|pinMode|millis\(\)/)
  })

  it('keeps the circuit pins, adds only free pins and has no pin conflicts', () => {
    const pin = (name) => Number(rxConfig.match(new RegExp(`${name} = (\\d+);`))[1])
    const pins = {
      LINK_RX: pin('LINK_RX'), LINK_TX: pin('LINK_TX'), SCREEN_BUTTON: pin('SCREEN_BUTTON'), LCD_RS: pin('LCD_RS'), LCD_E: pin('LCD_E'),
      LCD_D4: pin('LCD_D4'), LCD_D5: pin('LCD_D5'), LCD_D6: pin('LCD_D6'), LCD_D7: pin('LCD_D7'),
    }
    // The existing Tinkercad circuit: link on D2, LCD RS/E/D4-D7 on D8-D13
    expect(pins).toEqual({ LINK_RX: 2, LINK_TX: 3, SCREEN_BUTTON: 4, LCD_RS: 8, LCD_E: 9, LCD_D4: 10, LCD_D5: 11, LCD_D6: 12, LCD_D7: 13 })
    const used = Object.values(pins)
    expect(new Set(used).size).toBe(used.length) // every pin has one job
    expect(used).not.toContain(0) // D0 / D1 stay with the USB serial port
    expect(used).not.toContain(1)
    // The LCD constructor and the link use exactly these pins
    expect(ino).toMatch(/LiquidCrystal lcd\(RxPins::LCD_RS, RxPins::LCD_E, RxPins::LCD_D4, RxPins::LCD_D5, RxPins::LCD_D6, RxPins::LCD_D7\);/)
    expect(ino).toMatch(/SoftwareSerial link\(RxPins::LINK_RX, RxPins::LINK_TX\);/)
    expect(ino).toMatch(/pinMode\(RxPins::SCREEN_BUTTON, INPUT_PULLUP\);/)
  })

  it('matches Arduino 1: same baud rate and the same state / event names in the same order', () => {
    const a1Config = readFileSync(join(FW1, 'src', 'Config.h'), 'utf8')
    const a1Common = readFileSync(join(FW1, 'src', 'FwCommon.h'), 'utf8')
    const rxCommon = readFileSync(join(FW2, 'src', 'RxCommon.h'), 'utf8')
    const baud = (text) => Number(text.match(/linkBaud = (\d+);/)[1])
    expect(baud(rxConfig)).toBe(9600)
    expect(baud(a1Config)).toBe(baud(rxConfig))
    expect(table(rxCommon, 'RX_STATE_NAMES')).toEqual(table(a1Common, 'MISSION_STATE_NAMES'))
    expect(table(rxCommon, 'RX_EVENT_NAMES')).toEqual(table(a1Common, 'EVENT_NAMES'))
    // The link timeout covers several of Arduino 1's heartbeats, the staleness several D: periods
    const num = (text, name) => Number(text.match(new RegExp(`${name} = (\\d+);`))[1])
    expect(num(rxConfig, 'linkTimeoutMs')).toBeGreaterThanOrEqual(3 * num(a1Config, 'heartbeatMs'))
    expect(num(rxConfig, 'dataStaleMs')).toBeGreaterThanOrEqual(3 * num(a1Config, 'dataIntervalMs'))
  })

  it('has a 16-character LCD label for every state and event', () => {
    const rxCommon = readFileSync(join(FW2, 'src', 'RxCommon.h'), 'utf8')
    const states = table(rxCommon, 'RX_STATE_LABELS')
    const events = table(rxCommon, 'RX_EVENT_LABELS')
    expect(states).toHaveLength(table(rxCommon, 'RX_STATE_NAMES').length)
    expect(events).toHaveLength(table(rxCommon, 'RX_EVENT_NAMES').length)
    for (const label of [...states, ...events]) {
      expect(label.length, label).toBeGreaterThan(0)
      expect(label.length, label).toBeLessThanOrEqual(16)
      expect(label, label).toMatch(/^[ -~]+$/) // the HD44780 ROM shows printable ASCII reliably
    }
  })
})
