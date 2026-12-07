/**
 * Phase 7: the simulation must not contradict the firmware.
 *  1. The simulated telemetry (src/telemetry/) uses the firmware's own tables and constants —
 *     read here from the firmware headers.
 *  2. Simulator parameters that model a firmware behaviour have the firmware's value.
 *  3. Where the simulator deliberately differs, the difference is listed (and documented in
 *     docs/ARDUINO2_TELEMETRY.md § "Firmware-to-simulation mapping"); a new drift fails here.
 */
import { describe, it, expect } from 'vitest'
import { readFileSync } from 'node:fs'
import { join } from 'node:path'
import { STATE_NAMES, EVENT_NAMES, STATE_LABELS, EVENT_LABELS, ERROR_CODES } from '../../src/telemetry/protocol.js'
import { ARDUINO1_TELEMETRY, LINK_WIRE, RX_CONFIG } from '../../src/telemetry/config.js'
import { MISSION_STATE } from '../../src/packages/DeliveryMission.js'
import { DEFAULT_CONFIG, LDR_MODEL, ULTRASONIC_MODEL } from '../../src/utils/Constants.js'

const FW = new URL('../../firmware/', import.meta.url).pathname
const read = (path) => readFileSync(join(FW, path), 'utf8')
const fwCommon = read('arduino1/src/FwCommon.h')
const fwConfig = read('arduino1/src/Config.h')
const fwTelemetry = read('arduino1/src/Telemetry.h')
const rxCommon = read('arduino2/src/RxCommon.h')
const rxConfig = read('arduino2/src/RxConfig.h')
const rxParser = read('arduino2/src/FrameParser.h')
const deliveryMission = readFileSync(new URL('../../src/packages/DeliveryMission.js', import.meta.url), 'utf8')

/** Entries of a NUL-separated C string table. */
function table(text, name) {
  const start = text.indexOf(`${name}[]`)
  if (start < 0) throw new Error(`table ${name} not found`)
  return text.slice(start, text.indexOf(';', start)).match(/"([^"]*)"/g).join('').replace(/"/g, '').split('\\0')
}

/** Numeric value of `<field> = <number>` (first occurrence; f / UL suffixes allowed). */
function field(text, name) {
  const m = new RegExp(`\\b${name} = (-?[\\d.]+)[fUL]*[;,]`).exec(text)
  if (!m) throw new Error(`field ${name} not found`)
  return Number(m[1])
}

describe('simulated telemetry uses the firmware protocol', () => {
  it('has the firmware state and event names in the wire order', () => {
    expect(STATE_NAMES).toEqual(table(fwCommon, 'MISSION_STATE_NAMES'))
    expect(STATE_NAMES).toEqual(table(rxCommon, 'RX_STATE_NAMES'))
    expect(EVENT_NAMES).toEqual(table(fwCommon, 'EVENT_NAMES'))
    expect(EVENT_NAMES).toEqual(table(rxCommon, 'RX_EVENT_NAMES'))
  })

  it('shows the firmware LCD labels and error codes', () => {
    expect(STATE_LABELS).toEqual(table(rxCommon, 'RX_STATE_LABELS'))
    expect(EVENT_LABELS).toEqual(table(rxCommon, 'RX_EVENT_LABELS'))
    expect(ERROR_CODES).toEqual(table(rxParser, 'RX_ERROR_CODES'))
  })

  it('uses the firmware timing, buffer sizes and value ranges', () => {
    expect(ARDUINO1_TELEMETRY).toEqual({
      controlPeriodMs: field(fwConfig, 'controlPeriodMs'),
      dataIntervalMs: field(fwConfig, 'dataIntervalMs'),
      heartbeatMs: field(fwConfig, 'heartbeatMs'),
      stateRefreshMs: field(fwConfig, 'stateRefreshMs'),
      bufferSize: field(fwTelemetry, 'SIZE'),
      periodicReserve: field(fwTelemetry, 'PERIODIC_RESERVE'),
      overflowNoticeRoom: Number(/freeBytes\(\) >= (\d+)\)/.exec(fwTelemetry)[1]),
    })
    expect(LINK_WIRE.baud).toBe(field(fwConfig, 'linkBaud'))
    expect(LINK_WIRE.baud).toBe(field(rxConfig, 'linkBaud'))
    expect(RX_CONFIG).toEqual({
      linkTimeoutMs: field(rxConfig, 'linkTimeoutMs'),
      dataStaleMs: field(rxConfig, 'dataStaleMs'),
      maxBytesPerLoop: field(rxConfig, 'maxBytesPerLoop'),
      renderIntervalMs: field(rxConfig, 'renderIntervalMs'),
      buttonDebounceMs: field(rxConfig, 'buttonDebounceMs'),
      ldrMax: field(rxConfig, 'ldrMax'),
      distanceMinCode: field(rxConfig, 'distanceMinCode'),
      distanceMaxCm: field(rxConfig, 'distanceMaxCm'),
      maxLine: field(rxParser, 'MAX_LINE'),
    })
  })

  it('reports the simulator mission states with the firmware names', () => {
    expect(Object.values(MISSION_STATE)).toEqual(STATE_NAMES)
  })
})

describe('simulator parameters that model firmware behaviour have the firmware value', () => {
  const pairs = [
    ['obstacle stop distance (mm)', DEFAULT_CONFIG.obstacleThresholdCm * 10, 'stopDistanceMm'],
    ['obstacle resume distance (mm)', DEFAULT_CONFIG.obstacleClearCm * 10, 'resumeDistanceMm'],
    ['ultrasonic range (mm)', DEFAULT_CONFIG.ultrasonicRangeCm * 10, 'maxRangeMm'],
    ['ultrasonic blind zone (mm)', ULTRASONIC_MODEL.minRangeCm * 10, 'minRangeMm'],
    ['ultrasonic period (ms)', DEFAULT_CONFIG.ultrasonicIntervalMs, 'ultrasonicPeriodMs'],
    ['clear readings to resume', DEFAULT_CONFIG.obstacleClearSamples, 'clearSamples'],
    ['failed readings to fault', DEFAULT_CONFIG.sensorFaultSamples, 'faultSamples'],
    ['LDR / control period (ms)', DEFAULT_CONFIG.sensorSampleIntervalMs, 'controlPeriodMs'],
    ['line base PWM', DEFAULT_CONFIG.lineBasePwm, 'basePwm'],
    ['line search PWM', DEFAULT_CONFIG.lineSearchPwm, 'searchPwm'],
    ['line-loss delay (ms)', DEFAULT_CONFIG.lineLossMs, 'lineLossMs'],
    ['junction turn PWM', DEFAULT_CONFIG.navTurnPwm, 'turnPwm'],
    ['station marker dwell (ms)', DEFAULT_CONFIG.deliveryMarkerMs, 'markerMs'],
    ['gripper open (°)', DEFAULT_CONFIG.gripperOpenDeg, 'gripperOpenDeg'],
    ['gripper closed (°)', DEFAULT_CONFIG.gripperClosedDeg, 'gripperClosedDeg'],
    ['pickup creep PWM', DEFAULT_CONFIG.pickupApproachPwm, 'pickupPwm'],
    ['LDR white reading', LDR_MODEL.whiteAdc, 'whiteLeft'],
    ['LDR black reading', LDR_MODEL.blackAdc, 'blackLeft'],
    ['hand-off pause (ms)', Number(/const HANDOFF_MS = (\d+)/.exec(deliveryMission)[1]), 'handoffMs'],
  ]
  for (const [label, sim, firmwareField] of pairs) {
    it(`${label}: simulator ${sim} = firmware ${firmwareField}`, () => {
      expect(sim).toBe(field(fwConfig, firmwareField))
    })
  }
})

describe('documented simulator ↔ firmware differences (docs/ARDUINO2_TELEMETRY.md)', () => {
  // Each entry: [simulator value, firmware field, reason]. If one of these becomes equal (or the
  // value changes), update the documentation table and move it to the parity list above.
  const differences = [
    [DEFAULT_CONFIG.lineSearchTimeoutMs, 5000, 'searchTimeoutMs', 4000],
    [DEFAULT_CONFIG.servoSpeedDegPerSec, 150, 'servoDegPerSec', 90],
    [DEFAULT_CONFIG.pickupRetries, 2, 'pickupRetries', 1],
    [DEFAULT_CONFIG.packageHandlingTimeoutMs, 15000, 'handlingTimeoutMs', 8000],
    [DEFAULT_CONFIG.pidKp, 260, 'kp', 160],
    [DEFAULT_CONFIG.pidKd, 12, 'kd', 8],
  ]
  for (const [sim, simDocumented, firmwareField, firmwareDocumented] of differences) {
    it(`${firmwareField}: simulator ${simDocumented}, firmware ${firmwareDocumented}`, () => {
      expect(sim).toBe(simDocumented)
      expect(field(fwConfig, firmwareField)).toBe(firmwareDocumented)
    })
  }
})

describe('events the simulated Arduino 1 never sends are documented (docs § 9)', () => {
  it('lists exactly the firmware events the bridge and the queue cannot produce', () => {
    const src = (path) => readFileSync(new URL(`../../src/telemetry/${path}`, import.meta.url), 'utf8')
    const sent = new Set([
      ...[...src('TelemetryBridge.js').matchAll(/EVENT\.([A-Z_]+)/g)].map((m) => m[1]),
      ...[...src('Arduino1Telemetry.js').matchAll(/EVENT\.([A-Z_]+)/g)].map((m) => m[1]),
    ])
    const never = EVENT_NAMES.filter((e) => e !== 'NONE' && !sent.has(e))
    const doc = readFileSync(new URL('../../docs/ARDUINO2_TELEMETRY.md', import.meta.url), 'utf8')
    const bullet = /\*\*Events the simulator never sends:\*\*([\s\S]*?)\. They come/.exec(doc)[1]
    const documented = [...bullet.matchAll(/`([A-Z_]+)`/g)].map((m) => m[1])
    expect(documented).toEqual(never)
  })
})
