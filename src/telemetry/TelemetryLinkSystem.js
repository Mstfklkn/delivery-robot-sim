/**
 * The simulated two-Arduino telemetry chain, run as a Simulation step hook after every
 * controller (so it reports the state the step produced):
 *
 *   TelemetryBridge ─► Arduino1Telemetry ─► SerialLink (9600 baud, 63 B RX buffer) ─► Arduino2Display
 *   (simulator → RobotController::report)   (wire time, cut, noise)                  (parser, model, LCD)
 *
 * Arduino 1 reports every controlPeriodMs and transmits at the wire rate; Arduino 2 runs one
 * loop pass per physics step in the order of firmware/arduino2/arduino2.ino:
 *   read only the bytes buffered when the pass starts (≤ maxBytesPerLoop), handle an overflow
 *   after them, then update(now, D4 button) — timeouts, screen button, rate-limited LCD.
 * Both Arduinos read the simulation clock (millis() = whole simulated milliseconds), so pausing
 * the simulation pauses them and every run with the same inputs is identical.
 */
import { Arduino1Telemetry } from './Arduino1Telemetry.js'
import { Arduino2Display } from './Arduino2Display.js'
import { SerialLink } from './SerialLink.js'
import { TelemetryBridge } from './TelemetryBridge.js'
import { ARDUINO1_TELEMETRY, RX_CONFIG } from './config.js'
import { LINK_NAMES, ERROR_CODES, SCREEN_NAMES, STATE_NAMES, EVENT_NAMES } from './protocol.js'

/** Simulated D4 press: held this long (> 30 ms debounce), then released this long before the next. */
const PRESS_DOWN_MS = 80
const PRESS_UP_MS = 80
const MAX_QUEUED_PRESSES = 10
const toMillis = (seconds) => Math.floor(seconds * 1000 + 1e-6)

export class TelemetryLinkSystem {
  /**
   * @param {{sources: {safety?: object, line?: object, navigation?: object}, seed?: number,
   *          estopInstalled?: boolean, gripSensorInstalled?: boolean}} options
   */
  constructor({ sources, seed = 1, estopInstalled = true, gripSensorInstalled = false }) {
    this.arduino1 = new Arduino1Telemetry(ARDUINO1_TELEMETRY)
    this.bridge = new TelemetryBridge({ telemetry: this.arduino1, sources, estopInstalled, gripSensorInstalled })
    this.wire = new SerialLink({ seed })
    this.arduino2 = new Arduino2Display(RX_CONFIG)
    this.nowMs = 0
    this.started = false
    this.nextControlMs = 0
    this.stallUntilMs = 0
    this.press = Object.freeze({ queued: 0, downUntil: -1, upUntil: -1 })
    this.step = this.step.bind(this)
  }

  /** Simulation step hook. */
  step(dt, simTime) {
    const now = toMillis(simTime)
    this.nowMs = now
    if (!this.started) this.start(now)
    if (now >= this.nextControlMs) {
      this.bridge.report(now)
      // Fixed-rate control period (average 20 ms at any physics rate); a stall never bunches ticks
      this.nextControlMs = Math.max(this.nextControlMs + ARDUINO1_TELEMETRY.controlPeriodMs, now)
    }
    // Arduino 1 writes what the wire carries until the next step (SoftwareSerial TX blocks per byte)
    const nextMs = toMillis(simTime + dt)
    this.wire.transmit(this.arduino1.pump(this.wire.slots(now, nextMs - now)), now)
    this.wire.deliver(now)
    if (now >= this.stallUntilMs) this.arduino2Pass(now)
  }

  start(now) {
    this.started = true
    this.bridge.begin(now)
    this.wire.reset(now)
    this.arduino2.begin(now)
    this.nextControlMs = now + ARDUINO1_TELEMETRY.controlPeriodMs
  }

  /** One Arduino 2 loop() pass (arduino2.ino). */
  arduino2Pass(now) {
    const waiting = this.wire.available
    const budget = Math.min(waiting, RX_CONFIG.maxBytesPerLoop)
    const lost = this.wire.takeOverflow()
    this.wire.read(budget).forEach((b) => this.arduino2.receive(b, now))
    if (lost || this.wire.takeOverflow()) this.arduino2.receiveOverflow()
    this.arduino2.update(now, this.buttonDown(now))
  }

  buttonDown(now) {
    const { queued, downUntil, upUntil } = this.press
    if (now < downUntil) return true
    if (now < upUntil) return false
    if (queued > 0) {
      this.press = Object.freeze({ queued: queued - 1, downUntil: now + PRESS_DOWN_MS, upUntil: now + PRESS_DOWN_MS + PRESS_UP_MS })
      return true
    }
    return false
  }

  /** Presses Arduino 2's D4 screen button once (queued, so rapid clicks all count). */
  pressButton() {
    const queued = Math.min(MAX_QUEUED_PRESSES, this.press.queued + 1)
    this.press = Object.freeze({ ...this.press, queued })
  }

  /** Cuts (false) or restores (true) the A3 → D2 wire. */
  setConnected(connected) {
    this.wire.connected = Boolean(connected)
  }

  get connected() {
    return this.wire.connected
  }

  /** Corrupts about 3 % of the bytes on the wire (deterministic, seeded). */
  setNoise(on) {
    this.wire.noise = Boolean(on)
  }

  get noise() {
    return this.wire.noise
  }

  /** Arduino 2 runs no loop pass for `ms` (its receive buffer fills and overflows). */
  stallArduino2(ms) {
    const pause = Math.max(0, ms)
    this.stallUntilMs = this.nowMs + pause
    // A D4 press in progress is held through the stall, so the debouncer still sees it
    const { downUntil, upUntil } = this.press
    if (this.nowMs < upUntil) this.press = Object.freeze({ ...this.press, downUntil: downUntil + pause, upUntil: upUntil + pause })
  }

  /** Immutable view for the dashboard and the tests. */
  get snapshot() {
    const m = this.arduino2.model
    const now = this.nowMs
    const lcd = this.arduino2.shown.map((row) => row.replace(/\0/g, ' '))
    return Object.freeze({
      lcd: Object.freeze(lcd),
      screen: this.arduino2.screen,
      screenName: SCREEN_NAMES[this.arduino2.screen],
      link: LINK_NAMES[m.link],
      stateKnown: m.stateKnown,
      state: m.stateKnown ? STATE_NAMES[m.state] : null,
      lastEvent: m.haveEvent ? EVENT_NAMES[m.event] : null,
      rxAgeMs: m.link === 0 ? null : m.rxAgeMs(now),
      validFrames: m.validFrames,
      errors: m.errors,
      overflows: m.overflows,
      linkLosses: m.linkLosses,
      lastError: ERROR_CODES[m.lastError],
      lcdCharsWritten: this.arduino2.charsWritten,
      wire: Object.freeze({ connected: this.wire.connected, noise: this.wire.noise, ...this.wire.stats }),
      arduino1: Object.freeze({
        pending: this.arduino1.pending, droppedPeriodic: this.arduino1.droppedPeriodic,
        lastEvents: Object.freeze(this.bridge.lastEvents.map((e) => EVENT_NAMES[e])),
      }),
      stalled: now < this.stallUntilMs,
    })
  }
}
