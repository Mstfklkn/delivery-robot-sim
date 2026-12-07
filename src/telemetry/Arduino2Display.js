/**
 * Port of firmware/arduino2/src/TelemetryDisplay.h: the display unit — receive, keep time,
 * switch screens with the D4 button, draw at most every renderIntervalMs.
 *
 * Every loop pass the sketch calls receive(byte, now) for each available byte (bounded by
 * maxBytesPerLoop) and then update(now, buttonDown). The LCD is modelled by `shown`, the
 * characters it displays; update() reports how many characters it had to write.
 */
import { TelemetryModel } from './TelemetryModel.js'
import { renderScreen, diffFrames, BLANK_SHADOW } from './LcdScreens.js'
import { SCREEN, SCREEN_COUNT, elapsedMs } from './protocol.js'
import { RX_CONFIG } from './config.js'

/**
 * Debounced push button (ScreenButton). A button already held at power-up is ignored until it
 * has been released once, so a stuck or held button cannot cycle the screens.
 */
export class ScreenButton {
  constructor(cfg = RX_CONFIG) {
    this.cfg = cfg
    this.started = false
    this.raw = false
    this.stable = false
    this.armed = false
    this.changedMs = 0
  }

  /** @returns {boolean} true once per debounced press */
  update(nowMs, down) {
    if (!this.started) {
      this.started = true
      this.raw = down
      this.stable = down
      this.armed = !down
      this.changedMs = nowMs
      return false
    }
    if (down !== this.raw) {
      this.raw = down
      this.changedMs = nowMs
    }
    if (this.raw === this.stable || !elapsedMs(nowMs, this.changedMs, this.cfg.buttonDebounceMs)) return false
    this.stable = this.raw
    if (!this.stable) {
      this.armed = true
      return false
    }
    return this.armed
  }
}

export class Arduino2Display {
  constructor(cfg = RX_CONFIG) {
    this.cfg = cfg
    this.model = new TelemetryModel(cfg)
    this.button = new ScreenButton(cfg)
    this.begin(0)
  }

  begin(nowMs) {
    this.model.reset(nowMs)
    this.screenIndex = SCREEN.MAIN
    this.lastRenderMs = nowMs
    this.forceRender = true
    this.lcd = BLANK_SHADOW
    this.charsWritten = 0
  }

  receive(b, nowMs) {
    this.model.feed(b, nowMs)
  }

  receiveOverflow() {
    this.model.noteOverflow()
  }

  /**
   * Timeouts, button and the LCD refresh: at most every renderIntervalMs, immediately after a
   * screen change. @returns {number} characters written to the LCD
   */
  update(nowMs, buttonDown) {
    this.model.tick(nowMs)
    if (this.button.update(nowMs, buttonDown)) {
      this.screenIndex = (this.screenIndex + 1) % SCREEN_COUNT
      this.forceRender = true
    }
    if (!this.forceRender && !elapsedMs(nowMs, this.lastRenderMs, this.cfg.renderIntervalMs)) return 0
    this.forceRender = false
    this.lastRenderMs = nowMs
    const next = renderScreen(this.model, this.screenIndex, nowMs)
    const written = diffFrames(this.lcd, next).reduce((n, run) => n + run.text.length, 0)
    this.lcd = next
    this.charsWritten += written
    return written
  }

  get screen() {
    return this.screenIndex
  }

  /** The two rows the LCD shows now (NUL characters before the first refresh). */
  get shown() {
    return this.lcd
  }
}
