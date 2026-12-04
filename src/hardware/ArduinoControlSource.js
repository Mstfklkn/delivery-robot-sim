/**
 * ARDUINO control source — integration interface for a future hardware bridge.
 *
 * No serial transport exists yet (Phase 8). When it does, motor requests decoded from the
 * Arduino link must enter the simulation ONLY through this class, which forwards them to
 * the ControlArbiter as source ARDUINO. They are therefore subject to the same ownership
 * rule and safety layers (Emergency Stop, obstacle stop) as manual and autonomous control.
 *
 * Note: Tinkercad offers no direct serial connection to the browser; a real link would use
 * physical hardware with Web Serial or a local bridge process.
 */
import { CONTROL_SOURCES } from '../robot/ControlArbiter.js'

export class ArduinoControlSource {
  /** @param {import('../robot/ControlArbiter.js').ControlArbiter} arbiter */
  constructor(arbiter) {
    this.arbiter = arbiter
    this.connected = false // set by a future transport
    this.lastRequest = null
  }

  /**
   * Requests signed PWM for both motors (−255…255).
   * @returns {boolean} false if ARDUINO does not currently own the motors (request ignored)
   */
  requestDrive(leftPwm, rightPwm) {
    this.lastRequest = Object.freeze({ left: leftPwm, right: rightPwm })
    return this.arbiter.submit(CONTROL_SOURCES.ARDUINO, leftPwm, rightPwm)
  }

  /** Requests a neutral command (also re-arms the source after an E-stop reset). */
  requestStop() {
    return this.requestDrive(0, 0)
  }
}
