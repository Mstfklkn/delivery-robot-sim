// ADR-1 Arduino 1 firmware — status LED (D9) and buzzer (D10) patterns.
//
// Both pins are plain digital outputs: the Servo library owns Timer1 (no analogWrite on
// D9/D10), and tone() would take Timer2, which generates the motor PWM on D3 and D11.
// The buzzer is therefore driven on/off (an ACTIVE buzzer beeps; a passive piezo only
// clicks — see docs). Patterns are computed from the time, never with delay().
//
// LED: E-stop 10 Hz · sensor fault 8 Hz · obstacle stop 4 Hz · running solid ·
//      ready (IDLE) 1 Hz · failed/aborted 2 Hz · completed solid · not ready: short flash 0.5 Hz
#ifndef ADR_STATUS_INDICATOR_H
#define ADR_STATUS_INDICATOR_H

#include "Config.h"

enum LedPattern { LED_OFF = 0, LED_SOLID, LED_READY, LED_NOT_READY, LED_RUNNING, LED_OBSTACLE, LED_FAULT, LED_ESTOP, LED_ENDED };

class StatusIndicator {
 public:
  StatusIndicator() : beepsLeft_(0), beepOnMs_(0), beepStartMs_(0) {}

  static bool led(uint8_t pattern, uint32_t nowMs) {
    switch (pattern) {
      case LED_SOLID:
      case LED_RUNNING: return true;
      case LED_READY: return (nowMs % 1000) < 500;
      case LED_NOT_READY: return (nowMs % 2000) < 100;
      case LED_OBSTACLE: return (nowMs % 250) < 125;
      case LED_FAULT: return (nowMs % 125) < 62;
      case LED_ESTOP: return (nowMs % 100) < 50;
      case LED_ENDED: return (nowMs % 500) < 250;
      default: return false;
    }
  }

  /** Queues `count` beeps of `onMs` (each followed by the same pause). Replaces a running pattern. */
  void beep(uint8_t count, uint16_t onMs, uint32_t nowMs) {
    beepsLeft_ = count;
    beepOnMs_ = onMs;
    beepStartMs_ = nowMs;
  }

  bool buzzer(uint32_t nowMs) {
    if (beepsLeft_ == 0) return false;
    uint32_t t = nowMs - beepStartMs_;
    uint32_t period = 2UL * beepOnMs_;
    if (t >= period * beepsLeft_) {
      beepsLeft_ = 0;
      return false;
    }
    return (t % period) < beepOnMs_;
  }

 private:
  uint8_t beepsLeft_;
  uint16_t beepOnMs_;
  uint32_t beepStartMs_;
};

#endif
