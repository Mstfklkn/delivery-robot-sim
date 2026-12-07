// ADR-1 Arduino 1 firmware — Emergency Stop latch (priority 1) and the start button.
//
// E-STOP AVAILABILITY: the existing circuit has NO emergency-stop input. The firmware is
// ready for one (normally-closed switch on A4 to GND, INPUT_PULLUP: a pressed button or a
// broken wire both read "open" = stop), but until it is wired and estopInstalled is set,
// the E-stop is UNAVAILABLE: telemetry reports E:ESTOP_UNAVAILABLE at boot and nothing in
// software pretends otherwise. A software latch is never equivalent to a hardware E-stop
// that cuts motor power (see docs: wire it in series with the L293D motor supply too).
//
// Behaviour when installed: an open circuit latches immediately; the latch survives the
// switch being closed again; reset needs the circuit closed AND a deliberate operator action
// (start button held ≥ 3 s). Reset restarts nothing — a new start press is required.
#ifndef ADR_EMERGENCY_STOP_H
#define ADR_EMERGENCY_STOP_H

#include "Config.h"

class EmergencyStop {
 public:
  explicit EmergencyStop(const RobotConfig &cfg) : cfg_(cfg), latched_(false), healthy_(true) {}

  bool available() const { return cfg_.estopInstalled; }
  bool latched() const { return latched_; }
  bool circuitClosed() const { return healthy_; }

  /** @param circuitClosed input level: true = NC contact closed (normal) */
  uint8_t update(bool circuitClosed) {
    healthy_ = circuitClosed;
    if (!cfg_.estopInstalled) return EV_NONE;
    if (!circuitClosed && !latched_) {
      latched_ = true;
      return EV_ESTOP;
    }
    return EV_NONE;
  }

  /** @return EV_ESTOP_RESET if released (only with the circuit closed again) */
  uint8_t requestReset() {
    if (!latched_ || !healthy_) return EV_NONE;
    latched_ = false;
    return EV_ESTOP_RESET;
  }

 private:
  const RobotConfig &cfg_;
  bool latched_;
  bool healthy_;
};

enum ButtonEvent { BTN_NONE = 0, BTN_SHORT, BTN_LONG };

/**
 * Debounced push button. A press only counts after the button has been seen released
 * since power-up (a stuck or wrongly configured button can never start a mission at boot).
 * SHORT is reported on release (held < longMs), LONG once when held ≥ longMs.
 */
class Button {
 public:
  static const uint16_t DEBOUNCE_MS = 30;
  static const uint16_t LONG_MS = 3000;

  Button() : stable_(false), lastRaw_(false), rawSinceMs_(0), pressedAtMs_(0), seenReleased_(false), longFired_(false) {}

  uint8_t update(bool rawPressed, uint32_t nowMs) {
    if (rawPressed != lastRaw_) {
      lastRaw_ = rawPressed;
      rawSinceMs_ = nowMs;
    }
    bool settled = Fw::elapsed(nowMs, rawSinceMs_, DEBOUNCE_MS);
    if (!settled || rawPressed == stable_) {
      if (settled && !stable_) seenReleased_ = true;  // released and stable: the button is armed
      if (stable_ && seenReleased_ && !longFired_ && Fw::elapsed(nowMs, pressedAtMs_, LONG_MS)) {
        longFired_ = true;
        return BTN_LONG;
      }
      return BTN_NONE;
    }
    stable_ = rawPressed;
    if (stable_) {
      pressedAtMs_ = nowMs;
      longFired_ = false;
      return BTN_NONE;
    }
    // Released
    if (!seenReleased_) {
      seenReleased_ = true;
      return BTN_NONE;  // the press that was in progress at boot never counts
    }
    return longFired_ ? BTN_NONE : BTN_SHORT;
  }

  bool pressed() const { return stable_; }
  bool armed() const { return seenReleased_; }

 private:
  bool stable_;
  bool lastRaw_;
  uint32_t rawSinceMs_;
  uint32_t pressedAtMs_;
  bool seenReleased_;
  bool longFired_;
};

#endif
