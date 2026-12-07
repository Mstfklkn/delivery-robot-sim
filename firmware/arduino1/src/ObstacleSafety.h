// ADR-1 Arduino 1 firmware — HC-SR04 readings and the obstacle safety layer.
//
// One echo is measured per ultrasonicPeriodMs by EchoReading::measure() with BOUNDED waits
// (no pulseIn): ECHO must be low before the trigger, must rise within echoRiseTimeoutUs, and
// the pulse is timed for at most the configured range — worst case ≈ 3 ms + 11.8 ms. The pin
// and clock access is injected (the sketch passes digitalRead/micros, tests a simulated
// sensor), and all time arithmetic is micros()-wrap-safe. The timing is classified as:
//   VALID        an echo inside the range (distance in mm)
//   NO_ECHO      the sensor answered but nothing reflected within range — the path is clear
//   NO_RESPONSE  ECHO never rose: missing / disconnected / dead sensor  → counts as a FAULT
//   INVALID      closer than the blind zone, or an impossible value     → counts as a FAULT
// A disconnected ECHO wire therefore never looks like a clear path.
//
// ObstacleSafety states (priority 2, below the E-stop):
//   INITIALIZING  no confirmed reading yet — motion blocked
//   CLEAR         motion allowed
//   OBSTACLE_STOP a valid echo ≤ stopDistance — motion blocked at once (a single reading suffices)
//   SENSOR_FAULT  faultSamples consecutive NO_RESPONSE / INVALID readings — motion blocked
// Leaving a blocking state needs clearSamples consecutive clear readings (VALID ≥
// resumeDistance or NO_ECHO); any reading in between restarts the count (hysteresis).
// Whether the robot then actually moves again is decided by the mission state.
#ifndef ADR_OBSTACLE_SAFETY_H
#define ADR_OBSTACLE_SAFETY_H

#include "Config.h"

enum EchoStatus { ECHO_VALID = 0, ECHO_NONE, ECHO_NO_RESPONSE, ECHO_INVALID };
enum SafetyState { SAFE_INITIALIZING = 0, SAFE_CLEAR, SAFE_OBSTACLE_STOP, SAFE_SENSOR_FAULT };

struct EchoReading {
  uint8_t status;
  uint16_t distanceMm;  // VALID only

  /**
   * Classifies one bounded measurement.
   * @param rose  ECHO went HIGH within echoRiseTimeoutUs
   * @param ended ECHO went LOW again within the range window
   * @param widthUs measured HIGH time (µs)
   */
  static EchoReading classify(bool rose, bool ended, uint32_t widthUs, const RobotConfig &cfg) {
    EchoReading r;
    r.distanceMm = 0;
    if (!rose) {
      r.status = ECHO_NO_RESPONSE;
      return r;
    }
    if (!ended) {
      r.status = ECHO_NONE;
      return r;
    }
    uint32_t mm = widthUs * 343UL / 2000UL;  // speed of sound 343 m/s, there and back
    if (mm < cfg.minRangeMm) {
      r.status = ECHO_INVALID;
      return r;
    }
    if (mm > cfg.maxRangeMm) {
      r.status = ECHO_NONE;
      return r;
    }
    r.status = ECHO_VALID;
    r.distanceMm = (uint16_t)mm;
    return r;
  }

  /** Echo pulse width (µs) that corresponds to `mm`. */
  static uint32_t widthForMm(uint32_t mm) { return mm * 2000UL / 343UL; }

  /**
   * One bounded HC-SR04 measurement. `Io` provides bool echoHigh(), uint32_t nowUs() and
   * void trigger() (the 10 µs TRIG pulse).
   */
  template <class Io>
  static EchoReading measure(Io &io, const RobotConfig &cfg) {
    if (io.echoHigh()) {  // a previous pulse is still running (or ECHO is stuck high): unusable
      EchoReading r;
      r.status = ECHO_INVALID;
      r.distanceMm = 0;
      return r;
    }
    io.trigger();
    uint32_t t0 = io.nowUs();
    bool rose = false;
    while ((uint32_t)(io.nowUs() - t0) < cfg.echoRiseTimeoutUs) {
      if (io.echoHigh()) {
        rose = true;
        break;
      }
    }
    if (!rose) return classify(false, false, 0, cfg);
    uint32_t start = io.nowUs();
    uint32_t maxWidth = widthForMm(cfg.maxRangeMm) + 100;
    uint32_t width = 0;
    bool ended = false;
    while ((width = (uint32_t)(io.nowUs() - start)) < maxWidth) {
      if (!io.echoHigh()) {
        ended = true;
        break;
      }
    }
    return classify(true, ended, width, cfg);
  }
};

class ObstacleSafety {
 public:
  explicit ObstacleSafety(const RobotConfig &cfg) : cfg_(cfg) { reset(); }

  void reset() {
    state_ = SAFE_INITIALIZING;
    clearCount_ = 0;
    faultCount_ = 0;
    lastStatus_ = ECHO_NO_RESPONSE;
    historyCount_ = 0;
  }

  /** @return the event for a state change (EV_NONE if unchanged) */
  uint8_t update(const EchoReading &r) {
    lastStatus_ = r.status;
    if (r.status == ECHO_VALID) remember(r.distanceMm);
    bool failed = r.status == ECHO_NO_RESPONSE || r.status == ECHO_INVALID;
    faultCount_ = failed ? (uint8_t)(faultCount_ < 255 ? faultCount_ + 1 : 255) : 0;
    bool near = r.status == ECHO_VALID && r.distanceMm <= cfg_.stopDistanceMm;
    bool clear = (r.status == ECHO_VALID && r.distanceMm >= cfg_.resumeDistanceMm) || r.status == ECHO_NONE;

    if (faultCount_ >= cfg_.faultSamples) return enter(SAFE_SENSOR_FAULT);
    if (near) {
      clearCount_ = 0;
      return state_ == SAFE_SENSOR_FAULT ? (uint8_t)EV_NONE : enter(SAFE_OBSTACLE_STOP);
    }
    if (state_ == SAFE_CLEAR) return EV_NONE;
    clearCount_ = clear ? (uint8_t)(clearCount_ + 1) : 0;  // the hysteresis band and failures restart it
    if (clearCount_ >= cfg_.clearSamples) return enter(SAFE_CLEAR);
    return EV_NONE;
  }

  SafetyState state() const { return state_; }
  bool blocking() const { return state_ != SAFE_CLEAR; }
  uint8_t lastStatus() const { return lastStatus_; }

  /** Median of the last three valid distances (display / telemetry), or 0 if none. */
  uint16_t filteredMm() const {
    if (historyCount_ == 0) return 0;
    if (historyCount_ < 3) return history_[(uint8_t)(historyCount_ - 1)];
    uint16_t a = history_[0], b = history_[1], c = history_[2];
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
  }

 private:
  uint8_t enter(SafetyState s) {
    if (s == state_) return EV_NONE;
    SafetyState from = state_;
    state_ = s;
    clearCount_ = 0;
    if (s == SAFE_OBSTACLE_STOP) return EV_OBSTACLE;
    if (s == SAFE_SENSOR_FAULT) return EV_SENSOR_FAULT;
    if (s == SAFE_CLEAR) return from == SAFE_SENSOR_FAULT ? EV_SENSOR_OK : EV_CLEAR;
    return EV_NONE;
  }

  void remember(uint16_t mm) {
    if (historyCount_ < 3) {
      history_[historyCount_++] = mm;
      return;
    }
    history_[0] = history_[1];
    history_[1] = history_[2];
    history_[2] = mm;
  }

  const RobotConfig &cfg_;
  SafetyState state_ = SAFE_INITIALIZING;
  uint8_t clearCount_ = 0;
  uint8_t faultCount_ = 0;
  uint8_t lastStatus_ = ECHO_NO_RESPONSE;
  uint16_t history_[3] = {0, 0, 0};
  uint8_t historyCount_ = 0;
};

#endif
