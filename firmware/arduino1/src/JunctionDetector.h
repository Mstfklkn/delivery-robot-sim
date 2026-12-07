// ADR-1 Arduino 1 firmware — junction and station-marker detection (two LDRs).
//
// A "black region" = both sensors black (white flickers shorter than blackGapToleranceMs
// do not end it). It is classified by how long it lasts while following the line:
//   MARKER    both black ≥ markerMs — reported as soon as the time is reached (a station pad)
//   JUNCTION  a region that ended after barMinMs … barMaxMs (a crossing bar under both sensors)
//   otherwise ignored (too short = noise; between barMax and markerMs = ambiguous broad black,
//             deliberately NOT a marker)
// After any region the detector must see both sensors not-black for rearmMs before it counts
// again, junctions must be minJunctionSpacingMs apart, and a region already under the
// sensors when detection starts (e.g. leaving a station pad) is ignored — so one feature is
// never reported twice.
//
// One-sensor pulses (left / right deviations) are reported as steering information only:
// with two sensors they cannot be told apart from normal corrections, so they are not
// treated as side branches.
#ifndef ADR_JUNCTION_DETECTOR_H
#define ADR_JUNCTION_DETECTOR_H

#include "LineSensor.h"

enum Deviation { DEV_NONE = 0, DEV_LEFT, DEV_RIGHT, DEV_BOTH };

class JunctionDetector {
 public:
  explicit JunctionDetector(const RobotConfig &cfg) : cfg_(cfg) { reset(); }

  /** Starts (or restarts) detection; anything already under the sensors is ignored. */
  void reset() {
    blackMs_ = 0;
    gapMs_ = 0;
    clearMs_ = 0;
    armed_ = false;
    markerFired_ = false;
    sinceJunctionMs_ = 0xFFFF;
  }

  /** @return EV_JUNCTION, EV_MARKER or EV_NONE */
  uint8_t update(const LineSensor &s, uint16_t dtMs) {
    sinceJunctionMs_ = (uint16_t)Fw::clampI((int32_t)sinceJunctionMs_ + dtMs, 0, 0xFFFF);
    bool both = s.bothBlack();
    deviation_ = both ? DEV_BOTH : s.black(LineSensor::LEFT) ? DEV_LEFT : s.black(LineSensor::RIGHT) ? DEV_RIGHT : DEV_NONE;

    if (both) {
      gapMs_ = 0;
      clearMs_ = 0;
      blackMs_ = (uint16_t)Fw::clampI((int32_t)blackMs_ + dtMs, 0, 0xFFFF);
      if (armed_ && !markerFired_ && blackMs_ >= cfg_.markerMs) {
        markerFired_ = true;
        return EV_MARKER;
      }
      return EV_NONE;
    }
    if (blackMs_ > 0) {
      gapMs_ += dtMs;
      if (gapMs_ <= cfg_.blackGapToleranceMs) return EV_NONE;  // short flicker: region continues
      uint16_t duration = blackMs_;
      bool counted = armed_ && !markerFired_;
      blackMs_ = 0;
      gapMs_ = 0;
      markerFired_ = false;
      armed_ = false;
      clearMs_ = 0;
      if (counted && duration >= cfg_.barMinMs && duration <= cfg_.barMaxMs && sinceJunctionMs_ >= cfg_.minJunctionSpacingMs) {
        sinceJunctionMs_ = 0;
        return EV_JUNCTION;
      }
      return EV_NONE;
    }
    clearMs_ = (uint16_t)Fw::clampI((int32_t)clearMs_ + dtMs, 0, 0xFFFF);
    if (!armed_ && clearMs_ >= cfg_.rearmMs) armed_ = true;
    return EV_NONE;
  }

  bool armed() const { return armed_; }
  uint8_t deviation() const { return deviation_; }
  uint16_t blackMs() const { return blackMs_; }

 private:
  const RobotConfig &cfg_;
  uint16_t blackMs_ = 0;
  uint16_t gapMs_ = 0;
  uint16_t clearMs_ = 0;
  uint16_t sinceJunctionMs_ = 0xFFFF;
  bool armed_ = false;
  bool markerFired_ = false;
  uint8_t deviation_ = DEV_NONE;
};

#endif
