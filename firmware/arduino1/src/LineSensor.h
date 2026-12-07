// ADR-1 Arduino 1 firmware — two LDR line sensors (A0 left, A1 right).
//
// Each LDR is a voltage divider read with analogRead (0–1023). Readings are calibrated
// against white floor and black tape, low-pass filtered (EMA), and turned into a "darkness"
// 0 (white) … 1 (black) that is independent of the divider orientation:
//
//   darkness = (white − reading) / (white − black), clamped to 0…1
//
// black()   darkness ≥ blackOn (stays black until < blackOff: hysteresis, no chatter)
// visible() darkness ≥ presenceLevel — the line edge is in the sensor's field of view
//
// Diagnostics expose raw, filtered and darkness values. Calibration capture records the
// minimum and maximum of the filtered readings while the operator sweeps the sensors over
// tape and floor.
#ifndef ADR_LINE_SENSOR_H
#define ADR_LINE_SENSOR_H

#include "Config.h"

class LineSensor {
 public:
  static const uint8_t LEFT = 0;
  static const uint8_t RIGHT = 1;

  explicit LineSensor(RobotConfig &cfg) : cfg_(cfg), primed_(false), capturing_(false) {
    for (uint8_t i = 0; i < 2; ++i) {
      raw_[i] = 0;
      filtered_[i] = 0;
      black_[i] = false;
      capMin_[i] = 1023;
      capMax_[i] = 0;
    }
  }

  void update(int16_t rawLeft, int16_t rawRight) {
    int16_t raw[2] = {rawLeft, rawRight};
    for (uint8_t i = 0; i < 2; ++i) {
      raw_[i] = (int16_t)Fw::clampI(raw[i], 0, 1023);
      filtered_[i] = primed_ ? filtered_[i] + cfg_.filterAlpha * ((float)raw_[i] - filtered_[i]) : (float)raw_[i];
      float d = darkness(i);
      black_[i] = black_[i] ? d >= cfg_.blackOff : d >= cfg_.blackOn;
      if (capturing_) {
        int16_t f = Fw::roundI(filtered_[i]);
        if (f < capMin_[i]) capMin_[i] = f;
        if (f > capMax_[i]) capMax_[i] = f;
      }
    }
    primed_ = true;
  }

  float darkness(uint8_t i) const {
    float white = (float)(i == LEFT ? cfg_.whiteLeft : cfg_.whiteRight);
    float black = (float)(i == LEFT ? cfg_.blackLeft : cfg_.blackRight);
    float span = white - black;
    if (Fw::absF(span) < 1.0f) return 0.0f;
    return Fw::clampF((white - filtered_[i]) / span, 0.0f, 1.0f);
  }

  bool black(uint8_t i) const { return black_[i]; }
  bool visible(uint8_t i) const { return darkness(i) >= cfg_.presenceLevel; }
  bool bothBlack() const { return black_[LEFT] && black_[RIGHT]; }
  bool anyVisible() const { return visible(LEFT) || visible(RIGHT); }
  /** Line error for steering: + = line toward the left sensor, − = toward the right. */
  float error() const { return darkness(LEFT) - darkness(RIGHT); }
  int16_t raw(uint8_t i) const { return raw_[i]; }
  int16_t filtered(uint8_t i) const { return Fw::roundI(filtered_[i]); }
  bool primed() const { return primed_; }

  /** Calibration is usable: white and black far enough apart on both sensors. */
  bool calibrated() const {
    return Fw::absI(cfg_.whiteLeft - cfg_.blackLeft) >= cfg_.minCalibrationSpan
        && Fw::absI(cfg_.whiteRight - cfg_.blackRight) >= cfg_.minCalibrationSpan;
  }

  void startCapture() {
    capturing_ = true;
    for (uint8_t i = 0; i < 2; ++i) {
      capMin_[i] = 1023;
      capMax_[i] = 0;
    }
  }

  /**
   * Ends a capture and applies it (white = the brighter extreme for the divider orientation).
   * @return false (calibration unchanged) if the sweep did not show enough contrast
   */
  bool finishCapture() {
    capturing_ = false;
    for (uint8_t i = 0; i < 2; ++i)
      if (capMax_[i] - capMin_[i] < cfg_.minCalibrationSpan) return false;
    int16_t hi[2] = {capMax_[0], capMax_[1]};
    int16_t lo[2] = {capMin_[0], capMin_[1]};
    cfg_.whiteLeft = cfg_.whiteReadsHigh ? hi[0] : lo[0];
    cfg_.blackLeft = cfg_.whiteReadsHigh ? lo[0] : hi[0];
    cfg_.whiteRight = cfg_.whiteReadsHigh ? hi[1] : lo[1];
    cfg_.blackRight = cfg_.whiteReadsHigh ? lo[1] : hi[1];
    return true;
  }

  bool capturing() const { return capturing_; }

 private:
  RobotConfig &cfg_;
  int16_t raw_[2];
  float filtered_[2];
  bool black_[2];
  bool primed_;
  bool capturing_;
  int16_t capMin_[2];
  int16_t capMax_[2];
};

#endif
