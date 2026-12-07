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
//
// calibrated() is true only for a PLAUSIBLE calibration from a real source: a capture, a
// record loaded from EEPROM, or values the operator declared measured in Config.h
// (ldrCalibrationMeasured). The simulator placeholder values in Config.h never count.
// Plausible = every value inside the 10-bit ADC range, white–black ≥ minCalibrationSpan, and
// white on the side whiteReadsHigh says (catches swapped values and a rewired divider).
#ifndef ADR_LINE_SENSOR_H
#define ADR_LINE_SENSOR_H

#include "Config.h"

enum CalibrationSource { CAL_PLACEHOLDER = 0, CAL_CONFIG, CAL_STORED, CAL_CAPTURED };

class LineSensor {
 public:
  static const uint8_t LEFT = 0;
  static const uint8_t RIGHT = 1;

  explicit LineSensor(RobotConfig &cfg) : cfg_(cfg), primed_(false), capturing_(false), source_(CAL_PLACEHOLDER) {
    // The Config.h values, restored when a captured / stored calibration is forgotten
    configWhite_[LEFT] = cfg.whiteLeft;
    configWhite_[RIGHT] = cfg.whiteRight;
    configBlack_[LEFT] = cfg.blackLeft;
    configBlack_[RIGHT] = cfg.blackRight;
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

  /** One sensor's white/black pair is usable (range, contrast, orientation). */
  static bool plausible(int16_t white, int16_t black, bool whiteReadsHigh, int16_t minSpan) {
    if (white < 0 || white > 1023 || black < 0 || black > 1023) return false;
    if ((whiteReadsHigh ? white - black : black - white) < minSpan) return false;
    return true;
  }

  bool calibrationPlausible() const {
    return plausible(cfg_.whiteLeft, cfg_.blackLeft, cfg_.whiteReadsHigh, cfg_.minCalibrationSpan)
        && plausible(cfg_.whiteRight, cfg_.blackRight, cfg_.whiteReadsHigh, cfg_.minCalibrationSpan);
  }

  /** Where the active calibration came from (placeholder = nothing measured yet). */
  uint8_t calibrationSource() const {
    if (source_ == CAL_PLACEHOLDER && cfg_.ldrCalibrationMeasured) return CAL_CONFIG;
    return source_;
  }

  /** Usable for a mission: plausible AND measured (never the placeholder defaults). */
  bool calibrated() const { return calibrationPlausible() && calibrationSource() != CAL_PLACEHOLDER; }

  /** Marks the current values as coming from a validated EEPROM record. */
  void markStored() { source_ = CAL_STORED; }

  /**
   * Forgets a captured / stored calibration: back to the Config.h values (what the next boot
   * without an EEPROM record uses). They count only if declared measured.
   */
  void clearCalibration() {
    cfg_.whiteLeft = configWhite_[LEFT];
    cfg_.whiteRight = configWhite_[RIGHT];
    cfg_.blackLeft = configBlack_[LEFT];
    cfg_.blackRight = configBlack_[RIGHT];
    source_ = CAL_PLACEHOLDER;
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
    source_ = CAL_CAPTURED;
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
  uint8_t source_;
  int16_t configWhite_[2];
  int16_t configBlack_[2];
  int16_t capMin_[2];
  int16_t capMax_[2];
};

#endif
