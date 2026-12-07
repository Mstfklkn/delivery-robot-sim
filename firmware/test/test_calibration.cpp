// LDR calibration validity, placeholder rejection and EEPROM persistence (CalibrationStore).
#include "TestFramework.h"
#include "../arduino1/src/CalibrationStore.h"

namespace {

void feed(LineSensor &s, int16_t l, int16_t r, int samples) {
  for (int i = 0; i < samples; ++i) s.update(l, r);
}

/** A capture with real contrast: sweeps both sensors over floor and tape. */
bool capture(LineSensor &s, int16_t white, int16_t black) {
  s.startCapture();
  feed(s, white, white, 10);
  feed(s, black, black, 10);
  return s.finishCapture();
}

}  // namespace

// ------------------------------------------------------------------------------- validity

TEST(calibration_placeholder_defaults_are_never_accepted) {
  RobotConfig cfg;  // white/black are simulator starting points, not measurements
  LineSensor s(cfg);
  CHECK(s.calibrationPlausible());
  CHECK(!s.calibrated());
  CHECK_EQ(s.calibrationSource(), CAL_PLACEHOLDER);
}

TEST(calibration_entered_in_the_config_counts_only_when_declared_measured) {
  RobotConfig cfg;
  cfg.ldrCalibrationMeasured = true;
  LineSensor s(cfg);
  CHECK(s.calibrated());
  CHECK_EQ(s.calibrationSource(), CAL_CONFIG);
}

TEST(calibration_plausibility_rejects_bad_values) {
  CHECK(LineSensor::plausible(920, 90, true, 100));
  CHECK(LineSensor::plausible(100, 900, false, 100));
  CHECK(!LineSensor::plausible(100, 900, true, 100));   // orientation contradicts the wiring
  CHECK(!LineSensor::plausible(920, 90, false, 100));
  CHECK(!LineSensor::plausible(500, 450, true, 100));   // not enough contrast
  CHECK(!LineSensor::plausible(1100, 90, true, 100));   // outside the 10-bit ADC range
  CHECK(!LineSensor::plausible(920, -5, true, 100));
  RobotConfig cfg;
  cfg.ldrCalibrationMeasured = true;
  cfg.whiteRight = 95;  // right sensor: white and black swapped by a typo
  cfg.blackRight = 900;
  LineSensor s(cfg);
  CHECK(!s.calibrationPlausible());
  CHECK(!s.calibrated());
}

TEST(calibration_capture_marks_the_sensor_calibrated) {
  RobotConfig cfg;
  LineSensor s(cfg);
  CHECK(capture(s, 870, 130));
  CHECK(s.calibrated());
  CHECK_EQ(s.calibrationSource(), CAL_CAPTURED);
  s.clearCalibration();
  CHECK(!s.calibrated());
  CHECK_EQ(s.calibrationSource(), CAL_PLACEHOLDER);
}

TEST(calibration_failed_capture_keeps_the_previous_state) {
  RobotConfig cfg;
  LineSensor s(cfg);
  feed(s, 600, 600, 20);
  s.startCapture();
  feed(s, 600, 610, 10);
  CHECK(!s.finishCapture());
  CHECK(!s.calibrated());
  CHECK_EQ(cfg.whiteLeft, 920);
}

// ------------------------------------------------------------------------------- persistence

TEST(calibration_record_round_trips) {
  RobotConfig a;
  a.whiteLeft = 870;
  a.whiteRight = 860;
  a.blackLeft = 130;
  a.blackRight = 140;
  uint8_t rec[CalibrationStore::SIZE];
  CalibrationStore::encode(a, rec);
  RobotConfig b;
  CHECK_EQ(CalibrationStore::decode(rec, b), CAL_LOAD_OK);
  CHECK_EQ(b.whiteLeft, 870);
  CHECK_EQ(b.whiteRight, 860);
  CHECK_EQ(b.blackLeft, 130);
  CHECK_EQ(b.blackRight, 140);
}

TEST(calibration_record_rejects_blank_corrupt_and_foreign_data) {
  RobotConfig good;
  good.whiteLeft = 870;
  uint8_t rec[CalibrationStore::SIZE];
  uint8_t blank[CalibrationStore::SIZE];
  CalibrationStore::erase(blank);
  RobotConfig cfg;
  CHECK_EQ(CalibrationStore::decode(blank, cfg), CAL_LOAD_EMPTY);  // a new board's EEPROM is 0xFF
  CHECK_EQ(cfg.whiteLeft, 920);

  CalibrationStore::encode(good, rec);
  rec[5] ^= 0x01;  // one flipped bit in a value
  CHECK_EQ(CalibrationStore::decode(rec, cfg), CAL_LOAD_CORRUPT);
  CHECK_EQ(cfg.whiteLeft, 920);

  CalibrationStore::encode(good, rec);
  rec[2] = (uint8_t)(CalibrationStore::VERSION + 1);  // written by another firmware version
  rec[CalibrationStore::SIZE - 1] = CalibrationStore::crc8(rec, CalibrationStore::SIZE - 1);
  CHECK_EQ(CalibrationStore::decode(rec, cfg), CAL_LOAD_CORRUPT);

  CalibrationStore::encode(good, rec);
  rec[0] = 'X';  // some other sketch's data
  rec[CalibrationStore::SIZE - 1] = CalibrationStore::crc8(rec, CalibrationStore::SIZE - 1);
  CHECK_EQ(CalibrationStore::decode(rec, cfg), CAL_LOAD_EMPTY);
  CHECK_EQ(cfg.whiteLeft, 920);
}

TEST(calibration_record_rejects_a_divider_orientation_change) {
  RobotConfig a;
  uint8_t rec[CalibrationStore::SIZE];
  CalibrationStore::encode(a, rec);
  RobotConfig b;
  b.whiteReadsHigh = false;  // the LDR dividers were rewired since the calibration
  b.whiteLeft = b.whiteRight = 100;
  b.blackLeft = b.blackRight = 900;
  CHECK_EQ(CalibrationStore::decode(rec, b), CAL_LOAD_MISMATCH);
  CHECK_EQ(b.whiteLeft, 100);
}

TEST(calibration_record_rejects_implausible_values_even_with_a_valid_checksum) {
  RobotConfig bad;
  bad.whiteLeft = 500;
  bad.blackLeft = 480;
  uint8_t rec[CalibrationStore::SIZE];
  CalibrationStore::encode(bad, rec);
  RobotConfig cfg;
  CHECK_EQ(CalibrationStore::decode(rec, cfg), CAL_LOAD_IMPLAUSIBLE);
  CHECK_EQ(cfg.whiteLeft, 920);
  CHECK_EQ(cfg.blackLeft, 90);
}

TEST(calibration_crc_detects_every_single_bit_error) {
  RobotConfig a;
  uint8_t rec[CalibrationStore::SIZE];
  CalibrationStore::encode(a, rec);
  int undetected = 0;
  for (uint8_t i = 0; i < CalibrationStore::SIZE; ++i) {
    for (uint8_t bitNo = 0; bitNo < 8; ++bitNo) {
      uint8_t copy[CalibrationStore::SIZE];
      for (uint8_t j = 0; j < CalibrationStore::SIZE; ++j) copy[j] = rec[j];
      copy[i] ^= (uint8_t)(1u << bitNo);
      RobotConfig cfg;
      if (CalibrationStore::decode(copy, cfg) == CAL_LOAD_OK) ++undetected;
    }
  }
  CHECK_EQ(undetected, 0);
}

TEST(calibration_forget_restores_the_config_values) {
  // Option B (measured values in Config.h) plus a later capture: forgetting the capture must
  // fall back to the Config.h values — the same ones the next boot would use
  RobotConfig cfg;
  cfg.ldrCalibrationMeasured = true;
  cfg.whiteLeft = cfg.whiteRight = 850;
  cfg.blackLeft = cfg.blackRight = 150;
  LineSensor s(cfg);
  CHECK(capture(s, 700, 300));
  CHECK(cfg.whiteLeft < 800);
  s.clearCalibration();
  CHECK_EQ(cfg.whiteLeft, 850);
  CHECK_EQ(cfg.whiteRight, 850);
  CHECK_EQ(cfg.blackLeft, 150);
  CHECK_EQ(cfg.blackRight, 150);
  CHECK(s.calibrated());
  CHECK_EQ(s.calibrationSource(), CAL_CONFIG);
}

TEST(calibration_forget_without_measured_config_values_leaves_the_robot_uncalibrated) {
  RobotConfig cfg;
  LineSensor s(cfg);
  CHECK(capture(s, 700, 300));
  s.clearCalibration();
  CHECK_EQ(cfg.whiteLeft, 920);  // back to the placeholders, which never count
  CHECK(!s.calibrated());
}

TEST(calibration_record_must_fit_in_the_eeprom) {
  CHECK(CalibrationStore::fits(0, 1024));
  CHECK(CalibrationStore::fits(1024 - CalibrationStore::SIZE, 1024));
  CHECK(!CalibrationStore::fits(1024 - CalibrationStore::SIZE + 1, 1024));
  CHECK(!CalibrationStore::fits(0xFFFF, 1024));
}
