// ADR-1 Arduino 1 firmware — LDR calibration record (persisted in EEPROM by the sketch).
//
// 13 bytes:  'A' 'L' version flags  wL wR bL bR (int16 little-endian)  CRC-8
//   flags bit 0 = whiteReadsHigh at the time of the capture
// decode() applies the record ONLY if every check passes, else the configuration is left
// untouched and the robot stays uncalibrated (it then refuses to start):
//   EMPTY        no record of ours (a new board reads 0xFF, or another sketch's data)
//   CORRUPT      wrong version or checksum (an interrupted write, a worn cell)
//   MISMATCH     captured with the other divider orientation — the wiring/config changed
//   IMPLAUSIBLE  values out of range or without enough contrast
// Only the encode/decode logic lives here (host-tested); EEPROM access is in the sketch,
// which writes only on an explicit operator command while no mission runs (EEPROM.update:
// unchanged bytes are not rewritten, so the ≈ 100 000-cycle endurance is not a concern).
#ifndef ADR_CALIBRATION_STORE_H
#define ADR_CALIBRATION_STORE_H

#include "LineSensor.h"

enum CalibrationLoad { CAL_LOAD_OK = 0, CAL_LOAD_EMPTY, CAL_LOAD_CORRUPT, CAL_LOAD_MISMATCH, CAL_LOAD_IMPLAUSIBLE };

struct CalibrationStore {
  static const uint8_t SIZE = 13;
  static const uint8_t MAGIC0 = 'A';
  static const uint8_t MAGIC1 = 'L';
  static const uint8_t VERSION = 1;

  static void encode(const RobotConfig &cfg, uint8_t *out) {
    out[0] = MAGIC0;
    out[1] = MAGIC1;
    out[2] = VERSION;
    out[3] = cfg.whiteReadsHigh ? 1 : 0;
    putI16(out + 4, cfg.whiteLeft);
    putI16(out + 6, cfg.whiteRight);
    putI16(out + 8, cfg.blackLeft);
    putI16(out + 10, cfg.blackRight);
    out[SIZE - 1] = crc8(out, SIZE - 1);
  }

  /** The record at `addr` lies inside an EEPROM of `eepromSize` bytes. */
  static bool fits(uint16_t addr, uint16_t eepromSize) {
    return eepromSize >= SIZE && addr <= (uint16_t)(eepromSize - SIZE);
  }

  /** An erased record (what a blank EEPROM holds). */
  static void erase(uint8_t *out) {
    for (uint8_t i = 0; i < SIZE; ++i) out[i] = 0xFF;
  }

  /** Validates `in` and, only if it is fully valid, applies it to `cfg`. */
  static uint8_t decode(const uint8_t *in, RobotConfig &cfg) {
    if (in[0] != MAGIC0 || in[1] != MAGIC1) return CAL_LOAD_EMPTY;
    if (in[2] != VERSION || crc8(in, SIZE - 1) != in[SIZE - 1]) return CAL_LOAD_CORRUPT;
    if ((in[3] & 1) != (cfg.whiteReadsHigh ? 1 : 0)) return CAL_LOAD_MISMATCH;
    int16_t wl = getI16(in + 4), wr = getI16(in + 6), bl = getI16(in + 8), br = getI16(in + 10);
    if (!LineSensor::plausible(wl, bl, cfg.whiteReadsHigh, cfg.minCalibrationSpan)
        || !LineSensor::plausible(wr, br, cfg.whiteReadsHigh, cfg.minCalibrationSpan))
      return CAL_LOAD_IMPLAUSIBLE;
    cfg.whiteLeft = wl;
    cfg.whiteRight = wr;
    cfg.blackLeft = bl;
    cfg.blackRight = br;
    return CAL_LOAD_OK;
  }

  /** CRC-8, polynomial 0x07 (detects every single-bit and every burst error ≤ 8 bits). */
  static uint8_t crc8(const uint8_t *data, uint8_t n) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < n; ++i) {
      crc ^= data[i];
      for (uint8_t b = 0; b < 8; ++b) crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1);
    }
    return crc;
  }

 private:
  static void putI16(uint8_t *p, int16_t v) {
    p[0] = (uint8_t)((uint16_t)v & 0xFF);
    p[1] = (uint8_t)((uint16_t)v >> 8);
  }
  static int16_t getI16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
};

#endif
