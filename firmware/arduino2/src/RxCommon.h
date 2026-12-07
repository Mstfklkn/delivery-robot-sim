// ADR-1 Arduino 2 firmware — common helpers and the protocol name tables.
//
// Portable C++11 without Arduino.h: every logic module compiles and runs on the host for unit
// tests, and links together with the Arduino 1 headers in the end-to-end link test. All names
// here are distinct from Arduino 1's (Rx*, RX_*), so both firmwares can share one test binary.
//
// Tinkercad accepts only one .ino file and the Arduino builder inserts prototypes for free
// functions at the top of a sketch, so all helpers live inside structs.
#ifndef ADR2_RX_COMMON_H
#define ADR2_RX_COMMON_H

#include <stdint.h>
#include <string.h>

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ADR2_PROGMEM PROGMEM
#define ADR2_READ_BYTE(p) pgm_read_byte(p)
#else
#define ADR2_PROGMEM
#define ADR2_READ_BYTE(p) (*(const uint8_t *)(p))
#endif

// Mission states and events, in Arduino 1's order (firmware/arduino1/src/FwCommon.h). The
// order is the wire contract's index: test_link.cpp sends every Arduino 1 name through the
// real Arduino 1 Telemetry and checks it arrives with the same index, and a Vitest check
// compares the tables textually.
enum RxStateIndex {
  RXS_IDLE = 0,
  RXS_NAVIGATING_TO_PICKUP,
  RXS_PICKUP_IN_PROGRESS,
  RXS_PACKAGE_SECURED,
  RXS_NAVIGATING_TO_DELIVERY,
  RXS_DELIVERY_IN_PROGRESS,
  RXS_DELIVERY_CONFIRMED,
  RXS_NAVIGATING_TO_END,
  RXS_COMPLETED,
  RXS_FAILED,
  RXS_ABORTED,
  RXS_COUNT
};

enum RxEventIndex {
  RXE_NONE = 0,
  RXE_BOOT,
  RXE_START,
  RXE_START_REFUSED,
  RXE_OPERATOR_STOP,
  RXE_ESTOP,
  RXE_ESTOP_RESET,
  RXE_ESTOP_UNAVAILABLE,
  RXE_OBSTACLE,
  RXE_CLEAR,
  RXE_SENSOR_FAULT,
  RXE_SENSOR_OK,
  RXE_LINE_LOST,
  RXE_LINE_FOUND,
  RXE_LINE_FAILED,
  RXE_JUNCTION,
  RXE_MARKER,
  RXE_LINE_END,
  RXE_JUNCTION_MISSED,
  RXE_ROUTE_MISMATCH,
  RXE_TURN_FAILED,
  RXE_GRIP_UNVERIFIED,
  RXE_GRIP_VERIFIED,
  RXE_GRIP_EMPTY,
  RXE_PICKUP_FAILED,
  RXE_RELEASE_UNVERIFIED,
  RXE_RELEASE_VERIFIED,
  RXE_RELEASE_FAILED,
  RXE_HANDLING_TIMEOUT,
  RXE_LEG_TIMEOUT,
  RXE_MISSION_TIMEOUT,
  RXE_GRIPPER_LOCKED,
  RXE_TLM_OVERFLOW,
  RXE_ROUTE_INVALID,
  RXE_SENSOR_UNCALIBRATED,
  RXE_CALIBRATING,
  RXE_CALIBRATED,
  RXE_CALIBRATION_FAILED,
  RXE_COUNT
};

/** Wire names (exactly as Arduino 1 sends them), NUL-separated, in flash on AVR. */
static const char RX_STATE_NAMES[] ADR2_PROGMEM =
    "IDLE\0NAVIGATING_TO_PICKUP\0PICKUP_IN_PROGRESS\0PACKAGE_SECURED\0NAVIGATING_TO_DELIVERY\0"
    "DELIVERY_IN_PROGRESS\0DELIVERY_CONFIRMED\0NAVIGATING_TO_END\0COMPLETED\0FAILED\0ABORTED";

static const char RX_EVENT_NAMES[] ADR2_PROGMEM =
    "NONE\0BOOT\0START\0START_REFUSED\0OPERATOR_STOP\0ESTOP\0ESTOP_RESET\0ESTOP_UNAVAILABLE\0"
    "OBSTACLE\0CLEAR\0SENSOR_FAULT\0SENSOR_OK\0LINE_LOST\0LINE_FOUND\0LINE_FAILED\0JUNCTION\0MARKER\0"
    "LINE_END\0JUNCTION_MISSED\0ROUTE_MISMATCH\0TURN_FAILED\0GRIP_UNVERIFIED\0GRIP_VERIFIED\0GRIP_EMPTY\0"
    "PICKUP_FAILED\0RELEASE_UNVERIFIED\0RELEASE_VERIFIED\0RELEASE_FAILED\0HANDLING_TIMEOUT\0LEG_TIMEOUT\0"
    "MISSION_TIMEOUT\0GRIPPER_LOCKED\0TLM_OVERFLOW\0ROUTE_INVALID\0SENSOR_UNCALIBRATED\0"
    "CALIBRATING\0CALIBRATED\0CALIBRATION_FAILED";

/** 16x2 LCD labels (≤ 16 characters), same order as the wire names. */
static const char RX_STATE_LABELS[] ADR2_PROGMEM =
    "IDLE\0TO PICKUP\0PICKING UP\0PKG SECURED\0TO DELIVERY\0DELIVERING\0DELIVERED\0TO END\0"
    "COMPLETED\0FAILED\0ABORTED";

static const char RX_EVENT_LABELS[] ADR2_PROGMEM =
    "NONE\0BOOT\0START\0START REFUSED\0OPERATOR STOP\0E-STOP\0E-STOP RESET\0E-STOP N/A\0"
    "OBSTACLE\0PATH CLEAR\0SENSOR FAULT\0SENSOR OK\0LINE LOST\0LINE FOUND\0LINE FAILED\0JUNCTION\0"
    "MARKER\0LINE END\0JUNCTION MISSED\0ROUTE MISMATCH\0TURN FAILED\0GRIP UNVERIFIED\0GRIP VERIFIED\0"
    "GRIP EMPTY\0PICKUP FAILED\0RELEASE UNVERIF.\0RELEASE VERIFIED\0RELEASE FAILED\0HANDLING TIMEOUT\0"
    "LEG TIMEOUT\0MISSION TIMEOUT\0GRIPPER LOCKED\0TELEMETRY OVERFL\0ROUTE INVALID\0LDR UNCALIBRATED\0"
    "CALIBRATING\0CALIBRATED\0CALIB. FAILED";

struct Rx {
  /** millis()-wrap-safe "at least ms have passed since `since`". */
  static bool elapsed(uint32_t now, uint32_t since, uint32_t ms) { return (uint32_t)(now - since) >= ms; }
  static uint32_t age(uint32_t now, uint32_t since) { return (uint32_t)(now - since); }

  /** Entry `index` of a NUL-separated (flash) table into `out` (NUL-terminated); returns its length. */
  static uint8_t copyName(const char *table, uint8_t index, char *out, uint8_t size) {
    const char *p = table;
    while (index > 0) {
      while (ADR2_READ_BYTE(p) != 0) ++p;
      ++p;
      --index;
    }
    uint8_t n = 0;
    while (n + 1 < size) {
      char c = (char)ADR2_READ_BYTE(p + n);
      if (c == 0) break;
      out[n++] = c;
    }
    out[n] = 0;
    return n;
  }

  /** Index of `name` (length len) in a table of `count` entries, or -1. */
  static int8_t findName(const char *table, uint8_t count, const char *name, uint8_t len) {
    const char *p = table;
    for (uint8_t i = 0; i < count; ++i) {
      uint8_t n = 0;
      while (n < len && (char)ADR2_READ_BYTE(p + n) == name[n]) ++n;
      if (n == len && ADR2_READ_BYTE(p + n) == 0) return (int8_t)i;
      while (ADR2_READ_BYTE(p) != 0) ++p;
      ++p;
    }
    return -1;
  }

  /** Writes v right-aligned into out[0..width) (space padded); "*" fill if it does not fit. */
  static void putInt(char *out, uint8_t width, int32_t v) {
    char digits[12];
    uint8_t d = 0;
    bool neg = v < 0;
    uint32_t u = neg ? (uint32_t)(-(v + 1)) + 1u : (uint32_t)v;
    do {
      digits[d++] = (char)('0' + u % 10u);
      u /= 10u;
    } while (u > 0 && d < 11);
    if (neg) digits[d++] = '-';
    if (d > width) {
      for (uint8_t i = 0; i < width; ++i) out[i] = '*';
      return;
    }
    for (uint8_t i = 0; i < width; ++i) out[i] = ' ';
    for (uint8_t i = 0; i < d; ++i) out[width - 1 - i] = digits[i];
  }

  /** Copies a C string into out (no terminator), at most max characters; returns the count. */
  static uint8_t put(char *out, const char *text, uint8_t max) {
    uint8_t n = 0;
    while (n < max && text[n] != 0) {
      out[n] = text[n];
      ++n;
    }
    return n;
  }
};

#endif
