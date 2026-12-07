// ADR-1 Arduino 1 firmware — common types and helpers.
//
// Portable C++11: no Arduino.h here, so every logic module compiles and runs on the host
// for unit tests. Only the sketch (arduino1.ino) touches pins, Servo and SoftwareSerial.
//
// Tinkercad note: the sketch is also shipped as ONE generated .ino file. The Arduino
// preprocessor inserts prototypes for free functions at the top of a sketch, so free
// functions here only use built-in types; everything else lives inside structs/classes.
#ifndef ADR_FW_COMMON_H
#define ADR_FW_COMMON_H

#include <stdint.h>
#include <string.h>

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ADR_PROGMEM PROGMEM
#define ADR_READ_BYTE(p) pgm_read_byte(p)
#else
#define ADR_PROGMEM
#define ADR_READ_BYTE(p) (*(const uint8_t *)(p))
#endif

/** Signed wheel duty: −255 (full reverse) … +255 (full forward), Arduino analogWrite scale. */
struct WheelCommand {
  int16_t left;
  int16_t right;
};

struct Fw {
  static int32_t clampI(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }
  static float clampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
  static int32_t absI(int32_t v) { return v < 0 ? -v : v; }
  static float absF(float v) { return v < 0 ? -v : v; }
  static int16_t roundI(float v) { return (int16_t)(v < 0 ? v - 0.5f : v + 0.5f); }
  /** millis()-wrap-safe "at least ms have passed since `since`". */
  static bool elapsed(uint32_t now, uint32_t since, uint32_t ms) { return (uint32_t)(now - since) >= ms; }
  static WheelCommand cmd(int16_t left, int16_t right) {
    WheelCommand c;
    c.left = left;
    c.right = right;
    return c;
  }
  static WheelCommand stop() { return cmd(0, 0); }
  static bool isStop(const WheelCommand &c) { return c.left == 0 && c.right == 0; }
};

/**
 * Names stored as one NUL-separated string (in flash on AVR, so they cost no SRAM).
 * copy() writes entry `index` into `out` (always NUL-terminated) and returns its length.
 */
struct Names {
  static uint8_t copy(const char *table, uint8_t index, char *out, uint8_t size) {
    const char *p = table;
    while (index > 0) {
      while (ADR_READ_BYTE(p) != 0) ++p;
      ++p;
      --index;
    }
    uint8_t n = 0;
    while (n + 1 < size) {
      char c = (char)ADR_READ_BYTE(p + n);
      if (c == 0) break;
      out[n++] = c;
    }
    out[n] = 0;
    return n;
  }
};

// ----------------------------------------------------------------------------- mission states
// Order must match MISSION_STATE_NAMES.
enum MissionState {
  MS_IDLE = 0,
  MS_NAVIGATING_TO_PICKUP,
  MS_PICKUP_IN_PROGRESS,
  MS_PACKAGE_SECURED,
  MS_NAVIGATING_TO_DELIVERY,
  MS_DELIVERY_IN_PROGRESS,
  MS_DELIVERY_CONFIRMED,
  MS_NAVIGATING_TO_END,
  MS_COMPLETED,
  MS_FAILED,
  MS_ABORTED,
  MS_COUNT
};

static const char MISSION_STATE_NAMES[] ADR_PROGMEM =
    "IDLE\0NAVIGATING_TO_PICKUP\0PICKUP_IN_PROGRESS\0PACKAGE_SECURED\0NAVIGATING_TO_DELIVERY\0"
    "DELIVERY_IN_PROGRESS\0DELIVERY_CONFIRMED\0NAVIGATING_TO_END\0COMPLETED\0FAILED\0ABORTED";

// ----------------------------------------------------------------------------- telemetry events
// Order must match EVENT_NAMES.
enum EventCode {
  EV_NONE = 0,
  EV_BOOT,
  EV_START,
  EV_START_REFUSED,
  EV_OPERATOR_STOP,
  EV_ESTOP,
  EV_ESTOP_RESET,
  EV_ESTOP_UNAVAILABLE,
  EV_OBSTACLE,
  EV_CLEAR,
  EV_SENSOR_FAULT,
  EV_SENSOR_OK,
  EV_LINE_LOST,
  EV_LINE_FOUND,
  EV_LINE_FAILED,
  EV_JUNCTION,
  EV_MARKER,
  EV_LINE_END,
  EV_JUNCTION_MISSED,
  EV_ROUTE_MISMATCH,
  EV_TURN_FAILED,
  EV_GRIP_UNVERIFIED,
  EV_GRIP_VERIFIED,
  EV_GRIP_EMPTY,
  EV_PICKUP_FAILED,
  EV_RELEASE_UNVERIFIED,
  EV_RELEASE_VERIFIED,
  EV_RELEASE_FAILED,
  EV_HANDLING_TIMEOUT,
  EV_LEG_TIMEOUT,
  EV_MISSION_TIMEOUT,
  EV_GRIPPER_LOCKED,
  EV_TLM_OVERFLOW,
  EV_ROUTE_INVALID,
  EV_SENSOR_UNCALIBRATED,
  EV_CALIBRATING,
  EV_CALIBRATED,
  EV_CALIBRATION_FAILED,
  EV_COUNT
};

static const char EVENT_NAMES[] ADR_PROGMEM =
    "NONE\0BOOT\0START\0START_REFUSED\0OPERATOR_STOP\0ESTOP\0ESTOP_RESET\0ESTOP_UNAVAILABLE\0"
    "OBSTACLE\0CLEAR\0SENSOR_FAULT\0SENSOR_OK\0LINE_LOST\0LINE_FOUND\0LINE_FAILED\0JUNCTION\0MARKER\0"
    "LINE_END\0JUNCTION_MISSED\0ROUTE_MISMATCH\0TURN_FAILED\0GRIP_UNVERIFIED\0GRIP_VERIFIED\0GRIP_EMPTY\0"
    "PICKUP_FAILED\0RELEASE_UNVERIFIED\0RELEASE_VERIFIED\0RELEASE_FAILED\0HANDLING_TIMEOUT\0LEG_TIMEOUT\0"
    "MISSION_TIMEOUT\0GRIPPER_LOCKED\0TLM_OVERFLOW\0ROUTE_INVALID\0SENSOR_UNCALIBRATED\0"
    "CALIBRATING\0CALIBRATED\0CALIBRATION_FAILED";

/** Small fixed-size queue of events produced during one control tick (no allocation). */
struct EventQueue {
  static const uint8_t CAPACITY = 8;
  uint8_t items[CAPACITY];
  uint8_t count;
  uint8_t dropped;
  EventQueue() : count(0), dropped(0) {}
  void push(uint8_t e) {
    if (e == EV_NONE) return;
    if (count < CAPACITY) items[count++] = e;
    else ++dropped;
  }
  bool contains(uint8_t e) const {
    for (uint8_t i = 0; i < count; ++i)
      if (items[i] == e) return true;
    return false;
  }
  void clear() {
    count = 0;
    dropped = 0;
  }
};

#endif
