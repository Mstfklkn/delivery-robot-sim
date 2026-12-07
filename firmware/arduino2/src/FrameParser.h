// ADR-1 Arduino 2 firmware — line assembly and frame parsing for the Arduino 1 telemetry.
//
// Protocol (ASCII, one frame per line, '\n' terminated; a '\r' before it is tolerated):
//   S:<STATE>                      mission state name (Arduino 1 MISSION_STATE_NAMES)
//   E:<EVENT>                      event name (Arduino 1 EVENT_NAMES)
//   D:<left>,<right>,<distance>    raw LDRs 0..1023, distance in cm (-1 no echo, -2 fault)
//   H                              heartbeat
// A line is accepted only if it matches exactly. Anything else is counted and dropped: no
// partial update ever reaches the display. Lines are bounded (MAX_LINE); an over-long line
// is discarded up to its newline, so a missing '\n' cannot lock the receiver.
#ifndef ADR2_FRAME_PARSER_H
#define ADR2_FRAME_PARSER_H

#include "RxConfig.h"

enum RxFrameType { RXF_NONE = 0, RXF_STATE, RXF_EVENT, RXF_DATA, RXF_HEARTBEAT };

/** Why a line was rejected (RXP_OK when it was not). Order matches RX_ERROR_CODES. */
enum RxParseResult {
  RXP_OK = 0,
  RXP_MALFORMED,     // wrong syntax: missing ':', empty field, extra characters, …
  RXP_UNKNOWN_TYPE,  // syntactically a frame, but not S / E / D / H
  RXP_UNKNOWN_NAME,  // S: / E: with a name Arduino 1 never sends
  RXP_OUT_OF_RANGE,  // D: values outside the sensor ranges
  RXP_TOO_LONG,      // longer than MAX_LINE characters
  RXP_BAD_BYTE,      // a control / non-ASCII byte inside a line (noise, wrong baud rate)
  RXP_COUNT
};

/** 4-character codes for the diagnostics screen, same order as RxParseResult. */
static const char RX_ERROR_CODES[] ADR2_PROGMEM = "OK\0FORM\0TYPE\0NAME\0RNGE\0LONG\0BYTE";

struct RxFrame {
  uint8_t type;  // RxFrameType
  uint8_t index;  // state / event index (S: / E:)
  int16_t left;
  int16_t right;
  int16_t distanceCm;
};

/** Collects bytes into bounded lines. */
class LineAssembler {
 public:
  static const uint8_t MAX_LINE = 32;  // longest valid frame: 24 ("S:NAVIGATING_TO_DELIVERY")

  enum Status { NONE = 0, LINE_READY, LINE_REJECTED };

  LineAssembler() { reset(); }

  void reset() {
    len_ = 0;
    tooLong_ = false;
    badByte_ = false;
  }

  /**
   * Adds one byte. LINE_READY: line()/length() hold a complete line until the next call.
   * LINE_REJECTED: the line just ended was over-long or contained a bad byte (see rejection()).
   */
  Status feed(uint8_t b) {
    if (b == '\n') {
      Status s = NONE;
      if (tooLong_) {
        rejection_ = RXP_TOO_LONG;
        s = LINE_REJECTED;
      } else if (badByte_) {
        rejection_ = RXP_BAD_BYTE;
        s = LINE_REJECTED;
      } else if (len_ > 0) {
        s = LINE_READY;
      }
      ready_ = len_;
      buf_[len_] = 0;
      len_ = 0;
      tooLong_ = false;
      badByte_ = false;
      return s;
    }
    if (b == '\r') return NONE;
    if (b < 0x20 || b > 0x7E) badByte_ = true;
    if (len_ >= MAX_LINE) {
      tooLong_ = true;
      return NONE;
    }
    buf_[len_++] = (char)b;
    return NONE;
  }

  const char *line() const { return buf_; }
  uint8_t length() const { return ready_; }
  uint8_t rejection() const { return rejection_; }

 private:
  char buf_[MAX_LINE + 1];
  uint8_t len_ = 0;
  uint8_t ready_ = 0;
  uint8_t rejection_ = RXP_OK;
  bool tooLong_ = false;
  bool badByte_ = false;
};

struct FrameParser {
  /** Parses one complete line (without '\n'). Returns RXP_OK and fills `out`, or an error. */
  static uint8_t parse(const char *line, uint8_t len, const RxConfig &cfg, RxFrame &out) {
    out.type = RXF_NONE;
    out.index = 0;
    out.left = out.right = out.distanceCm = 0;
    if (len == 0) return RXP_MALFORMED;
    if (len == 1 && line[0] == 'H') {
      out.type = RXF_HEARTBEAT;
      return RXP_OK;
    }
    if (len < 2 || line[1] != ':') return isTypeChar(line[0]) ? RXP_MALFORMED : RXP_UNKNOWN_TYPE;
    const char *body = line + 2;
    uint8_t n = (uint8_t)(len - 2);
    switch (line[0]) {
      case 'S':
        return parseName(body, n, RX_STATE_NAMES, RXS_COUNT, RXF_STATE, out);
      case 'E':
        return parseName(body, n, RX_EVENT_NAMES, RXE_COUNT, RXF_EVENT, out);
      case 'D':
        return parseData(body, n, cfg, out);
      default:
        return isTypeChar(line[0]) ? RXP_MALFORMED : RXP_UNKNOWN_TYPE;
    }
  }

 private:
  static bool isTypeChar(char c) { return c == 'S' || c == 'E' || c == 'D' || c == 'H'; }
  static bool isNameChar(char c) { return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_'; }

  static uint8_t parseName(const char *s, uint8_t n, const char *table, uint8_t count, uint8_t type, RxFrame &out) {
    if (n == 0) return RXP_MALFORMED;
    for (uint8_t i = 0; i < n; ++i) {
      if (!isNameChar(s[i])) return RXP_MALFORMED;
    }
    int8_t index = Rx::findName(table, count, s, n);
    if (index < 0) return RXP_UNKNOWN_NAME;
    out.type = type;
    out.index = (uint8_t)index;
    return RXP_OK;
  }

  /** One signed decimal field ending at `end` (',' or end of line); advances `pos`. */
  static bool parseInt(const char *s, uint8_t n, uint8_t &pos, char end, int32_t &value) {
    bool neg = false;
    if (pos < n && s[pos] == '-') {
      neg = true;
      ++pos;
    }
    uint8_t digits = 0;
    int32_t v = 0;
    while (pos < n && s[pos] >= '0' && s[pos] <= '9') {
      if (++digits > 5) return false;
      v = v * 10 + (s[pos] - '0');
      ++pos;
    }
    if (digits == 0) return false;
    if (end == ',') {
      if (pos >= n || s[pos] != ',') return false;
      ++pos;
    } else if (pos != n) {
      return false;
    }
    value = neg ? -v : v;
    return true;
  }

  static uint8_t parseData(const char *s, uint8_t n, const RxConfig &cfg, RxFrame &out) {
    uint8_t pos = 0;
    int32_t l = 0, r = 0, d = 0;
    if (!parseInt(s, n, pos, ',', l) || !parseInt(s, n, pos, ',', r) || !parseInt(s, n, pos, 0, d)) return RXP_MALFORMED;
    if (l < 0 || l > cfg.ldrMax || r < 0 || r > cfg.ldrMax) return RXP_OUT_OF_RANGE;
    if (d < cfg.distanceMinCode || d > cfg.distanceMaxCm) return RXP_OUT_OF_RANGE;
    out.type = RXF_DATA;
    out.left = (int16_t)l;
    out.right = (int16_t)r;
    out.distanceCm = (int16_t)d;
    return RXP_OK;
  }
};

#endif
