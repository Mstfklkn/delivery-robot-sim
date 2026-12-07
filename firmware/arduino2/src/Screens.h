// ADR-1 Arduino 2 firmware — the five 16x2 LCD screens, rendered from the TelemetryModel.
//
// Rendering is a pure function of (model, screen, time) into a 2x16 character frame, so every
// layout is unit-tested on the host. LcdShadow then writes only the characters that changed.
//
// Every screen names itself in its first characters (state / L R / MSN / EVENT / LNK):
//   1 MAIN         TO DELIVERY          state (or "STATE ?" until an S: on this link session)
//                  LINK OK              link status: LINK OK / NO LINK <age> / WAIT LINK
//   2 SENSORS      L  512  R  498       raw LDRs, only while D: data is live
//                  DIST  34cm           distance / NO ECHO / FAULT; NO LINK / NO DATA / STALE
//   3 MISSION      MSN CARRYING         phase
//                  *P  [C]  D   OK      progress; [x] current, *x done, !x! where it stopped
//   4 EVENTS       !EVENT        12s    age of the last event ('!' for safety events)
//                  OBSTACLE
//   5 DIAG         LNK OK   RX0.2s      link + time since the last valid frame
//                  ER  3 OV  0 LONG     rejected lines, buffer overflows, last error code
#ifndef ADR2_SCREENS_H
#define ADR2_SCREENS_H

#include "TelemetryModel.h"

enum RxScreen { SCR_MAIN = 0, SCR_SENSORS, SCR_MISSION, SCR_EVENTS, SCR_DIAG, SCR_COUNT };

struct LcdFrame {
  static const uint8_t COLS = 16;
  static const uint8_t ROWS = 2;
  char text[ROWS][COLS];

  void clear() {
    for (uint8_t r = 0; r < ROWS; ++r)
      for (uint8_t c = 0; c < COLS; ++c) text[r][c] = ' ';
  }
  /** Writes s at (row, col), clipped to the line. */
  void put(uint8_t row, uint8_t col, const char *s) {
    if (row >= ROWS) return;
    for (uint8_t c = col; c < COLS && *s; ++c) text[row][c] = *s++;
  }
  void putInt(uint8_t row, uint8_t col, uint8_t width, int32_t v) {
    if (row >= ROWS || col + width > COLS) return;
    Rx::putInt(&text[row][col], width, v);
  }
  /** The row as a NUL-terminated string (tests and the debug print). */
  void row(uint8_t r, char *out) const {
    for (uint8_t c = 0; c < COLS; ++c) out[c] = text[r][c];
    out[COLS] = 0;
  }
};

struct ScreenRenderer {
  static void render(const TelemetryModel &m, uint8_t screen, uint32_t nowMs, LcdFrame &f) {
    f.clear();
    switch (screen) {
      case SCR_SENSORS:
        sensors(m, nowMs, f);
        break;
      case SCR_MISSION:
        mission(m, nowMs, f);
        break;
      case SCR_EVENTS:
        events(m, nowMs, f);
        break;
      case SCR_DIAG:
        diag(m, nowMs, f);
        break;
      default:
        mainScreen(m, nowMs, f);
        break;
    }
  }

  /** "0.3s" below 10 s, "12s" below 1000 s, ">999s" beyond. Writes ≤ 5 chars + NUL. */
  static void formatAge(uint32_t ms, char *out) {
    if (ms < 10000UL) {
      out[0] = (char)('0' + ms / 1000UL);
      out[1] = '.';
      out[2] = (char)('0' + (ms / 100UL) % 10UL);
      out[3] = 's';
      out[4] = 0;
    } else if (ms < 1000000UL) {
      uint32_t s = ms / 1000UL;
      uint8_t n = 0;
      if (s >= 100) out[n++] = (char)('0' + s / 100);
      out[n++] = (char)('0' + (s / 10) % 10);
      out[n++] = (char)('0' + s % 10);
      out[n++] = 's';
      out[n] = 0;
    } else {
      memcpy(out, ">999s", 6);
    }
  }

  static bool isSafetyEvent(uint8_t e) {
    switch (e) {
      case RXE_ESTOP:
      case RXE_ESTOP_UNAVAILABLE:
      case RXE_OBSTACLE:
      case RXE_SENSOR_FAULT:
      case RXE_LINE_FAILED:
      case RXE_JUNCTION_MISSED:
      case RXE_ROUTE_MISMATCH:
      case RXE_TURN_FAILED:
      case RXE_PICKUP_FAILED:
      case RXE_RELEASE_FAILED:
      case RXE_HANDLING_TIMEOUT:
      case RXE_LEG_TIMEOUT:
      case RXE_MISSION_TIMEOUT:
      case RXE_TLM_OVERFLOW:
      case RXE_ROUTE_INVALID:
      case RXE_SENSOR_UNCALIBRATED:
      case RXE_CALIBRATION_FAILED:
        return true;
      default:
        return false;
    }
  }

 private:
  /** "LINK OK" / "NO LINK 12s" / "WAIT LINK" into row 1. */
  static void linkLine(const TelemetryModel &m, uint32_t nowMs, LcdFrame &f) {
    if (m.link() == RXL_OK) {
      f.put(1, 0, "LINK OK");
    } else if (m.link() == RXL_LOST) {
      char age[6];
      formatAge(m.rxAgeMs(nowMs), age);
      f.put(1, 0, "NO LINK");
      f.put(1, 8, age);
    } else {
      f.put(1, 0, "WAIT LINK");
    }
  }

  static void mainScreen(const TelemetryModel &m, uint32_t nowMs, LcdFrame &f) {
    char label[17];
    if (m.stateKnown()) {
      Rx::copyName(RX_STATE_LABELS, m.state(), label, sizeof(label));
      f.put(0, 0, label);
    } else {
      f.put(0, 0, "STATE ?");
    }
    linkLine(m, nowMs, f);
  }

  static void sensors(const TelemetryModel &m, uint32_t nowMs, LcdFrame &f) {
    if (!m.dataLive(nowMs)) {
      f.put(0, 0, "L ----  R ----");
      if (m.link() != RXL_OK) linkLine(m, nowMs, f);
      else f.put(1, 0, m.haveData() ? "DATA STALE" : "NO DATA YET");
      return;
    }
    f.put(0, 0, "L");
    f.putInt(0, 2, 4, m.left());
    f.put(0, 8, "R");
    f.putInt(0, 10, 4, m.right());
    f.put(1, 0, "DIST");
    int16_t d = m.distanceCm();
    if (d == -1) {
      f.put(1, 5, "NO ECHO");
    } else if (d < 0) {
      f.put(1, 5, "FAULT");
    } else {
      f.putInt(1, 5, 3, d);
      f.put(1, 8, "cm");
    }
  }

  static void mission(const TelemetryModel &m, uint32_t nowMs, LcdFrame &f) {
    static const char *const STEPS[] = {"P", "C", "D", "OK"};
    if (!m.stateKnown()) {
      f.put(0, 0, "MSN ?");
      if (m.link() == RXL_OK) f.put(1, 0, "WAIT STATE");
      else linkLine(m, nowMs, f);
      return;
    }
    uint8_t phase = TelemetryModel::phaseOf(m.state());
    static const char *const NAMES[] = {"IDLE", "PICKUP", "CARRYING", "DELIVERY", "TO END", "COMPLETED", "FAILED", "ABORTED"};
    f.put(0, 0, "MSN");
    f.put(0, 4, NAMES[phase]);
    if (phase == RXM_IDLE) {
      f.put(1, 0, "NO MISSION");
      return;
    }
    // Step k (0..3) = phases PICKUP, CARRYING, DELIVERY, then RETURNING/COMPLETED as "OK"
    bool stopped = phase == RXM_FAILED || phase == RXM_ABORTED;
    uint8_t at = stopped ? m.reachedPhase() : phase;
    int8_t current = at == RXM_IDLE ? -1 : (int8_t)(at >= RXM_RETURNING ? 3 : at - RXM_PICKUP);
    bool allDone = phase == RXM_COMPLETED;
    for (uint8_t k = 0; k < 4; ++k) {
      char token[5] = {' ', ' ', ' ', ' ', 0};
      uint8_t len = (uint8_t)strlen(STEPS[k]);
      if (allDone || (int8_t)k < current) {
        token[0] = '*';
        memcpy(token + 1, STEPS[k], len);
      } else if ((int8_t)k == current) {
        token[0] = stopped ? '!' : '[';
        memcpy(token + 1, STEPS[k], len);
        token[1 + len] = stopped ? '!' : ']';
      } else {
        memcpy(token + 1, STEPS[k], len);
      }
      f.put(1, (uint8_t)(k * 4), token);
    }
  }

  static void events(const TelemetryModel &m, uint32_t nowMs, LcdFrame &f) {
    if (!m.haveEvent()) {
      f.put(0, 0, "EVENT");
      f.put(1, 0, "NONE YET");
      return;
    }
    char age[6];
    formatAge(m.eventAgeMs(nowMs), age);
    f.put(0, 0, isSafetyEvent(m.event()) ? "!EVENT" : "EVENT");
    f.put(0, (uint8_t)(16 - strlen(age)), age);
    char label[17];
    Rx::copyName(RX_EVENT_LABELS, m.event(), label, sizeof(label));
    f.put(1, 0, label);
    // The age keeps counting while the link is down; say so, the event may be outdated
    if (m.link() != RXL_OK) f.put(0, 7, "OLD");
  }

  static void diag(const TelemetryModel &m, uint32_t nowMs, LcdFrame &f) {
    static const char *const LINK[] = {"WAIT", "OK", "LOST"};
    f.put(0, 0, "LNK");
    f.put(0, 4, LINK[m.link()]);
    if (m.link() != RXL_WAITING) {
      char age[6];
      formatAge(m.rxAgeMs(nowMs), age);
      f.put(0, 9, "RX");
      f.put(0, 11, age);
    }
    f.put(1, 0, "ER");
    f.putInt(1, 2, 3, clamp999(m.errors()));
    f.put(1, 6, "OV");
    f.putInt(1, 8, 3, clamp999(m.overflows()));
    char code[6];
    Rx::copyName(RX_ERROR_CODES, m.lastError(), code, sizeof(code));
    if (m.lastError() != RXP_OK) f.put(1, 12, code);
  }

  static int32_t clamp999(uint16_t v) { return v > 999 ? 999 : v; }
};

/** LCD output (LiquidCrystal in the sketch, a recorder in tests). */
class LcdSink {
 public:
  virtual void setCursor(uint8_t col, uint8_t row) = 0;
  virtual void writeChar(char c) = 0;

 protected:
  ~LcdSink() {}
};

/**
 * What the LCD shows now. apply() writes only the runs of characters that differ from the
 * previous frame — no clear(), so nothing flickers and an unchanged screen costs nothing.
 */
class LcdShadow {
 public:
  LcdShadow() { invalidate(); }

  /** Forget the LCD contents (after begin()): the next apply() writes every character. */
  void invalidate() {
    for (uint8_t r = 0; r < LcdFrame::ROWS; ++r)
      for (uint8_t c = 0; c < LcdFrame::COLS; ++c) shown_.text[r][c] = 0;
  }

  /** @return number of characters written */
  uint8_t apply(const LcdFrame &next, LcdSink &lcd) {
    uint8_t written = 0;
    for (uint8_t r = 0; r < LcdFrame::ROWS; ++r) {
      bool cursorValid = false;
      for (uint8_t c = 0; c < LcdFrame::COLS; ++c) {
        if (shown_.text[r][c] == next.text[r][c]) {
          cursorValid = false;
          continue;
        }
        if (!cursorValid) lcd.setCursor(c, r);  // the LCD auto-increments within a run
        lcd.writeChar(next.text[r][c]);
        shown_.text[r][c] = next.text[r][c];
        cursorValid = true;
        ++written;
      }
    }
    return written;
  }

  const LcdFrame &shown() const { return shown_; }

 private:
  LcdFrame shown_;
};

#endif
