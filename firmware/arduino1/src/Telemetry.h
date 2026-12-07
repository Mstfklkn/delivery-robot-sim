// ADR-1 Arduino 1 firmware — telemetry to Arduino 2 (one-way: A3 TX → Arduino 2 D2 RX).
//
// Protocol (ASCII, one frame per line, '\n' terminated) — unchanged from the project:
//   S:<STATE>            mission state, sent on every change (and at boot)
//   E:<EVENT>            events (OBSTACLE, CLEAR, SENSOR_FAULT, JUNCTION, MARKER, ESTOP, …)
//   D:<left>,<right>,<distance>  raw LDR readings (0–1023) and the obstacle distance in cm
//                        (-1 = no echo within range, -2 = no valid reading / sensor fault)
//   H                    heartbeat
// S: is also repeated every stateRefreshMs (periodic, lowest priority), so a receiver that
// starts late or loses the link learns the current state without waiting for a change. The
// repeat is the same S: frame, so receivers that only expect S: on a change are unaffected.
// Frames are queued in a ring buffer and written a few bytes per loop pass (pump):
// SoftwareSerial transmits with interrupts disabled (≈ 1 ms per byte at 9600 baud), so
// sending a whole frame at once would stall the control loop. State and event frames have
// priority: periodic D:/H frames are only queued while there is spare room. If an S:/E:
// frame ever had to be dropped, E:TLM_OVERFLOW is sent once room is available again.
#ifndef ADR_TELEMETRY_H
#define ADR_TELEMETRY_H

#include "Config.h"

/** Byte output (SoftwareSerial in the sketch, a buffer in tests). */
class ByteSink {
 public:
  virtual void writeByte(uint8_t b) = 0;

 protected:
  ~ByteSink() {}
};

class Telemetry {
 public:
  static const uint8_t SIZE = 128;
  static const uint8_t PERIODIC_RESERVE = 48;  // keep this free for state / event frames

  explicit Telemetry(const RobotConfig &cfg) : cfg_(cfg) { reset(0); }

  void reset(uint32_t nowMs) {
    head_ = tail_ = count_ = 0;
    droppedPriority_ = 0;
    droppedPeriodic_ = 0;
    lastDataMs_ = lastBeatMs_ = lastStateMs_ = lastCallMs_ = nowMs;
  }

  void sendState(uint8_t state) {
    char buf[28];
    buf[0] = 'S';
    buf[1] = ':';
    Names::copy(MISSION_STATE_NAMES, state, buf + 2, sizeof(buf) - 2);
    if (queue(buf, true)) lastStateMs_ = lastCallMs_;  // queued: the next repeat is a full period away
  }

  void sendEvent(uint8_t event) {
    char buf[28];
    buf[0] = 'E';
    buf[1] = ':';
    Names::copy(EVENT_NAMES, event, buf + 2, sizeof(buf) - 2);
    queue(buf, true);
  }

  /** Periodic frames: D: every dataIntervalMs, H every heartbeatMs. */
  void schedule(uint32_t nowMs, int16_t left, int16_t right, int16_t distanceCm) {
    if (Fw::elapsed(nowMs, lastDataMs_, cfg_.dataIntervalMs)) {
      lastDataMs_ = nowMs;
      char buf[24];
      uint8_t n = 0;
      buf[n++] = 'D';
      buf[n++] = ':';
      n = appendInt(buf, n, left);
      buf[n++] = ',';
      n = appendInt(buf, n, right);
      buf[n++] = ',';
      n = appendInt(buf, n, distanceCm);
      buf[n] = 0;
      queue(buf, false);
    }
    if (Fw::elapsed(nowMs, lastBeatMs_, cfg_.heartbeatMs)) {
      lastBeatMs_ = nowMs;
      queue("H", false);
    }
  }

  /** Periodic S:<state> repeat (see the header). Call every control tick with the current state. */
  void refreshState(uint32_t nowMs, uint8_t state) {
    lastCallMs_ = nowMs;
    if (cfg_.stateRefreshMs == 0 || !Fw::elapsed(nowMs, lastStateMs_, cfg_.stateRefreshMs)) return;
    char buf[28];
    buf[0] = 'S';
    buf[1] = ':';
    Names::copy(MISSION_STATE_NAMES, state, buf + 2, sizeof(buf) - 2);
    if (queue(buf, false)) lastStateMs_ = nowMs;  // not queued: retried on the next tick
  }

  /** Writes at most maxBytes queued bytes. */
  void pump(ByteSink &sink, uint8_t maxBytes) {
    if (droppedPriority_ > 0 && freeBytes() >= 18) {
      droppedPriority_ = 0;
      sendEvent(EV_TLM_OVERFLOW);
    }
    while (maxBytes-- > 0 && count_ > 0) {
      sink.writeByte(buf_[tail_]);
      tail_ = (uint8_t)((tail_ + 1) % SIZE);
      --count_;
    }
  }

  uint8_t pending() const { return count_; }
  uint8_t freeBytes() const { return (uint8_t)(SIZE - count_); }
  uint16_t droppedPeriodic() const { return droppedPeriodic_; }

  /** Appends a decimal integer; returns the new length. */
  static uint8_t appendInt(char *buf, uint8_t n, int32_t v) {
    if (v < 0) {
      buf[n++] = '-';
      v = -v;
    }
    char digits[11];
    uint8_t d = 0;
    do {
      digits[d++] = (char)('0' + v % 10);
      v /= 10;
    } while (v > 0 && d < sizeof(digits));
    while (d > 0) buf[n++] = digits[--d];
    return n;
  }

 private:
  /** Queues one frame; returns false (and counts the drop) if it does not fit. */
  bool queue(const char *text, bool priority) {
    uint8_t len = (uint8_t)strlen(text);
    uint8_t needed = (uint8_t)(len + 1);
    uint8_t room = freeBytes();
    if (needed > room || (!priority && room < needed + PERIODIC_RESERVE)) {
      if (priority) ++droppedPriority_;
      else ++droppedPeriodic_;
      return false;
    }
    for (uint8_t i = 0; i < len; ++i) push((uint8_t)text[i]);
    push('\n');
    return true;
  }

  void push(uint8_t b) {
    buf_[head_] = b;
    head_ = (uint8_t)((head_ + 1) % SIZE);
    ++count_;
  }

  const RobotConfig &cfg_;
  uint8_t buf_[SIZE];
  uint8_t head_ = 0;
  uint8_t tail_ = 0;
  uint8_t count_ = 0;
  uint16_t droppedPriority_ = 0;
  uint16_t droppedPeriodic_ = 0;
  uint32_t lastDataMs_ = 0;
  uint32_t lastBeatMs_ = 0;
  uint32_t lastStateMs_ = 0;
  uint32_t lastCallMs_ = 0;  // latest time seen by refreshState (sendState has no clock)
};

#endif
