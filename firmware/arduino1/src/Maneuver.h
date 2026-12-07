// ADR-1 Arduino 1 firmware — timed and sensor-terminated maneuvers.
//
// The TT motors have no encoders, so distances are TIMES at a known duty (calibrate!):
//   DRIVE  straight (or any wheel pair) for a fixed time: junction approach, pickup creep,
//          delivery back-off
//   PIVOT  turn on the spot LEFT / RIGHT / U-turn. Ends on the SENSORS, not on time: after
//          a minimum time (≈ the smallest plausible angle) the leading sensor must cross the
//          new line (black) and the line must then be in view without that sensor still
//          black. No line by the maximum time = the turn FAILED (never an endless spin).
// Elapsed time only advances while the caller is allowed to move (a safety hold pauses it).
#ifndef ADR_MANEUVER_H
#define ADR_MANEUVER_H

#include "LineSensor.h"

enum ManeuverType { MAN_NONE = 0, MAN_DRIVE, MAN_PIVOT };
enum ManeuverResult { MAN_RUNNING = 0, MAN_DONE, MAN_FAILED };

class Maneuver {
 public:
  Maneuver() { cancel(); }

  void drive(int16_t left, int16_t right, uint16_t durationMs) {
    cancel();
    type_ = MAN_DRIVE;
    cmd_ = Fw::cmd(left, right);
    maxMs_ = durationMs;
  }

  /** @param dir +1 = left (counter-clockwise), −1 = right */
  void pivot(int8_t dir, int16_t pwm, uint16_t minMs, uint16_t maxMs) {
    cancel();
    type_ = MAN_PIVOT;
    dir_ = dir;
    cmd_ = dir > 0 ? Fw::cmd((int16_t)-pwm, pwm) : Fw::cmd(pwm, (int16_t)-pwm);
    minMs_ = minMs;
    maxMs_ = maxMs;
  }

  void cancel() {
    type_ = MAN_NONE;
    cmd_ = Fw::stop();
    elapsedMs_ = 0;
    minMs_ = maxMs_ = 0;
    dir_ = 1;
    sawLine_ = false;
  }

  bool active() const { return type_ != MAN_NONE; }
  uint8_t type() const { return type_; }

  uint8_t update(const LineSensor &s, uint16_t dtMs, WheelCommand &out) {
    out = Fw::stop();
    if (type_ == MAN_NONE) return MAN_DONE;
    elapsedMs_ = (uint16_t)Fw::clampI((int32_t)elapsedMs_ + dtMs, 0, 0xFFFF);
    if (type_ == MAN_DRIVE) {
      if (elapsedMs_ >= maxMs_) return finish(MAN_DONE);
      out = cmd_;
      return MAN_RUNNING;
    }
    if (elapsedMs_ >= maxMs_) return finish(MAN_FAILED);
    if (elapsedMs_ >= minMs_) {
      uint8_t leading = dir_ > 0 ? LineSensor::LEFT : LineSensor::RIGHT;
      if (s.black(leading)) sawLine_ = true;
      else if (sawLine_ && s.anyVisible()) return finish(MAN_DONE);
    }
    out = cmd_;
    return MAN_RUNNING;
  }

 private:
  uint8_t finish(uint8_t result) {
    cancel();
    return result;
  }

  uint8_t type_ = MAN_NONE;
  WheelCommand cmd_;
  uint16_t elapsedMs_ = 0;
  uint16_t minMs_ = 0;
  uint16_t maxMs_ = 0;
  int8_t dir_ = 1;
  bool sawLine_ = false;
};

#endif
