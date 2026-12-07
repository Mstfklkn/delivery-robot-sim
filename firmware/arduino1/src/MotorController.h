// ADR-1 Arduino 1 firmware — L293D differential drive.
//
// The ONLY producer of motor pin states. It is fed exclusively by the SafetyArbiter
// (RobotController), so no module can drive the motors around the safety layers.
//
// Channel 1 (EN1 D3, IN1 D4, IN2 D5) = left motor; channel 2 (EN2 D11, IN3 D6, IN4 D7) = right.
// Forward: IN1/IN3 HIGH, IN2/IN4 LOW. Reverse: the opposite. Stopped: both LOW, EN 0 (coast).
//
// Speed changes are rate-limited (accel / decel). A direction change ramps to zero, holds
// reverseDwellMs, then ramps up the other way — the H-bridge never switches directions at
// speed. stopNow() zeroes the output immediately (safety stops, E-stop); the motor then
// coasts, so a command in the OTHER direction after it also waits reverseDwellMs at zero
// (the channel remembers the last direction it drove). Same-direction restarts are not delayed.
#ifndef ADR_MOTOR_CONTROLLER_H
#define ADR_MOTOR_CONTROLLER_H

#include "Config.h"

struct DriverOutput {
  bool in1, in2, in3, in4;
  uint8_t en1, en2;  // PWM duty 0–255
};

class MotorChannel {
 public:
  MotorChannel() : current_(0), target_(0), zeroMs_(0xFFFF), lastDir_(0) {}

  void setTarget(int16_t pwm) { target_ = pwm; }
  void stopNow() {
    if (current_ != 0) zeroMs_ = 0;  // just stopped: the motor is still turning
    current_ = 0;
    target_ = 0;
  }

  void update(uint16_t dtMs, const RobotConfig &cfg) {
    float cur = current_;
    // Direction change: brake to zero first, then wait, then accelerate the other way
    bool reversing = current_ != 0 && target_ != 0 && ((current_ > 0) != (target_ > 0));
    int16_t goal = reversing ? 0 : target_;
    if (current_ == 0) {
      int8_t dir = goal > 0 ? 1 : (goal < 0 ? -1 : 0);
      bool mustWait = dir != 0 && lastDir_ != 0 && dir != lastDir_ && zeroMs_ < cfg.reverseDwellMs;
      zeroMs_ = (uint16_t)Fw::clampI((int32_t)zeroMs_ + dtMs, 0, 0xFFFF);
      if (mustWait) return;
    }
    bool speedingUp = Fw::absI(goal) > Fw::absI(current_);
    float rate = (float)(speedingUp ? cfg.accelPwmPerSec : cfg.decelPwmPerSec) * dtMs / 1000.0f;
    float diff = (float)goal - cur;
    cur = Fw::absF(diff) <= rate ? (float)goal : cur + (diff > 0 ? rate : -rate);
    int16_t next = Fw::roundI(cur);
    if (next != 0) lastDir_ = next > 0 ? 1 : -1;
    else if (current_ != 0) zeroMs_ = 0;
    current_ = next;
  }

  int16_t current() const { return current_; }
  int16_t target() const { return target_; }

 private:
  int16_t current_;
  int16_t target_;
  uint16_t zeroMs_;  // time at zero output since the last movement
  int8_t lastDir_;   // direction of the last movement (+1 / −1, 0 = never moved)
};

class MotorController {
 public:
  explicit MotorController(const RobotConfig &cfg) : cfg_(cfg) {}

  /** Requested signed duty per wheel; clamped, trimmed, dead-banded. */
  void setTarget(const WheelCommand &cmd) {
    left_.setTarget(shape(cmd.left, cfg_.trimLeftPct));
    right_.setTarget(shape(cmd.right, cfg_.trimRightPct));
  }

  /** Immediate zero output (safety). */
  void stopNow() {
    left_.stopNow();
    right_.stopNow();
  }

  void update(uint16_t dtMs) {
    left_.update(dtMs, cfg_);
    right_.update(dtMs, cfg_);
  }

  int16_t leftPwm() const { return left_.current(); }
  int16_t rightPwm() const { return right_.current(); }
  bool moving() const { return left_.current() != 0 || right_.current() != 0; }

  DriverOutput output() const {
    DriverOutput o;
    int16_t l = cfg_.invertLeft ? (int16_t)-left_.current() : left_.current();
    int16_t r = cfg_.invertRight ? (int16_t)-right_.current() : right_.current();
    o.in1 = l > 0;
    o.in2 = l < 0;
    o.en1 = (uint8_t)Fw::absI(l);
    o.in3 = r > 0;
    o.in4 = r < 0;
    o.en2 = (uint8_t)Fw::absI(r);
    return o;
  }

  /** Safe pin state used at power-up and by the HAL before the controller runs. */
  static DriverOutput idle() {
    DriverOutput o;
    o.in1 = o.in2 = o.in3 = o.in4 = false;
    o.en1 = o.en2 = 0;
    return o;
  }

 private:
  int16_t shape(int16_t pwm, uint8_t trimPct) const {
    int32_t v = Fw::clampI(pwm, -cfg_.maxPwm, cfg_.maxPwm);
    v = v * trimPct / 100;
    v = Fw::clampI(v, -cfg_.maxPwm, cfg_.maxPwm);
    if (Fw::absI(v) < cfg_.deadbandPwm) v = 0;
    return (int16_t)v;
  }

  const RobotConfig &cfg_;
  MotorChannel left_;
  MotorChannel right_;
};

#endif
