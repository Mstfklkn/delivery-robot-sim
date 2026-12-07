// ADR-1 Arduino 1 firmware — two-LDR line follower.
//
// PID on the darkness difference (LineSensor::error): positive error = the line is under
// the left sensor → slow the left wheel, speed up the right one. Both sensors black (a bar,
// a pad) gives zero error → straight on. Both white is normal when the line runs between
// the sensors, so a line counts as LOST only when neither sensor even sees its edge
// (darkness < presenceLevel) for lineLossMs. Then the robot pivots toward the side the line
// was last seen on; if it does not find the line within searchTimeoutMs it FAILS and stops.
#ifndef ADR_LINE_FOLLOWER_H
#define ADR_LINE_FOLLOWER_H

#include "LineSensor.h"

enum FollowStatus { FOLLOW_IDLE = 0, FOLLOW_FOLLOWING, FOLLOW_SEARCHING, FOLLOW_FAILED };

class LineFollower {
 public:
  explicit LineFollower(const RobotConfig &cfg) : cfg_(cfg) { stop(); }

  void start() {
    status_ = FOLLOW_FOLLOWING;
    resetControl();
  }
  void stop() {
    status_ = FOLLOW_IDLE;
    resetControl();
  }

  /**
   * One control step. `lostNow` is set on the sample the line is declared lost, so the
   * navigator can treat an expected dead end as such instead of searching.
   */
  WheelCommand update(const LineSensor &s, uint16_t dtMs, EventQueue &events) {
    lostNow_ = false;
    if (status_ == FOLLOW_IDLE || status_ == FOLLOW_FAILED) return Fw::stop();
    float dt = (float)dtMs / 1000.0f;
    if (s.anyVisible()) {
      absentMs_ = 0;
      float e = s.error();
      if (Fw::absF(e) > 0.05f) lastSide_ = e > 0 ? 1 : -1;
      if (status_ == FOLLOW_SEARCHING) {
        status_ = FOLLOW_FOLLOWING;
        resetControl();
        events.push(EV_LINE_FOUND);
      }
      return pid(e, dt);
    }
    absentMs_ += dtMs;
    if (status_ == FOLLOW_FOLLOWING) {
      if (absentMs_ < cfg_.lineLossMs) return Fw::cmd(cfg_.basePwm, cfg_.basePwm);  // bridge short gaps
      status_ = FOLLOW_SEARCHING;
      searchMs_ = 0;
      lostNow_ = true;
      events.push(EV_LINE_LOST);
    }
    searchMs_ += dtMs;
    if (searchMs_ >= cfg_.searchTimeoutMs) {
      status_ = FOLLOW_FAILED;
      events.push(EV_LINE_FAILED);
      return Fw::stop();
    }
    int16_t p = cfg_.searchPwm;
    return lastSide_ >= 0 ? Fw::cmd((int16_t)-p, p) : Fw::cmd(p, (int16_t)-p);  // pivot toward the last side
  }

  FollowStatus status() const { return status_; }
  bool lostNow() const { return lostNow_; }
  float lastCorrection() const { return lastCorrection_; }

 private:
  WheelCommand pid(float e, float dt) {
    if (dt <= 0) dt = 0.001f;
    integral_ = Fw::clampF(integral_ + e * dt, -cfg_.integralLimit, cfg_.integralLimit);
    float derivative = havePrev_ ? (e - prevError_) / dt : 0.0f;
    prevError_ = e;
    havePrev_ = true;
    float corr = cfg_.kp * e + cfg_.ki * integral_ + cfg_.kd * derivative;
    corr = Fw::clampF(corr, (float)-cfg_.maxCorrectionPwm, (float)cfg_.maxCorrectionPwm);
    lastCorrection_ = corr;
    return Fw::cmd(Fw::roundI((float)cfg_.basePwm - corr), Fw::roundI((float)cfg_.basePwm + corr));
  }

  void resetControl() {
    integral_ = 0;
    prevError_ = 0;
    havePrev_ = false;
    absentMs_ = 0;
    searchMs_ = 0;
    lostNow_ = false;
    lastCorrection_ = 0;
  }

  const RobotConfig &cfg_;
  FollowStatus status_ = FOLLOW_IDLE;
  float integral_ = 0;
  float prevError_ = 0;
  bool havePrev_ = false;
  uint16_t absentMs_ = 0;
  uint16_t searchMs_ = 0;
  int8_t lastSide_ = 1;
  bool lostNow_ = false;
  float lastCorrection_ = 0;
};

#endif
