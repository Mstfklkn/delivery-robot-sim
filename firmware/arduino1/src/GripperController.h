// ADR-1 Arduino 1 firmware — SG90 gripper (Servo on D8).
//
// The servo is moved gradually: the commanded angle steps toward the target at
// servoDegPerSec, so the jaws open and close smoothly. An RC servo gives NO position
// feedback, so three different things are tracked separately and never confused:
//   commandReached()  the firmware has finished stepping the command to the target
//   servoSettled()    … and servoSettleMs has passed (time for the real servo to get there)
//   grip verification only with a package-present sensor (gripSensorInstalled); without it
//                     the grip is UNVERIFIED and reported as such.
//
// Protection: while a package is carried, open() is refused unless the release has been
// authorised by the delivery procedure. freeze() (E-stop) stops a movement where it is; a
// closed gripper simply keeps its position (the servo holds), so stopping never drops a load.
#ifndef ADR_GRIPPER_CONTROLLER_H
#define ADR_GRIPPER_CONTROLLER_H

#include "Config.h"

enum GripVerification { GRIP_NOT_CHECKED = 0, GRIP_UNVERIFIED, GRIP_VERIFIED_PRESENT, GRIP_VERIFIED_ABSENT };

class GripperController {
 public:
  explicit GripperController(const RobotConfig &cfg)
      : cfg_(cfg), angle_(cfg.gripperBootDeg), target_(cfg.gripperBootDeg), settleMs_(0), carrying_(false),
        releaseAuthorized_(false), frozen_(false) {}

  /** @return false if refused (a carried package may only be released by the delivery). */
  bool open() {
    if (carrying_ && !releaseAuthorized_) return false;
    return command(cfg_.gripperOpenDeg);
  }
  bool close() { return command(cfg_.gripperClosedDeg); }

  void authorizeRelease(bool allowed) { releaseAuthorized_ = allowed; }
  void setCarrying(bool carrying) {
    carrying_ = carrying;
    if (!carrying) releaseAuthorized_ = false;
  }

  /** E-stop: stop any movement where it is (a held package stays clamped). */
  void freeze() {
    frozen_ = true;
    target_ = angle_;
  }
  void unfreeze() { frozen_ = false; }

  void update(uint16_t dtMs) {
    if (frozen_) return;
    if (angle_ == target_) {
      if (settleMs_ > 0) settleMs_ = dtMs >= settleMs_ ? 0 : (uint16_t)(settleMs_ - dtMs);
      return;
    }
    float step = (float)cfg_.servoDegPerSec * dtMs / 1000.0f;
    float diff = target_ - angle_;
    angle_ = Fw::absF(diff) <= step ? target_ : angle_ + (diff > 0 ? step : -step);
    if (angle_ == target_) settleMs_ = cfg_.servoSettleMs;
  }

  bool commandReached() const { return angle_ == target_; }
  bool servoSettled() const { return angle_ == target_ && settleMs_ == 0; }
  bool isOpenCommanded() const { return target_ == (float)cfg_.gripperOpenDeg; }
  bool isClosedCommanded() const { return target_ == (float)cfg_.gripperClosedDeg; }
  bool carrying() const { return carrying_; }
  bool frozen() const { return frozen_; }
  uint8_t servoDeg() const { return (uint8_t)Fw::roundI(angle_); }

  /** Grip check from the optional sensor (true = package present). */
  uint8_t verify(bool sensorSaysPresent) const {
    if (!cfg_.gripSensorInstalled) return GRIP_UNVERIFIED;
    return sensorSaysPresent ? GRIP_VERIFIED_PRESENT : GRIP_VERIFIED_ABSENT;
  }

 private:
  bool command(uint8_t deg) {
    if (frozen_) return false;
    if (target_ != (float)deg) {
      target_ = deg;
      settleMs_ = 0;
    }
    return true;
  }

  const RobotConfig &cfg_;
  float angle_;
  float target_;
  uint16_t settleMs_;
  bool carrying_;
  bool releaseAuthorized_;
  bool frozen_;
};

#endif
