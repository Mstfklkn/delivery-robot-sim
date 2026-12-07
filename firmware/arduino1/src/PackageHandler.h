// ADR-1 Arduino 1 firmware — pickup and delivery sequences.
//
// Pickup (robot stopped on the PICKUP pad):
//   OPENING   open the jaws gradually, wait until the servo has settled
//   APPROACH  creep forward pickupApproachMs so the package comes between the jaws
//   CLOSING   close gradually, wait until settled
//   VERIFY    with a grip sensor: package present → secured (GRIP_VERIFIED); absent →
//             GRIP_EMPTY, open, back off, retry (pickupRetries), then PICKUP_FAILED.
//             Without a sensor: GRIP_UNVERIFIED — reported as such; the pickup only counts
//             as "secured" in the sense "jaws closed as commanded". With
//             requireGripVerification the pickup FAILS instead.
// Delivery (robot stopped on the DELIVERY pad, package on board):
//   RELEASING the delivery authorises the release, the jaws open gradually and settle
//             (sensor installed: must read "empty", else RELEASE_FAILED; else RELEASE_UNVERIFIED)
//   BACKOFF   reverse deliveryBackoffMs so the jaws clear the package
//   STOWING   close the empty jaws for travel → DONE
// Every phase must finish within handlingTimeoutMs (HANDLING_TIMEOUT → FAILED).
// abort() stops where it is and never opens the jaws.
#ifndef ADR_PACKAGE_HANDLER_H
#define ADR_PACKAGE_HANDLER_H

#include "GripperController.h"
#include "Maneuver.h"

enum PackagePhase {
  PK_IDLE = 0, PK_OPENING, PK_APPROACH, PK_CLOSING, PK_VERIFY, PK_RETREAT_OPEN, PK_RETREAT,
  PK_RELEASING, PK_BACKOFF, PK_STOWING, PK_DONE, PK_FAILED
};
enum PackageOutcome { PKG_RUNNING = 0, PKG_DONE, PKG_FAILED };

class PackageHandler {
 public:
  PackageHandler(const RobotConfig &cfg, GripperController &gripper) : cfg_(cfg), gripper_(gripper) { reset(); }

  void reset() {
    phase_ = PK_IDLE;
    phaseMs_ = 0;
    attempt_ = 0;
    verification_ = GRIP_NOT_CHECKED;
    failReason_ = EV_NONE;
    maneuver_.cancel();
  }

  /** @return false (FAILED, nothing moves) if the jaws may not open — e.g. already carrying */
  bool startPickup(EventQueue &events) {
    reset();
    attempt_ = 1;
    enter(PK_OPENING);
    if (gripper_.open()) return true;
    fail(EV_GRIPPER_LOCKED, events);
    return false;
  }

  /** @return false (FAILED, jaws stay closed) if there is no package on board */
  bool startDelivery(EventQueue &events) {
    reset();
    enter(PK_RELEASING);
    if (!gripper_.carrying()) {
      fail(EV_RELEASE_FAILED, events);
      return false;
    }
    gripper_.authorizeRelease(true);
    if (gripper_.open()) return true;
    fail(EV_GRIPPER_LOCKED, events);
    return false;
  }

  /** Stops a running sequence where it is; the jaws are never opened by an abort. */
  void abort() {
    maneuver_.cancel();
    gripper_.authorizeRelease(false);
    phase_ = PK_IDLE;
  }

  uint8_t update(const LineSensor &s, uint16_t dtMs, bool gripSensorPresent, WheelCommand &out, EventQueue &events) {
    out = Fw::stop();
    if (phase_ == PK_IDLE || phase_ == PK_DONE || phase_ == PK_FAILED) return phase_ == PK_DONE ? PKG_DONE : PKG_RUNNING;
    phaseMs_ = (uint16_t)Fw::clampI((int32_t)phaseMs_ + dtMs, 0, 0xFFFF);
    if (phaseMs_ > cfg_.handlingTimeoutMs) return fail(EV_HANDLING_TIMEOUT, events);
    switch (phase_) {
      case PK_OPENING:
        if (gripper_.isOpenCommanded() && gripper_.servoSettled()) {
          maneuver_.drive(cfg_.pickupPwm, cfg_.pickupPwm, cfg_.pickupApproachMs);
          enter(PK_APPROACH);
        }
        return PKG_RUNNING;
      case PK_APPROACH:
        if (maneuver_.update(s, dtMs, out) == MAN_DONE) {
          if (!gripper_.close()) return fail(EV_GRIPPER_LOCKED, events);
          enter(PK_CLOSING);
        }
        return PKG_RUNNING;
      case PK_CLOSING:
        if (gripper_.isClosedCommanded() && gripper_.servoSettled()) enter(PK_VERIFY);
        return PKG_RUNNING;
      case PK_VERIFY: return verifyPickup(gripSensorPresent, events);
      case PK_RETREAT_OPEN:
        if (gripper_.isOpenCommanded() && gripper_.servoSettled()) {
          maneuver_.drive((int16_t)-cfg_.pickupPwm, (int16_t)-cfg_.pickupPwm, cfg_.pickupApproachMs);
          enter(PK_RETREAT);
        }
        return PKG_RUNNING;
      case PK_RETREAT:
        if (maneuver_.update(s, dtMs, out) == MAN_DONE) {
          ++attempt_;
          maneuver_.drive(cfg_.pickupPwm, cfg_.pickupPwm, cfg_.pickupApproachMs);
          enter(PK_APPROACH);
        }
        return PKG_RUNNING;
      case PK_RELEASING: return release(gripSensorPresent, events);
      case PK_BACKOFF:
        if (maneuver_.update(s, dtMs, out) == MAN_DONE) {
          if (!gripper_.close()) return fail(EV_GRIPPER_LOCKED, events);
          enter(PK_STOWING);
        }
        return PKG_RUNNING;
      case PK_STOWING:
        if (gripper_.isClosedCommanded() && gripper_.servoSettled()) {
          enter(PK_DONE);
          return PKG_DONE;
        }
        return PKG_RUNNING;
      default: return PKG_RUNNING;
    }
  }

  uint8_t phase() const { return phase_; }
  uint8_t attempt() const { return attempt_; }
  uint8_t verification() const { return verification_; }
  uint8_t failReason() const { return failReason_; }

 private:
  uint8_t verifyPickup(bool sensorPresent, EventQueue &events) {
    verification_ = gripper_.verify(sensorPresent);
    if (verification_ == GRIP_VERIFIED_PRESENT) {
      events.push(EV_GRIP_VERIFIED);
      return secured();
    }
    if (verification_ == GRIP_UNVERIFIED) {
      events.push(EV_GRIP_UNVERIFIED);
      if (cfg_.requireGripVerification) return fail(EV_PICKUP_FAILED, events);
      return secured();
    }
    events.push(EV_GRIP_EMPTY);
    if (attempt_ > cfg_.pickupRetries) return fail(EV_PICKUP_FAILED, events);
    if (!gripper_.open()) return fail(EV_GRIPPER_LOCKED, events);
    enter(PK_RETREAT_OPEN);
    return PKG_RUNNING;
  }

  uint8_t secured() {
    gripper_.setCarrying(true);
    enter(PK_DONE);
    return PKG_DONE;
  }

  uint8_t release(bool sensorPresent, EventQueue &events) {
    if (!gripper_.isOpenCommanded() || !gripper_.servoSettled()) return PKG_RUNNING;
    verification_ = gripper_.verify(sensorPresent);
    if (verification_ == GRIP_VERIFIED_PRESENT) {
      gripper_.authorizeRelease(false);
      return fail(EV_RELEASE_FAILED, events);  // still in the jaws: stays "carrying"
    }
    events.push(verification_ == GRIP_VERIFIED_ABSENT ? EV_RELEASE_VERIFIED : EV_RELEASE_UNVERIFIED);
    gripper_.setCarrying(false);
    maneuver_.drive((int16_t)-cfg_.pickupPwm, (int16_t)-cfg_.pickupPwm, cfg_.deliveryBackoffMs);
    enter(PK_BACKOFF);
    return PKG_RUNNING;
  }

  uint8_t fail(uint8_t reason, EventQueue &events) {
    events.push(reason);
    failReason_ = reason;
    maneuver_.cancel();
    gripper_.authorizeRelease(false);
    phase_ = PK_FAILED;
    return PKG_FAILED;
  }

  void enter(uint8_t phase) {
    phase_ = phase;
    phaseMs_ = 0;
  }

  const RobotConfig &cfg_;
  GripperController &gripper_;
  Maneuver maneuver_;
  uint8_t phase_ = PK_IDLE;
  uint16_t phaseMs_ = 0;
  uint8_t attempt_ = 0;
  uint8_t verification_ = GRIP_NOT_CHECKED;
  uint8_t failReason_ = EV_NONE;
};

#endif
