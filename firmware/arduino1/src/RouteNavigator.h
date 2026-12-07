// ADR-1 Arduino 1 firmware — route execution with a junction decision queue.
//
// Runs one mission leg (to PICKUP, to DELIVERY, to END) along the configured RouteTable:
// follow the line; when the detector reports the feature the current step expects, act
// (straight on; approach + pivot left/right; U-turn; or arrive at a station). Anything
// else is handled conservatively:
//   a junction / marker the route does not expect   → ROUTE_MISMATCH → leg FAILED
//   the expected feature does not appear in time    → JUNCTION_MISSED → leg FAILED
//   the line is lost and cannot be found again      → LINE_FAILED → leg FAILED
//   a turn finds no line                            → TURN_FAILED → leg FAILED
// Failing stops the robot; it never guesses its way on (no full localisation on two LDRs).
#ifndef ADR_ROUTE_NAVIGATOR_H
#define ADR_ROUTE_NAVIGATOR_H

#include "Route.h"
#include "LineFollower.h"
#include "JunctionDetector.h"
#include "Maneuver.h"

enum NavOutcome { NAV_RUNNING = 0, NAV_ARRIVED, NAV_FAILED };
enum NavMode { NAVM_IDLE = 0, NAVM_FOLLOW, NAVM_APPROACH, NAVM_TURN, NAVM_DONE };

class RouteNavigator {
 public:
  RouteNavigator(const RobotConfig &cfg, const RouteTable &route)
      : cfg_(cfg), route_(route), follower_(cfg), detector_(cfg) {
    stop();
  }

  void beginLeg(uint8_t leg) {
    step_ = route_.legStart(leg);
    stepElapsedMs_ = 0;
    mode_ = NAVM_FOLLOW;
    arrivedAction_ = ACT_STRAIGHT;
    failReason_ = EV_NONE;
    maneuver_.cancel();
    follower_.start();
    detector_.reset();
  }

  void stop() {
    mode_ = NAVM_IDLE;
    maneuver_.cancel();
    follower_.stop();
    step_ = 0;
    stepElapsedMs_ = 0;
  }

  uint8_t update(const LineSensor &s, uint16_t dtMs, WheelCommand &out, EventQueue &events) {
    out = Fw::stop();
    if (mode_ == NAVM_IDLE || mode_ == NAVM_DONE) return NAV_RUNNING;
    if (step_ >= route_.count()) return fail(EV_ROUTE_MISMATCH);
    const RouteStep &step = route_.at(step_);
    stepElapsedMs_ += dtMs;
    if (step.maxSec > 0 && stepElapsedMs_ > (uint32_t)step.maxSec * 1000UL) return fail(EV_JUNCTION_MISSED);

    if (mode_ == NAVM_APPROACH || mode_ == NAVM_TURN) return runManeuver(s, dtMs, out);

    out = follower_.update(s, dtMs, events);
    if (follower_.status() == FOLLOW_FAILED) return fail(EV_LINE_FAILED);
    bool debounced = stepElapsedMs_ >= step.minMs;
    if (follower_.lostNow() && step.expect == EXPECT_LINE_END && debounced) {
      events.push(EV_LINE_END);
      return lineEnd(step.action, out);
    }
    uint8_t det = detector_.update(s, dtMs);
    if (det == EV_NONE) return NAV_RUNNING;
    events.push(det);
    if (!debounced) return NAV_RUNNING;  // the feature we just handled, seen again
    if (det == EV_JUNCTION && step.expect == EXPECT_JUNCTION) return junction(step.action, out);
    if (det == EV_MARKER && step.expect == EXPECT_MARKER) return arrive(step.action, out);
    return fail(EV_ROUTE_MISMATCH);
  }

  uint8_t mode() const { return mode_; }
  uint8_t stepIndex() const { return step_; }
  uint8_t arrivedAction() const { return arrivedAction_; }
  uint8_t failReason() const { return failReason_; }
  const LineFollower &follower() const { return follower_; }
  const JunctionDetector &detector() const { return detector_; }

 private:
  uint8_t junction(uint8_t action, WheelCommand &out) {
    if (action == ACT_STRAIGHT) {
      advance();
      return NAV_RUNNING;  // keep following straight across the bar
    }
    pendingDir_ = action == ACT_RIGHT ? -1 : 1;
    pendingUturn_ = action == ACT_UTURN;
    follower_.stop();
    maneuver_.drive(cfg_.basePwm, cfg_.basePwm, cfg_.approachMs);  // sensors are ahead of the axle
    mode_ = NAVM_APPROACH;
    out = Fw::cmd(cfg_.basePwm, cfg_.basePwm);
    return NAV_RUNNING;
  }

  uint8_t lineEnd(uint8_t action, WheelCommand &out) {
    out = Fw::stop();
    if (action == ACT_END) return arrive(action, out);
    follower_.stop();
    pendingUturn_ = true;
    pendingDir_ = 1;
    startPivot();
    return NAV_RUNNING;
  }

  void startPivot() {
    if (pendingUturn_) maneuver_.pivot(pendingDir_, cfg_.turnPwm, cfg_.uturnMinMs, cfg_.uturnMaxMs);
    else maneuver_.pivot(pendingDir_, cfg_.turnPwm, cfg_.turnMinMs, cfg_.turnMaxMs);
    mode_ = NAVM_TURN;
  }

  uint8_t runManeuver(const LineSensor &s, uint16_t dtMs, WheelCommand &out) {
    uint8_t r = maneuver_.update(s, dtMs, out);
    if (r == MAN_RUNNING) return NAV_RUNNING;
    if (r == MAN_FAILED) return fail(EV_TURN_FAILED);
    if (mode_ == NAVM_APPROACH) {
      startPivot();
      return NAV_RUNNING;
    }
    advance();
    mode_ = NAVM_FOLLOW;
    follower_.start();
    detector_.reset();
    return NAV_RUNNING;
  }

  uint8_t arrive(uint8_t action, WheelCommand &out) {
    out = Fw::stop();
    arrivedAction_ = action;
    follower_.stop();
    maneuver_.cancel();
    advance();
    mode_ = NAVM_DONE;
    return NAV_ARRIVED;
  }

  uint8_t fail(uint8_t reason) {
    failReason_ = reason;
    follower_.stop();
    maneuver_.cancel();
    mode_ = NAVM_DONE;
    return NAV_FAILED;
  }

  void advance() {
    ++step_;
    stepElapsedMs_ = 0;
  }

  const RobotConfig &cfg_;
  const RouteTable &route_;
  LineFollower follower_;
  JunctionDetector detector_;
  Maneuver maneuver_;
  uint8_t mode_ = NAVM_IDLE;
  uint8_t step_ = 0;
  uint32_t stepElapsedMs_ = 0;
  uint8_t arrivedAction_ = ACT_STRAIGHT;
  uint8_t failReason_ = EV_NONE;
  int8_t pendingDir_ = 1;
  bool pendingUturn_ = false;
};

#endif
