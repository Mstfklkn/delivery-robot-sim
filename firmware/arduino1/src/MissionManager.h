// ADR-1 Arduino 1 firmware — mission state machine (explicit, validated transitions).
//
//   IDLE → NAVIGATING_TO_PICKUP → PICKUP_IN_PROGRESS → PACKAGE_SECURED
//        → NAVIGATING_TO_DELIVERY → DELIVERY_IN_PROGRESS → DELIVERY_CONFIRMED
//        → NAVIGATING_TO_END → COMPLETED
//   every active state → FAILED (fault, timeout, route deviation) or ABORTED (operator, E-stop)
//   COMPLETED / FAILED / ABORTED → IDLE (only on a new start command)
//   IDLE → NAVIGATING_TO_DELIVERY when a package is already on board (no second pickup)
// Any other transition is rejected (and counted). Nothing ever starts on its own after boot.
#ifndef ADR_MISSION_MANAGER_H
#define ADR_MISSION_MANAGER_H

#include "Config.h"

class MissionManager {
 public:
  MissionManager() : state_(MS_IDLE), enteredAtMs_(0), startedAtMs_(0), rejected_(0), changed_(true) {}

  /** Bitmask of the states reachable from `from`. */
  static uint16_t allowedFrom(uint8_t from) {
    const uint16_t ends = stateBit(MS_FAILED) | stateBit(MS_ABORTED);
    switch (from) {
      case MS_IDLE: return stateBit(MS_NAVIGATING_TO_PICKUP) | stateBit(MS_NAVIGATING_TO_DELIVERY);
      case MS_NAVIGATING_TO_PICKUP: return stateBit(MS_PICKUP_IN_PROGRESS) | ends;
      case MS_PICKUP_IN_PROGRESS: return stateBit(MS_PACKAGE_SECURED) | ends;
      case MS_PACKAGE_SECURED: return stateBit(MS_NAVIGATING_TO_DELIVERY) | ends;
      case MS_NAVIGATING_TO_DELIVERY: return stateBit(MS_DELIVERY_IN_PROGRESS) | ends;
      case MS_DELIVERY_IN_PROGRESS: return stateBit(MS_DELIVERY_CONFIRMED) | ends;
      case MS_DELIVERY_CONFIRMED: return stateBit(MS_NAVIGATING_TO_END) | ends;
      case MS_NAVIGATING_TO_END: return stateBit(MS_COMPLETED) | ends;
      case MS_COMPLETED:
      case MS_FAILED:
      case MS_ABORTED: return stateBit(MS_IDLE);
      default: return 0;
    }
  }

  /** @return false (state unchanged) if `to` is not a valid next state */
  bool transition(uint8_t to, uint32_t nowMs) {
    if (to >= MS_COUNT || !(allowedFrom(state_) & stateBit(to))) {
      ++rejected_;
      return false;
    }
    if (state_ == MS_IDLE) startedAtMs_ = nowMs;
    state_ = to;
    enteredAtMs_ = nowMs;
    changed_ = true;
    return true;
  }

  uint8_t state() const { return state_; }
  bool active() const { return state_ >= MS_NAVIGATING_TO_PICKUP && state_ <= MS_NAVIGATING_TO_END; }
  bool canStart() const { return !active(); }
  bool navigating() const {
    return state_ == MS_NAVIGATING_TO_PICKUP || state_ == MS_NAVIGATING_TO_DELIVERY || state_ == MS_NAVIGATING_TO_END;
  }
  /** States in which the robot may drive at all (mission restriction, priority 3). */
  bool permitsMotion() const {
    return navigating() || state_ == MS_PICKUP_IN_PROGRESS || state_ == MS_DELIVERY_IN_PROGRESS;
  }
  uint16_t rejectedCount() const { return rejected_; }

  /** @return EV_MISSION_TIMEOUT / EV_LEG_TIMEOUT when exceeded, else EV_NONE */
  uint8_t checkTimeouts(uint32_t nowMs, const RobotConfig &cfg) const {
    if (!active()) return EV_NONE;
    if (Fw::elapsed(nowMs, startedAtMs_, cfg.missionTimeoutMs)) return EV_MISSION_TIMEOUT;
    if (navigating() && Fw::elapsed(nowMs, enteredAtMs_, cfg.legTimeoutMs)) return EV_LEG_TIMEOUT;
    return EV_NONE;
  }

  /** True once after every state change (telemetry sends S:). */
  bool takeChanged() {
    bool c = changed_;
    changed_ = false;
    return c;
  }

 private:
  static uint16_t stateBit(uint8_t s) { return (uint16_t)(1u << s); }

  uint8_t state_;
  uint32_t enteredAtMs_;
  uint32_t startedAtMs_;
  uint16_t rejected_;
  bool changed_;
};

#endif
