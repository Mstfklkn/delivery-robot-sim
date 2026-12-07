// ADR-1 Arduino 1 firmware — top-level controller.
//
// Hardware-independent: the sketch reads the pins into RobotInputs, calls tick(), and writes
// RobotOutputs back. Host tests drive exactly the same code with simulated inputs.
//
// ONE authoritative motor path. Every control period:
//   1. sense      LDRs, button, E-stop input, ultrasonic reading (if a new one arrived)
//   2. decide     mission (navigator / package handler) produces a wheel REQUEST
//   3. arbitrate  priority, highest first — the first that applies wins:
//                   1 E-stop latched              → output zero, immediately
//                   2 obstacle stop / sensor fault / sensor not yet confirmed → zero, immediately
//                   3 mission state forbids motion (IDLE, SECURED, ended, …) → zero, immediately
//                   4 navigation / package-handling request
//                   5 line-follower request (inside the navigator)
//   4. actuate    MotorController (ramps, safe reversal) → DriverOutput
// While a safety layer blocks, the mission's own timers and maneuvers are paused (not the
// mission/leg timeouts), so a robot that waited for an obstacle resumes where it was — only
// in mission states that permit motion. Nothing ever starts after boot or an E-stop reset
// without an explicit start command.
#ifndef ADR_ROBOT_CONTROLLER_H
#define ADR_ROBOT_CONTROLLER_H

#include "MotorController.h"
#include "ObstacleSafety.h"
#include "EmergencyStop.h"
#include "RouteNavigator.h"
#include "PackageHandler.h"
#include "MissionManager.h"
#include "Telemetry.h"
#include "StatusIndicator.h"
#include "CalibrationStore.h"

struct RobotInputs {
  int16_t ldrLeft;
  int16_t ldrRight;
  bool buttonPressed;      // polarity already applied by the sketch
  bool estopClosed;        // NC E-stop circuit closed (true when no E-stop is installed)
  bool gripSensorPresent;  // optional package-present switch
  bool echoFresh;          // a new ultrasonic reading is in `echo`
  EchoReading echo;
};

struct RobotOutputs {
  DriverOutput motors;
  uint8_t servoDeg;
  bool led;
  bool buzzer;
};

enum BlockReason { BLOCK_NONE = 0, BLOCK_ESTOP, BLOCK_OBSTACLE, BLOCK_SENSOR, BLOCK_MISSION };

class RobotController {
 public:
  RobotController(RobotConfig &cfg, const RouteTable &route)
      : cfg_(cfg), route_(route), line_(cfg), motors_(cfg), obstacle_(cfg), estop_(cfg), gripper_(cfg),
        handler_(cfg, gripper_), navigator_(cfg, route), telemetry_(cfg) {}

  /** Boot: report the state; check the route. Motors stay off. */
  void begin(uint32_t nowMs) {
    lastControlMs_ = nowMs;
    started_ = true;
    routeValid_ = route_.validate() < 0;
    telemetry_.reset(nowMs);
    telemetry_.sendEvent(EV_BOOT);
    telemetry_.sendState(mission_.state());
    mission_.takeChanged();
    if (!estop_.available()) telemetry_.sendEvent(EV_ESTOP_UNAVAILABLE);
    if (!routeValid_) telemetry_.sendEvent(EV_ROUTE_INVALID);
    if (!line_.calibrated()) telemetry_.sendEvent(EV_SENSOR_UNCALIBRATED);
  }

  /**
   * Call every loop pass; the control step runs every controlPeriodMs.
   * @return true if a control step ran (the inputs, incl. a fresh echo, were consumed)
   */
  bool tick(uint32_t nowMs, const RobotInputs &in) {
    if (!started_) begin(nowMs);
    uint32_t sinceMs = nowMs - lastControlMs_;
    if (sinceMs < cfg_.controlPeriodMs) return false;
    uint16_t dtMs = (uint16_t)(sinceMs > 100 ? 100 : sinceMs);  // a stalled loop must not jump timers
    lastControlMs_ = nowMs;
    events_.clear();

    sense(nowMs, in);
    if (pendingStop_) requestStop(nowMs);
    else if (pendingStart_) requestStart(nowMs);
    pendingStart_ = pendingStop_ = false;
    WheelCommand request = Fw::stop();
    block_ = blockReason();
    if (mission_.active()) {
      uint8_t timeout = mission_.checkTimeouts(nowMs, cfg_);
      if (timeout != EV_NONE) failMission(timeout, nowMs);
      else if (block_ == BLOCK_NONE || block_ == BLOCK_MISSION) request = runMission(nowMs, dtMs, in);
      advanceHandoff(nowMs, dtMs);
    }
    block_ = blockReason();  // the mission may have changed state
    applyMotion(request, dtMs);
    if (!estop_.latched()) gripper_.update(dtMs);
    report(nowMs);
    return true;
  }

  RobotOutputs outputs(uint32_t nowMs) {
    RobotOutputs o;
    o.motors = motors_.output();
    o.servoDeg = gripper_.servoDeg();
    o.led = StatusIndicator::led(ledPattern(), nowMs);
    o.buzzer = indicator_.buzzer(nowMs);
    return o;
  }

  /** Operator commands from outside the control step (USB serial): run on the next tick. */
  void commandStart() { pendingStart_ = true; }
  void commandStop() { pendingStop_ = true; }

  // ---------------------------------------------------------------------- LDR calibration
  // Operator procedure over USB serial (the sketch persists the record in EEPROM). Every
  // step is refused while a mission is active, and a start is refused while capturing.

  /** Applies a stored record (call before begin()). @return a CalibrationLoad code */
  uint8_t loadCalibration(const uint8_t *record) {
    uint8_t r = CalibrationStore::decode(record, cfg_);
    if (r == CAL_LOAD_OK) line_.markStored();
    return r;
  }

  /** @return false if a mission is active */
  bool startCalibration() {
    if (mission_.active()) return false;
    line_.startCapture();
    return true;
  }

  /**
   * Ends the capture. @return true with `record` filled (for EEPROM) if it was usable;
   * false: calibration unchanged.
   */
  bool finishCalibration(uint8_t *record) {
    if (mission_.active() || !line_.capturing()) return false;
    bool ok = line_.finishCapture() && line_.calibrationPlausible();
    if (!ok) {
      telemetry_.sendEvent(EV_CALIBRATION_FAILED);
      return false;
    }
    CalibrationStore::encode(cfg_, record);
    telemetry_.sendEvent(EV_CALIBRATED);
    return true;
  }

  /** Drops the captured/stored calibration. @return true with an erased `record` for EEPROM */
  bool forgetCalibration(uint8_t *record) {
    if (mission_.active()) return false;
    line_.clearCalibration();
    CalibrationStore::erase(record);
    if (!line_.calibrated()) telemetry_.sendEvent(EV_SENSOR_UNCALIBRATED);
    return true;
  }

  // ---------------------------------------------------------------------- read-only access
  uint8_t missionState() const { return mission_.state(); }
  uint8_t safetyState() const { return obstacle_.state(); }
  uint8_t block() const { return block_; }
  bool estopLatched() const { return estop_.latched(); }
  const LineSensor &line() const { return line_; }
  LineSensor &lineSensor() { return line_; }
  const MotorController &motors() const { return motors_; }
  const GripperController &gripper() const { return gripper_; }
  const RouteNavigator &navigator() const { return navigator_; }
  const PackageHandler &handler() const { return handler_; }
  const ObstacleSafety &obstacle() const { return obstacle_; }
  const MissionManager &mission() const { return mission_; }
  Telemetry &telemetry() { return telemetry_; }
  const EventQueue &lastEvents() const { return events_; }
  bool routeValid() const { return routeValid_; }

  /** Distance for telemetry: cm, -1 no echo in range, -2 no valid reading / fault. */
  int16_t distanceCm() const {
    if (obstacle_.state() == SAFE_SENSOR_FAULT) return -2;
    if (obstacle_.lastStatus() == ECHO_NONE) return -1;
    if (obstacle_.lastStatus() != ECHO_VALID) return -2;
    return (int16_t)(obstacle_.filteredMm() / 10);
  }

 private:
  /** Operator start (button / command). @return false if refused (the event says why) */
  bool requestStart(uint32_t nowMs) {
    uint8_t refusal = startRefusal();
    if (refusal != EV_NONE) {
      events_.push(EV_START_REFUSED);
      events_.push(refusal);
      indicator_.beep(3, 80, nowMs);
      return false;
    }
    if (mission_.state() != MS_IDLE) mission_.transition(MS_IDLE, nowMs);
    bool carrying = gripper_.carrying();
    mission_.transition(carrying ? MS_NAVIGATING_TO_DELIVERY : MS_NAVIGATING_TO_PICKUP, nowMs);
    navigator_.beginLeg(carrying ? 1 : 0);
    handler_.reset();
    events_.push(EV_START);
    indicator_.beep(1, 150, nowMs);
    return true;
  }

  /** Operator stop: mission ABORTED, motors off at once; a carried package stays clamped. */
  void requestStop(uint32_t nowMs) {
    if (!mission_.active()) return;
    endMission(MS_ABORTED, EV_OPERATOR_STOP, nowMs);
  }

  void sense(uint32_t nowMs, const RobotInputs &in) {
    line_.update(in.ldrLeft, in.ldrRight);
    uint8_t ev = estop_.update(in.estopClosed);
    if (ev != EV_NONE) onEstop(nowMs);
    events_.push(ev);
    if (in.echoFresh) {
      uint8_t sev = obstacle_.update(in.echo);
      events_.push(sev);
      if (sev == EV_OBSTACLE || sev == EV_SENSOR_FAULT) indicator_.beep(sev == EV_OBSTACLE ? 1 : 2, 200, nowMs);
    }
    uint8_t btn = button_.update(in.buttonPressed, nowMs);
    if (btn == BTN_LONG && estop_.latched()) {
      uint8_t reset = estop_.requestReset();  // restarts nothing
      events_.push(reset);
      if (reset != EV_NONE) gripper_.unfreeze();
    } else if (btn == BTN_SHORT) {
      if (mission_.active()) requestStop(nowMs);
      else requestStart(nowMs);
    }
  }

  void onEstop(uint32_t nowMs) {
    motors_.stopNow();
    gripper_.freeze();  // movement stops where it is; a held package stays clamped
    if (mission_.active()) endMission(MS_ABORTED, EV_NONE, nowMs);
    indicator_.beep(5, 100, nowMs);
  }

  uint8_t blockReason() const {
    if (estop_.latched()) return BLOCK_ESTOP;
    if (obstacle_.state() == SAFE_OBSTACLE_STOP) return BLOCK_OBSTACLE;
    if (obstacle_.blocking()) return BLOCK_SENSOR;
    if (!mission_.permitsMotion()) return BLOCK_MISSION;
    return BLOCK_NONE;
  }

  /** The single motor path: only an unblocked request reaches the motors. */
  void applyMotion(const WheelCommand &request, uint16_t dtMs) {
    if (block_ != BLOCK_NONE) motors_.stopNow();
    else motors_.setTarget(request);
    motors_.update(dtMs);
  }

  uint8_t startRefusal() const {
    if (!routeValid_) return EV_ROUTE_INVALID;
    if (estop_.latched() || (estop_.available() && !estop_.circuitClosed())) return EV_ESTOP;
    if (obstacle_.state() == SAFE_SENSOR_FAULT || obstacle_.state() == SAFE_INITIALIZING) return EV_SENSOR_FAULT;
    if (obstacle_.state() == SAFE_OBSTACLE_STOP) return EV_OBSTACLE;
    if (line_.capturing()) return EV_CALIBRATING;
    if (!line_.calibrated()) return EV_SENSOR_UNCALIBRATED;
    if (gripper_.frozen()) return EV_GRIPPER_LOCKED;
    if (!mission_.canStart()) return EV_START_REFUSED;
    return EV_NONE;
  }

  WheelCommand runMission(uint32_t nowMs, uint16_t dtMs, const RobotInputs &in) {
    WheelCommand out = Fw::stop();
    switch (mission_.state()) {
      case MS_NAVIGATING_TO_PICKUP:
      case MS_NAVIGATING_TO_DELIVERY:
      case MS_NAVIGATING_TO_END: {
        uint8_t r = navigator_.update(line_, dtMs, out, events_);
        if (r == NAV_FAILED) failMission(navigator_.failReason(), nowMs);
        else if (r == NAV_ARRIVED) arrived(navigator_.arrivedAction(), nowMs);
        return r == NAV_RUNNING ? out : Fw::stop();
      }
      case MS_PICKUP_IN_PROGRESS:
      case MS_DELIVERY_IN_PROGRESS: {
        uint8_t r = handler_.update(line_, dtMs, in.gripSensorPresent, out, events_);
        if (r == PKG_FAILED) failMission(handler_.failReason(), nowMs);
        else if (r == PKG_DONE) {
          bool pickup = mission_.state() == MS_PICKUP_IN_PROGRESS;
          mission_.transition(pickup ? MS_PACKAGE_SECURED : MS_DELIVERY_CONFIRMED, nowMs);
          handoffMs_ = cfg_.handoffMs;
        }
        return r == PKG_RUNNING ? out : Fw::stop();
      }
      case MS_PACKAGE_SECURED:
      case MS_DELIVERY_CONFIRMED:
        // Not a motion state: handled in advanceHandoff (blocked by the mission restriction)
        return Fw::stop();
      default: return Fw::stop();
    }
  }

  void arrived(uint8_t action, uint32_t nowMs) {
    uint8_t s = mission_.state();
    bool ok = (s == MS_NAVIGATING_TO_PICKUP && action == ACT_PICKUP)
        || (s == MS_NAVIGATING_TO_DELIVERY && action == ACT_DELIVERY) || (s == MS_NAVIGATING_TO_END && action == ACT_END);
    if (!ok) {
      failMission(EV_ROUTE_MISMATCH, nowMs);
      return;
    }
    if (action == ACT_END) {
      mission_.transition(MS_COMPLETED, nowMs);
      indicator_.beep(2, 150, nowMs);
      return;
    }
    bool pickup = action == ACT_PICKUP;
    mission_.transition(pickup ? MS_PICKUP_IN_PROGRESS : MS_DELIVERY_IN_PROGRESS, nowMs);
    bool started = pickup ? handler_.startPickup(events_) : handler_.startDelivery(events_);
    if (!started) failMission(handler_.failReason(), nowMs);
  }

  void failMission(uint8_t reason, uint32_t nowMs) { endMission(MS_FAILED, reason, nowMs); }

  void endMission(uint8_t state, uint8_t reason, uint32_t nowMs) {
    events_.push(reason);
    navigator_.stop();
    handler_.abort();
    // Stop any jaw movement where it is; never open (a carried package stays clamped)
    if (!gripper_.frozen()) {
      gripper_.freeze();
      gripper_.unfreeze();
    }
    motors_.stopNow();
    mission_.transition(state, nowMs);
    indicator_.beep(state == MS_FAILED ? 3 : 1, 300, nowMs);
  }

  /** PACKAGE_SECURED / DELIVERY_CONFIRMED hand over to the next leg after handoffMs. */
  void advanceHandoff(uint32_t nowMs, uint16_t dtMs) {
    uint8_t s = mission_.state();
    if (s != MS_PACKAGE_SECURED && s != MS_DELIVERY_CONFIRMED) return;
    if (estop_.latched() || obstacle_.blocking()) return;
    handoffMs_ = dtMs >= handoffMs_ ? 0 : (uint16_t)(handoffMs_ - dtMs);
    if (handoffMs_ > 0) return;
    bool secured = s == MS_PACKAGE_SECURED;
    mission_.transition(secured ? MS_NAVIGATING_TO_DELIVERY : MS_NAVIGATING_TO_END, nowMs);
    navigator_.beginLeg(secured ? 1 : 2);
  }

  void report(uint32_t nowMs) {
    for (uint8_t i = 0; i < events_.count; ++i) telemetry_.sendEvent(events_.items[i]);
    if (mission_.takeChanged()) telemetry_.sendState(mission_.state());
    telemetry_.schedule(nowMs, line_.raw(LineSensor::LEFT), line_.raw(LineSensor::RIGHT), distanceCm());
    telemetry_.refreshState(nowMs, mission_.state());
  }

  uint8_t ledPattern() const {
    if (estop_.latched()) return LED_ESTOP;
    if (obstacle_.state() == SAFE_SENSOR_FAULT) return LED_FAULT;
    if (mission_.active()) return obstacle_.state() == SAFE_OBSTACLE_STOP ? LED_OBSTACLE : LED_RUNNING;
    uint8_t s = mission_.state();
    if (s == MS_COMPLETED) return LED_SOLID;
    if (s == MS_FAILED || s == MS_ABORTED) return LED_ENDED;
    return startRefusal() == EV_NONE ? LED_READY : LED_NOT_READY;
  }

  RobotConfig &cfg_;
  const RouteTable &route_;
  LineSensor line_;
  MotorController motors_;
  ObstacleSafety obstacle_;
  EmergencyStop estop_;
  Button button_;
  GripperController gripper_;
  PackageHandler handler_;
  RouteNavigator navigator_;
  MissionManager mission_;
  Telemetry telemetry_;
  StatusIndicator indicator_;
  EventQueue events_;
  uint32_t lastControlMs_ = 0;
  uint16_t handoffMs_ = 0;
  uint8_t block_ = BLOCK_MISSION;
  bool started_ = false;
  bool routeValid_ = false;
  bool pendingStart_ = false;
  bool pendingStop_ = false;
};

#endif
