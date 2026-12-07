// Mission state machine, route table, pickup/delivery sequences and the complete
// RobotController (safety priority, no automatic restart, full scripted missions).
#include <string>
#include <vector>
#include "TestFramework.h"
#include "../arduino1/src/RobotController.h"
#include "../arduino1/src/CalibrationStore.h"

namespace {

const int16_t WHITE = 920;
const int16_t BLACK = 90;
const int16_t EDGE = 750;

struct StringSink : public ByteSink {
  std::string out;
  void writeByte(uint8_t b) { out.push_back((char)b); }
};

/**
 * Test oracle standing in for the physical track: it shows the LDRs what the route says comes
 * next (after some travel time), a bar under both sensors at junctions, a pad at stations,
 * white at a line end, and the new line during pivots. It does NOT model physics — the
 * firmware logic is what is under test.
 */
struct Track {
  uint8_t lastStep = 255;
  uint8_t lastMode = 255;
  uint8_t lastMission = 255;
  uint32_t sinceMs = 0;
  uint32_t travelMs = 1200;
  bool lineEnds = true;      // false: show nothing at a line end (a broken track)
  bool showFeatures = true;  // false: the expected junction never appears

  void sensors(const RobotConfig &cfg, const RouteTable &route, const RobotController &robot, int16_t &l, int16_t &r) {
    const RouteNavigator &nav = robot.navigator();
    uint8_t ms = robot.missionState();
    l = r = EDGE;
    if (ms == MS_PICKUP_IN_PROGRESS || ms == MS_DELIVERY_IN_PROGRESS || ms == MS_PACKAGE_SECURED || ms == MS_DELIVERY_CONFIRMED) {
      l = r = BLACK;  // standing on the station pad
      return;
    }
    if (nav.stepIndex() != lastStep || nav.mode() != lastMode || ms != lastMission) {
      lastStep = nav.stepIndex();
      lastMode = nav.mode();
      lastMission = ms;
      sinceMs = 0;
    }
    sinceMs += 20;
    if (nav.mode() == NAVM_TURN) {
      // The new line reaches the leading sensor a little after the minimum turn angle
      bool uturn = nav.stepIndex() < route.count() && route.at(nav.stepIndex()).action == ACT_UTURN;
      uint32_t lineAt = (uint32_t)(uturn ? cfg.uturnMinMs : cfg.turnMinMs) + 100;
      if (sinceMs >= lineAt && sinceMs < lineAt + 100) l = r = BLACK;
      else if (sinceMs < lineAt) l = r = WHITE;
      return;
    }
    if (nav.mode() != NAVM_FOLLOW || nav.stepIndex() >= route.count()) return;
    if (sinceMs < 200 && (ms == MS_NAVIGATING_TO_DELIVERY || ms == MS_NAVIGATING_TO_END)) {
      l = r = BLACK;  // still leaving the previous station's pad
      return;
    }
    if (!showFeatures || sinceMs < travelMs) return;
    const RouteStep &st = route.at(nav.stepIndex());
    if (st.expect == EXPECT_JUNCTION) {
      if (sinceMs < travelMs + 120) l = r = BLACK;
    } else if (st.expect == EXPECT_MARKER) {
      l = r = BLACK;
    } else if (lineEnds) {
      l = r = WHITE;
    }
  }
};

struct Rig {
  RobotConfig cfg;
  RouteTable route;
  RobotController robot;
  Track track;
  StringSink link;
  uint32_t now = 0;
  bool button = false;
  bool estopClosed = true;
  bool gripPresent = false;
  bool echoDead = false;
  uint32_t obstacleMm = 0;  // 0 = nothing in range
  bool trackOn = true;
  int16_t ldrL = EDGE, ldrR = EDGE;
  uint8_t pumpBytes = 64;  // telemetry bytes written per 20 ms step
  std::vector<uint8_t> states;
  uint32_t lastEchoMs = 0;

  // The rig models a robot whose LDR values were measured (see the calibration tests below
  // for a robot that still runs on the placeholder defaults)
  explicit Rig(const RouteTable &r = RouteTable()) : route(r), robot(cfg, route) { cfg.ldrCalibrationMeasured = true; }

  void boot() {
    robot.begin(now);
    states.push_back(robot.missionState());
  }

  void step(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 20) {
      now += 20;
      RobotInputs in;
      if (trackOn) track.sensors(cfg, route, robot, ldrL, ldrR);
      in.ldrLeft = ldrL;
      in.ldrRight = ldrR;
      in.buttonPressed = button;
      in.estopClosed = estopClosed;
      in.gripSensorPresent = gripPresent;
      in.echoFresh = now - lastEchoMs >= 60;
      if (in.echoFresh) {
        lastEchoMs = now;
        in.echo = echoDead ? EchoReading::classify(false, false, 0, cfg)
                 : obstacleMm ? EchoReading::classify(true, true, EchoReading::widthForMm(obstacleMm), cfg)
                              : EchoReading::classify(true, false, 30000, cfg);
      }
      robot.tick(now, in);
      robot.telemetry().pump(link, pumpBytes);
      if (states.empty() || states.back() != robot.missionState()) states.push_back(robot.missionState());
    }
  }

  void press(uint32_t holdMs = 100) {
    button = true;
    step(holdMs);
    button = false;
    step(100);
  }

  bool stepUntil(uint8_t state, uint32_t maxMs) {
    for (uint32_t t = 0; t < maxMs; t += 20) {
      step(20);
      if (robot.missionState() == state) return true;
    }
    return false;
  }

  bool driving() const { return robot.motors().leftPwm() != 0 || robot.motors().rightPwm() != 0; }
  bool sent(const char *frame) const { return link.out.find(std::string(frame) + "\n") != std::string::npos; }
};

/** Boots, lets the ultrasonic confirm a clear path, and starts a mission. */
void startMission(Rig &rig) {
  rig.boot();
  rig.step(400);
  rig.press();
}

bool contains(const std::vector<uint8_t> &v, uint8_t s) {
  for (uint8_t x : v)
    if (x == s) return true;
  return false;
}

}  // namespace

// ------------------------------------------------------------------------------- state machine

TEST(mission_transitions_follow_the_table) {
  MissionManager m;
  uint32_t t = 0;
  const uint8_t happy[] = {MS_NAVIGATING_TO_PICKUP, MS_PICKUP_IN_PROGRESS, MS_PACKAGE_SECURED, MS_NAVIGATING_TO_DELIVERY,
                           MS_DELIVERY_IN_PROGRESS, MS_DELIVERY_CONFIRMED, MS_NAVIGATING_TO_END, MS_COMPLETED, MS_IDLE};
  for (uint8_t s : happy) CHECK(m.transition(s, t += 10));
  CHECK_EQ(m.rejectedCount(), 0);
}

TEST(mission_rejects_invalid_transitions) {
  MissionManager m;
  CHECK(!m.transition(MS_PICKUP_IN_PROGRESS, 0));  // IDLE cannot skip navigation
  CHECK(!m.transition(MS_COMPLETED, 0));
  CHECK(m.transition(MS_NAVIGATING_TO_PICKUP, 0));
  CHECK(!m.transition(MS_DELIVERY_CONFIRMED, 0));  // no delivery without a pickup
  CHECK(m.transition(MS_ABORTED, 0));
  CHECK(!m.transition(MS_NAVIGATING_TO_PICKUP, 0));  // ended missions only return to IDLE
  CHECK(!m.transition(MS_COUNT, 0));
  CHECK_EQ(m.state(), MS_ABORTED);
  CHECK_EQ(m.rejectedCount(), 5);
}

TEST(mission_motion_permissions_and_timeouts) {
  RobotConfig cfg;
  cfg.legTimeoutMs = 1000;
  cfg.missionTimeoutMs = 5000;
  MissionManager m;
  CHECK(!m.permitsMotion());
  m.transition(MS_NAVIGATING_TO_PICKUP, 0);
  CHECK(m.permitsMotion());
  CHECK_EQ(m.checkTimeouts(500, cfg), EV_NONE);
  CHECK_EQ(m.checkTimeouts(1000, cfg), EV_LEG_TIMEOUT);
  m.transition(MS_PICKUP_IN_PROGRESS, 900);
  m.transition(MS_PACKAGE_SECURED, 950);
  CHECK(!m.permitsMotion());
  CHECK_EQ(m.checkTimeouts(5000, cfg), EV_MISSION_TIMEOUT);
}

// ------------------------------------------------------------------------------- route table

TEST(route_validation_accepts_the_default_and_rejects_bad_routes) {
  CHECK_EQ(RouteTable().validate(), -1);
  CHECK_EQ(RouteTable().legStart(1), 2);
  CHECK_EQ(RouteTable().legStart(2), 5);
  const RouteStep noPickup[] = {{EXPECT_MARKER, ACT_DELIVERY, 0, 0}, {EXPECT_MARKER, ACT_END, 0, 0}};
  CHECK(RouteTable(noPickup, 2).validate() >= 0);
  const RouteStep wrongKind[] = {{EXPECT_JUNCTION, ACT_PICKUP, 0, 0}, {EXPECT_MARKER, ACT_DELIVERY, 0, 0}, {EXPECT_MARKER, ACT_END, 0, 0}};
  CHECK_EQ(RouteTable(wrongKind, 3).validate(), 0);
  const RouteStep endEarly[] = {{EXPECT_MARKER, ACT_PICKUP, 0, 0}, {EXPECT_MARKER, ACT_END, 0, 0}, {EXPECT_MARKER, ACT_DELIVERY, 0, 0}};
  CHECK_EQ(RouteTable(endEarly, 3).validate(), 1);
  CHECK_EQ(RouteTable(noPickup, 0).validate(), 0);
}

// ------------------------------------------------------------------------------- package handler

TEST(pickup_without_a_grip_sensor_is_secured_but_unverified) {
  RobotConfig cfg;
  GripperController g(cfg);
  PackageHandler h(cfg, g);
  LineSensor s(cfg);
  EventQueue ev;
  WheelCommand out;
  CHECK(h.startPickup(ev));
  uint8_t r = PKG_RUNNING;
  bool crept = false;
  for (int t = 0; t < 10000 && r == PKG_RUNNING; t += 20) {
    g.update(20);
    r = h.update(s, 20, false, out, ev);
    crept = crept || out.left > 0;
  }
  CHECK_EQ(r, PKG_DONE);
  CHECK(crept);
  CHECK(ev.contains(EV_GRIP_UNVERIFIED));
  CHECK_EQ(h.verification(), GRIP_UNVERIFIED);
  CHECK(g.carrying());
  CHECK(g.isClosedCommanded());
}

TEST(pickup_with_a_sensor_reporting_empty_retries_then_fails) {
  RobotConfig cfg;
  cfg.gripSensorInstalled = true;
  cfg.pickupRetries = 1;
  GripperController g(cfg);
  PackageHandler h(cfg, g);
  LineSensor s(cfg);
  EventQueue ev;
  WheelCommand out;
  h.startPickup(ev);
  uint8_t r = PKG_RUNNING;
  bool reversed = false;
  for (int t = 0; t < 30000 && r == PKG_RUNNING; t += 20) {
    g.update(20);
    r = h.update(s, 20, false, out, ev);
    reversed = reversed || out.left < 0;
  }
  CHECK_EQ(r, PKG_FAILED);
  CHECK_EQ(h.attempt(), 2);
  CHECK(reversed);  // backed off before retrying
  CHECK(ev.contains(EV_GRIP_EMPTY) && ev.contains(EV_PICKUP_FAILED));
  CHECK(!g.carrying());
}

TEST(delivery_releases_only_a_carried_package_and_reports_verification) {
  RobotConfig cfg;
  GripperController g(cfg);
  PackageHandler h(cfg, g);
  LineSensor s(cfg);
  EventQueue ev;
  WheelCommand out;
  CHECK(!h.startDelivery(ev));  // nothing on board
  CHECK(ev.contains(EV_RELEASE_FAILED));
  ev.clear();
  g.setCarrying(true);
  CHECK(h.startDelivery(ev));
  uint8_t r = PKG_RUNNING;
  bool backedOff = false;
  for (int t = 0; t < 20000 && r == PKG_RUNNING; t += 20) {
    g.update(20);
    r = h.update(s, 20, false, out, ev);
    backedOff = backedOff || out.left < 0;
  }
  CHECK_EQ(r, PKG_DONE);
  CHECK(ev.contains(EV_RELEASE_UNVERIFIED));
  CHECK(backedOff);
  CHECK(!g.carrying());
  CHECK(g.isClosedCommanded());  // stowed for travel
}

TEST(handler_abort_never_opens_the_jaws) {
  RobotConfig cfg;
  GripperController g(cfg);
  PackageHandler h(cfg, g);
  EventQueue ev;
  g.setCarrying(true);
  h.startDelivery(ev);
  h.abort();
  CHECK(!g.open());  // release authorisation withdrawn
}

TEST(handler_times_out_a_stuck_phase) {
  RobotConfig cfg;
  cfg.handlingTimeoutMs = 2000;
  GripperController g(cfg);
  PackageHandler h(cfg, g);
  LineSensor s(cfg);
  EventQueue ev;
  WheelCommand out;
  h.startPickup(ev);
  g.freeze();  // the jaws never reach the target
  uint8_t r = PKG_RUNNING;
  for (int t = 0; t < 3000 && r == PKG_RUNNING; t += 20) r = h.update(s, 20, false, out, ev);
  CHECK_EQ(r, PKG_FAILED);
  CHECK(ev.contains(EV_HANDLING_TIMEOUT));
}

// ------------------------------------------------------------------------------- controller: boot & start

TEST(controller_never_moves_after_boot_without_a_start_command) {
  Rig rig;
  rig.button = true;  // held (or wired with the wrong polarity) at power-up
  rig.boot();
  rig.step(5000);
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(!rig.driving());
  rig.button = false;
  rig.step(3000);
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(!rig.driving());
  CHECK(rig.sent("E:BOOT"));
  CHECK(rig.sent("S:IDLE"));
  CHECK(rig.sent("E:ESTOP_UNAVAILABLE"));  // honest about the missing E-stop
  CHECK(rig.robot.gripper().isClosedCommanded());  // holds at power-up
}

TEST(controller_refuses_to_start_until_safe) {
  Rig rig;
  rig.boot();
  rig.step(40);    // the button must be seen released after boot before a press counts
  rig.press(60);   // registered at ≈ 160 ms: only 2 ultrasonic readings so far (3 needed)
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(rig.sent("E:START_REFUSED"));
  rig.echoDead = true;
  rig.step(400);
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(rig.sent("E:SENSOR_FAULT"));
  rig.echoDead = false;
  rig.obstacleMm = 100;
  rig.step(400);
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(!rig.driving());
  rig.obstacleMm = 0;
  rig.step(400);
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
}

TEST(controller_refuses_to_start_with_uncalibrated_line_sensors) {
  Rig rig;
  rig.cfg.blackLeft = rig.cfg.whiteLeft - 10;
  startMission(rig);
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(rig.sent("E:SENSOR_UNCALIBRATED"));
}

// ------------------------------------------------------------------------------- controller: full mission

TEST(controller_runs_the_complete_mission_with_honest_grip_reporting) {
  Rig rig;
  startMission(rig);
  CHECK(rig.stepUntil(MS_COMPLETED, 60000));
  const uint8_t expected[] = {MS_IDLE, MS_NAVIGATING_TO_PICKUP, MS_PICKUP_IN_PROGRESS, MS_PACKAGE_SECURED,
                              MS_NAVIGATING_TO_DELIVERY, MS_DELIVERY_IN_PROGRESS, MS_DELIVERY_CONFIRMED,
                              MS_NAVIGATING_TO_END, MS_COMPLETED};
  CHECK_EQ(rig.states.size(), sizeof(expected));
  for (size_t i = 0; i < rig.states.size() && i < sizeof(expected); ++i) CHECK_EQ(rig.states[i], expected[i]);
  CHECK(rig.sent("E:GRIP_UNVERIFIED"));
  CHECK(rig.sent("E:RELEASE_UNVERIFIED"));
  CHECK(rig.sent("E:JUNCTION"));
  CHECK(rig.sent("E:MARKER"));
  CHECK(rig.sent("S:COMPLETED"));
  CHECK(!rig.robot.gripper().carrying());
  rig.step(3000);
  CHECK(!rig.driving());  // stays stopped at the end
  CHECK_EQ(rig.robot.missionState(), MS_COMPLETED);
}

TEST(controller_turns_left_and_right_at_junctions) {
  Rig rig;
  startMission(rig);
  CHECK(rig.stepUntil(MS_NAVIGATING_TO_DELIVERY, 20000));
  bool pivotLeft = false, pivotRight = false;
  for (int t = 0; t < 20000 && rig.robot.missionState() == MS_NAVIGATING_TO_DELIVERY; t += 20) {
    rig.step(20);
    pivotLeft = pivotLeft || (rig.robot.motors().leftPwm() < 0 && rig.robot.motors().rightPwm() > 0);
    pivotRight = pivotRight || (rig.robot.motors().leftPwm() > 0 && rig.robot.motors().rightPwm() < 0);
  }
  CHECK(pivotLeft && pivotRight);
  CHECK_EQ(rig.robot.missionState(), MS_DELIVERY_IN_PROGRESS);
}

TEST(controller_u_turns_at_an_expected_dead_end) {
  static const RouteStep deadEnd[] = {
      {EXPECT_LINE_END, ACT_UTURN, 300, 20}, {EXPECT_MARKER, ACT_PICKUP, 0, 20},
      {EXPECT_MARKER, ACT_DELIVERY, 0, 20}, {EXPECT_MARKER, ACT_END, 0, 20}};
  Rig rig{RouteTable(deadEnd, 4)};
  startMission(rig);
  bool uturn = false;
  for (int t = 0; t < 10000 && rig.robot.missionState() == MS_NAVIGATING_TO_PICKUP; t += 20) {
    rig.step(20);
    uturn = uturn || rig.robot.navigator().mode() == NAVM_TURN;
  }
  CHECK(rig.sent("E:LINE_END"));
  CHECK(uturn);
  CHECK_EQ(rig.robot.missionState(), MS_PICKUP_IN_PROGRESS);
}

TEST(controller_fails_safely_when_the_expected_junction_never_appears) {
  static const RouteStep shortRoute[] = {
      {EXPECT_JUNCTION, ACT_STRAIGHT, 300, 3}, {EXPECT_MARKER, ACT_PICKUP, 0, 20},
      {EXPECT_MARKER, ACT_DELIVERY, 0, 20}, {EXPECT_MARKER, ACT_END, 0, 20}};
  Rig rig{RouteTable(shortRoute, 4)};
  rig.track.showFeatures = false;
  startMission(rig);
  CHECK(rig.stepUntil(MS_FAILED, 6000));
  CHECK(rig.sent("E:JUNCTION_MISSED"));
  CHECK(!rig.driving());
}

TEST(controller_fails_on_an_unexpected_station_marker) {
  static const RouteStep route[] = {
      {EXPECT_JUNCTION, ACT_STRAIGHT, 300, 20}, {EXPECT_MARKER, ACT_PICKUP, 0, 20},
      {EXPECT_MARKER, ACT_DELIVERY, 0, 20}, {EXPECT_MARKER, ACT_END, 0, 20}};
  Rig rig{RouteTable(route, 4)};
  startMission(rig);
  rig.trackOn = false;
  rig.ldrL = rig.ldrR = EDGE;
  rig.step(400);
  rig.ldrL = rig.ldrR = BLACK;  // a pad where the route expects a crossing bar
  rig.step(1000);
  CHECK_EQ(rig.robot.missionState(), MS_FAILED);
  CHECK(rig.sent("E:ROUTE_MISMATCH"));
}

TEST(controller_fails_when_the_line_is_lost_for_good) {
  Rig rig;
  startMission(rig);
  rig.trackOn = false;
  rig.ldrL = rig.ldrR = WHITE;
  CHECK(rig.stepUntil(MS_FAILED, 8000));
  CHECK(rig.sent("E:LINE_LOST"));
  CHECK(rig.sent("E:LINE_FAILED"));
  CHECK(!rig.driving());
}

// ------------------------------------------------------------------------------- controller: safety priority

TEST(obstacle_stop_overrides_the_line_follower_immediately_and_resumes_only_when_permitted) {
  Rig rig;
  startMission(rig);
  rig.step(600);
  CHECK(rig.driving());
  rig.obstacleMm = 120;
  rig.step(60);  // the next ultrasonic reading
  CHECK(!rig.driving());
  CHECK_EQ(rig.robot.block(), BLOCK_OBSTACLE);
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
  rig.obstacleMm = 180;  // inside the hysteresis band
  rig.step(1000);
  CHECK(!rig.driving());
  rig.obstacleMm = 0;
  rig.step(400);
  CHECK(rig.driving());  // the mission state permits resuming
  rig.obstacleMm = 120;
  rig.step(100);
  rig.press();  // operator stop while held
  rig.obstacleMm = 0;
  rig.step(1000);
  CHECK_EQ(rig.robot.missionState(), MS_ABORTED);
  CHECK(!rig.driving());  // cleared, but an aborted mission never resumes
}

TEST(sensor_fault_blocks_motion_and_pauses_the_mission) {
  Rig rig;
  startMission(rig);
  rig.step(400);
  rig.echoDead = true;
  rig.step(200);
  CHECK_EQ(rig.robot.safetyState(), SAFE_SENSOR_FAULT);
  CHECK(!rig.driving());
  rig.step(3000);
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);  // waiting, not failed
  CHECK(!rig.driving());
  rig.echoDead = false;
  rig.step(400);
  CHECK(rig.driving());
}

TEST(estop_has_priority_latches_and_never_restarts_by_itself) {
  Rig rig;
  rig.cfg.estopInstalled = true;
  startMission(rig);
  CHECK(!rig.sent("E:ESTOP_UNAVAILABLE"));
  rig.step(600);
  CHECK(rig.driving());
  rig.estopClosed = false;  // E-stop pressed
  rig.step(20);
  CHECK(!rig.driving());
  CHECK_EQ(rig.robot.missionState(), MS_ABORTED);
  CHECK(rig.robot.estopLatched());
  CHECK(rig.robot.gripper().frozen());
  rig.press();  // a short press cannot restart while latched
  CHECK(!rig.driving());
  rig.press(3300);  // long press with the circuit still open: no reset
  CHECK(rig.robot.estopLatched());
  rig.estopClosed = true;
  rig.step(500);
  CHECK(rig.robot.estopLatched());  // closing the circuit alone does not reset
  rig.press(3300);
  CHECK(!rig.robot.estopLatched());
  CHECK(rig.sent("E:ESTOP_RESET"));
  rig.step(5000);
  CHECK(!rig.driving());  // reset restarted nothing
  CHECK_EQ(rig.robot.missionState(), MS_ABORTED);
  rig.press();  // explicit new start
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
}

TEST(estop_while_carrying_keeps_the_package_clamped) {
  Rig rig;
  rig.cfg.estopInstalled = true;
  startMission(rig);
  CHECK(rig.stepUntil(MS_NAVIGATING_TO_DELIVERY, 20000));
  rig.step(500);
  uint8_t deg = rig.robot.gripper().servoDeg();
  rig.estopClosed = false;
  rig.step(2000);
  CHECK(rig.robot.gripper().carrying());
  CHECK_EQ(rig.robot.gripper().servoDeg(), deg);
  CHECK(rig.robot.gripper().isClosedCommanded());
}

TEST(operator_stop_while_carrying_keeps_the_grip_and_restart_skips_the_pickup) {
  Rig rig;
  startMission(rig);
  CHECK(rig.stepUntil(MS_NAVIGATING_TO_DELIVERY, 20000));
  rig.step(500);
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_ABORTED);
  CHECK(!rig.driving());
  rig.step(2000);
  CHECK(rig.robot.gripper().carrying());
  CHECK(rig.robot.gripper().isClosedCommanded());
  CHECK_EQ(rig.robot.gripper().servoDeg(), rig.cfg.gripperClosedDeg);
  rig.press();  // operator restarts (robot placed back at the pickup station)
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_DELIVERY);
  CHECK(rig.stepUntil(MS_COMPLETED, 40000));
}

TEST(failed_pickup_is_never_reported_as_a_secured_package) {
  Rig rig;
  rig.cfg.gripSensorInstalled = true;  // and it reads "empty"
  startMission(rig);
  CHECK(rig.stepUntil(MS_FAILED, 40000));
  CHECK(!contains(rig.states, MS_PACKAGE_SECURED));
  CHECK(!contains(rig.states, MS_DELIVERY_CONFIRMED));
  CHECK(rig.sent("E:PICKUP_FAILED"));
  CHECK(!rig.robot.gripper().carrying());
}

TEST(required_grip_verification_without_a_sensor_fails_the_pickup) {
  Rig rig;
  rig.cfg.requireGripVerification = true;
  startMission(rig);
  CHECK(rig.stepUntil(MS_FAILED, 40000));
  CHECK(rig.sent("E:GRIP_UNVERIFIED"));
  CHECK(rig.sent("E:PICKUP_FAILED"));
  CHECK(!contains(rig.states, MS_PACKAGE_SECURED));
}

TEST(delivery_is_not_confirmed_when_the_sensor_still_sees_the_package) {
  Rig rig;
  rig.cfg.gripSensorInstalled = true;
  rig.gripPresent = true;  // the package never leaves the jaws
  startMission(rig);
  CHECK(rig.stepUntil(MS_FAILED, 60000));
  CHECK(rig.sent("E:GRIP_VERIFIED"));
  CHECK(rig.sent("E:RELEASE_FAILED"));
  CHECK(!contains(rig.states, MS_DELIVERY_CONFIRMED));
  CHECK(rig.robot.gripper().carrying());
}

TEST(mission_leg_timeout_fails_the_mission) {
  Rig rig;
  rig.cfg.legTimeoutMs = 3000;
  rig.track.showFeatures = false;
  startMission(rig);
  CHECK(rig.stepUntil(MS_FAILED, 5000));
  CHECK(rig.sent("E:LEG_TIMEOUT"));
}

TEST(serial_commands_start_and_stop_like_the_button) {
  Rig rig;
  rig.boot();
  rig.step(400);
  rig.robot.commandStart();
  rig.step(40);
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
  rig.robot.commandStop();
  rig.step(40);
  CHECK_EQ(rig.robot.missionState(), MS_ABORTED);
  CHECK(rig.sent("E:OPERATOR_STOP"));
}

TEST(telemetry_streams_data_and_heartbeat) {
  Rig rig;
  rig.obstacleMm = 350;
  rig.boot();
  rig.step(1000);
  CHECK(rig.link.out.find("D:750,750,34\n") != std::string::npos);
  CHECK(rig.sent("H"));
  rig.obstacleMm = 0;
  rig.step(500);
  CHECK(rig.link.out.find(",-1\n") != std::string::npos);  // no echo in range
  rig.echoDead = true;
  rig.step(500);
  CHECK(rig.link.out.find(",-2\n") != std::string::npos);  // fault
}

TEST(route_errors_block_every_start) {
  static const RouteStep broken[] = {{EXPECT_MARKER, ACT_END, 0, 0}};
  Rig rig{RouteTable(broken, 1)};
  startMission(rig);
  CHECK(!rig.robot.routeValid());
  CHECK(rig.sent("E:ROUTE_INVALID"));
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
}

// ------------------------------------------------------------------------------- controller: LDR calibration

namespace {
/** Sweeps the LDRs over floor and tape while a calibration capture runs. */
void sweep(Rig &rig) {
  rig.trackOn = false;
  for (int i = 0; i < 3; ++i) {
    rig.ldrL = rig.ldrR = 880;
    rig.step(200);
    rig.ldrL = rig.ldrR = 120;
    rig.step(200);
  }
  rig.ldrL = rig.ldrR = EDGE;
  rig.step(200);
  rig.trackOn = true;
}
}  // namespace

TEST(controller_refuses_to_start_on_placeholder_calibration) {
  Rig rig;
  rig.cfg.ldrCalibrationMeasured = false;  // Config.h as shipped: simulator starting values
  startMission(rig);
  CHECK(rig.sent("E:SENSOR_UNCALIBRATED"));
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(!rig.driving());
}

TEST(controller_calibration_capture_enables_start_and_yields_a_record) {
  Rig rig;
  rig.cfg.ldrCalibrationMeasured = false;
  rig.boot();
  rig.step(400);
  CHECK(rig.robot.startCalibration());
  rig.press();  // a start during the capture is refused
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(rig.sent("E:CALIBRATING"));
  sweep(rig);
  uint8_t rec[CalibrationStore::SIZE];
  CHECK(rig.robot.finishCalibration(rec));
  rig.step(40);  // the event goes out with the next telemetry pump
  CHECK(rig.sent("E:CALIBRATED"));
  RobotConfig loaded;
  CHECK_EQ(CalibrationStore::decode(rec, loaded), CAL_LOAD_OK);
  CHECK(loaded.whiteLeft > 800 && loaded.blackLeft < 200);
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
}

TEST(controller_failed_calibration_capture_changes_nothing) {
  Rig rig;
  rig.cfg.ldrCalibrationMeasured = false;
  rig.boot();
  rig.step(400);
  CHECK(rig.robot.startCalibration());
  rig.step(400);  // sensors never moved: no contrast
  uint8_t rec[CalibrationStore::SIZE];
  CHECK(!rig.robot.finishCalibration(rec));
  rig.step(40);
  CHECK(rig.sent("E:CALIBRATION_FAILED"));
  CHECK(!rig.robot.line().calibrated());
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
}

TEST(controller_never_calibrates_during_a_mission) {
  Rig rig;
  startMission(rig);
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
  CHECK(!rig.robot.startCalibration());
  CHECK(!rig.robot.line().capturing());
  uint8_t rec[CalibrationStore::SIZE];
  CHECK(!rig.robot.finishCalibration(rec));
  CHECK(!rig.robot.forgetCalibration(rec));
  CHECK(rig.robot.line().calibrated());
}

TEST(controller_loads_a_stored_calibration_at_boot) {
  RobotConfig measured;
  measured.whiteLeft = measured.whiteRight = 880;
  measured.blackLeft = measured.blackRight = 120;
  uint8_t rec[CalibrationStore::SIZE];
  CalibrationStore::encode(measured, rec);
  Rig rig;
  rig.cfg.ldrCalibrationMeasured = false;
  CHECK_EQ(rig.robot.loadCalibration(rec), CAL_LOAD_OK);
  startMission(rig);
  CHECK(!rig.sent("E:SENSOR_UNCALIBRATED"));
  CHECK_EQ(rig.cfg.whiteLeft, 880);
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
}

TEST(controller_ignores_a_corrupt_stored_calibration) {
  uint8_t rec[CalibrationStore::SIZE];
  RobotConfig measured;
  CalibrationStore::encode(measured, rec);
  rec[6] ^= 0x40;
  Rig rig;
  rig.cfg.ldrCalibrationMeasured = false;
  CHECK_EQ(rig.robot.loadCalibration(rec), CAL_LOAD_CORRUPT);
  startMission(rig);
  CHECK(rig.sent("E:SENSOR_UNCALIBRATED"));
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
}

TEST(controller_forgetting_the_calibration_blocks_the_next_start) {
  RobotConfig measured;
  uint8_t rec[CalibrationStore::SIZE];
  CalibrationStore::encode(measured, rec);
  Rig rig;
  rig.cfg.ldrCalibrationMeasured = false;
  CHECK_EQ(rig.robot.loadCalibration(rec), CAL_LOAD_OK);
  rig.boot();
  rig.step(400);
  CHECK(rig.robot.forgetCalibration(rec));
  RobotConfig fresh;
  CHECK_EQ(CalibrationStore::decode(rec, fresh), CAL_LOAD_EMPTY);
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(rig.sent("E:SENSOR_UNCALIBRATED"));
}

// ------------------------------------------------------------------------------- E-stop and link budget

TEST(estop_open_at_power_up_latches_before_anything_can_move) {
  Rig rig;
  rig.cfg.estopInstalled = true;
  rig.estopClosed = false;  // pressed, or a broken wire, at power-up
  startMission(rig);
  CHECK(rig.robot.estopLatched());
  CHECK(rig.sent("E:ESTOP"));
  CHECK(rig.sent("E:START_REFUSED"));
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  CHECK(!rig.driving());
  rig.estopClosed = true;
  rig.step(200);
  rig.press();  // closing the circuit is not enough: the latch needs the 3 s reset
  CHECK_EQ(rig.robot.missionState(), MS_IDLE);
  rig.press(3300);
  CHECK(!rig.robot.estopLatched());
  rig.press();
  CHECK_EQ(rig.robot.missionState(), MS_NAVIGATING_TO_PICKUP);
}

TEST(telemetry_fits_the_link_with_two_bytes_per_control_period) {
  // Pessimistic: the loop pumps only 2 bytes once per 20 ms control period (100 B/s; the
  // real loop runs many times per period). A complete mission must not lose a single frame.
  Rig rig;
  rig.pumpBytes = 2;
  startMission(rig);
  CHECK(rig.stepUntil(MS_COMPLETED, 60000));
  rig.step(2000);
  CHECK_EQ(rig.robot.telemetry().droppedPeriodic(), 0);
  CHECK(!rig.sent("E:TLM_OVERFLOW"));
  CHECK(rig.sent("S:COMPLETED"));
  CHECK(rig.robot.telemetry().pending() < 40);  // the queue drains, it does not creep up
}
