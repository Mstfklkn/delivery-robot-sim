// Ultrasonic classification and obstacle safety, E-stop, button, gripper, telemetry, indicators.
#include <string>
#include "TestFramework.h"
#include "../arduino1/src/ObstacleSafety.h"
#include "../arduino1/src/EmergencyStop.h"
#include "../arduino1/src/GripperController.h"
#include "../arduino1/src/Telemetry.h"
#include "../arduino1/src/StatusIndicator.h"

namespace {

EchoReading at(uint32_t mm, const RobotConfig &cfg) {
  return EchoReading::classify(true, true, EchoReading::widthForMm(mm), cfg);
}

uint8_t feedN(ObstacleSafety &o, const EchoReading &r, int n) {
  uint8_t last = EV_NONE;
  for (int i = 0; i < n; ++i) {
    uint8_t e = o.update(r);
    if (e != EV_NONE) last = e;
  }
  return last;
}

struct StringSink : public ByteSink {
  std::string out;
  void writeByte(uint8_t b) { out.push_back((char)b); }
};

}  // namespace

// ------------------------------------------------------------------------------- ultrasonic

TEST(echo_classification_distinguishes_clear_path_from_a_dead_sensor) {
  RobotConfig cfg;
  EchoReading r = at(500, cfg);
  CHECK_EQ(r.status, ECHO_VALID);
  CHECK_NEAR(r.distanceMm, 500, 1);
  CHECK_EQ(EchoReading::classify(false, false, 0, cfg).status, ECHO_NO_RESPONSE);  // ECHO never rose
  CHECK_EQ(EchoReading::classify(true, false, 20000, cfg).status, ECHO_NONE);       // still high: nothing in range
  CHECK_EQ(at(10, cfg).status, ECHO_INVALID);                                        // blind zone
  CHECK_EQ(at(2500, cfg).status, ECHO_NONE);                                         // beyond the configured range
}

/**
 * Simulated HC-SR04 for the bounded measurement loop: every pin read or clock read costs
 * 4 µs (like digitalRead on a 16 MHz Uno). ECHO rises riseAtUs after the trigger and falls
 * after widthUs; NEVER = does not happen.
 */
namespace {
struct FakeEcho {
  static const uint32_t NEVER = 0xFFFFFFFFUL;
  uint32_t t;
  uint32_t triggerAt = NEVER;
  uint32_t riseAtUs = 450;
  uint32_t widthUs = NEVER;
  bool highBeforeTrigger = false;
  uint32_t reads = 0;
  explicit FakeEcho(uint32_t start = 1000) : t(start) {}
  uint32_t nowUs() {
    ++reads;
    t += 4;
    return t;
  }
  void trigger() {
    t += 12;
    triggerAt = t;
  }
  bool echoHigh() {
    ++reads;
    t += 4;
    if (triggerAt == NEVER) return highBeforeTrigger;
    uint32_t since = t - triggerAt;
    if (riseAtUs == NEVER || since < riseAtUs) return false;
    return widthUs == NEVER || since - riseAtUs < widthUs;
  }
  uint32_t elapsedSinceTrigger() const { return t - triggerAt; }
};

}  // namespace

namespace {
// Worst case the measurement may take: rise timeout + the range window + slack for the reads
uint32_t echoBudgetUs(const RobotConfig &cfg) {
  return cfg.echoRiseTimeoutUs + EchoReading::widthForMm(cfg.maxRangeMm) + 100 + 200;
}
}  // namespace

TEST(echo_measurement_times_a_valid_echo) {
  RobotConfig cfg;
  FakeEcho io;
  io.widthUs = EchoReading::widthForMm(500);
  EchoReading r = EchoReading::measure(io, cfg);
  CHECK_EQ(r.status, ECHO_VALID);
  CHECK_NEAR(r.distanceMm, 500, 3);
}

TEST(echo_measurement_is_bounded_when_the_sensor_is_missing) {
  RobotConfig cfg;
  FakeEcho io;
  io.riseAtUs = FakeEcho::NEVER;  // ECHO wire disconnected: never rises
  EchoReading r = EchoReading::measure(io, cfg);
  CHECK_EQ(r.status, ECHO_NO_RESPONSE);
  CHECK(io.elapsedSinceTrigger() <= (uint32_t)cfg.echoRiseTimeoutUs + 50u);
}

TEST(echo_measurement_is_bounded_when_nothing_reflects) {
  RobotConfig cfg;
  FakeEcho io;
  io.widthUs = 38000;  // HC-SR04 "no echo" pulse, far longer than the range window
  EchoReading r = EchoReading::measure(io, cfg);
  CHECK_EQ(r.status, ECHO_NONE);
  CHECK(io.elapsedSinceTrigger() <= echoBudgetUs(cfg));
}

TEST(echo_measurement_is_bounded_when_echo_is_stuck_high) {
  RobotConfig cfg;
  FakeEcho io;
  io.highBeforeTrigger = true;  // a previous pulse is still running, or ECHO shorted to 5 V
  io.riseAtUs = 0;
  EchoReading r = EchoReading::measure(io, cfg);
  CHECK_EQ(r.status, ECHO_INVALID);  // counted toward SENSOR_FAULT, never "clear"
  CHECK(io.reads < 5);
}

TEST(echo_measurement_survives_the_micros_wraparound) {
  RobotConfig cfg;
  FakeEcho io(0xFFFFFFFFUL - 2000);  // micros() wraps (every ≈ 71.6 min) during the pulse
  io.widthUs = EchoReading::widthForMm(800);
  EchoReading r = EchoReading::measure(io, cfg);
  CHECK_EQ(r.status, ECHO_VALID);
  CHECK_NEAR(r.distanceMm, 800, 3);
  FakeEcho dead(0xFFFFFFFFUL - 1000);
  dead.riseAtUs = FakeEcho::NEVER;
  CHECK_EQ(EchoReading::measure(dead, cfg).status, ECHO_NO_RESPONSE);
  CHECK(dead.elapsedSinceTrigger() <= (uint32_t)cfg.echoRiseTimeoutUs + 50u);
}

TEST(safety_starts_blocked_and_confirms_a_clear_path) {
  RobotConfig cfg;
  ObstacleSafety o(cfg);
  CHECK_EQ(o.state(), SAFE_INITIALIZING);
  CHECK(o.blocking());
  CHECK_EQ(feedN(o, at(800, cfg), 2), EV_NONE);
  CHECK_EQ(feedN(o, at(800, cfg), 1), EV_CLEAR);
  CHECK(!o.blocking());
}

TEST(safety_stops_on_a_single_reading_below_the_threshold) {
  RobotConfig cfg;
  ObstacleSafety o(cfg);
  feedN(o, at(800, cfg), 3);
  CHECK_EQ(o.update(at(140, cfg)), EV_OBSTACLE);
  CHECK_EQ(o.state(), SAFE_OBSTACLE_STOP);
}

TEST(safety_release_needs_hysteresis_and_consecutive_clear_readings) {
  RobotConfig cfg;
  ObstacleSafety o(cfg);
  feedN(o, at(800, cfg), 3);
  o.update(at(140, cfg));
  CHECK_EQ(feedN(o, at(180, cfg), 10), EV_NONE);  // inside the 15–20 cm band: stays stopped
  CHECK_EQ(o.state(), SAFE_OBSTACLE_STOP);
  feedN(o, at(250, cfg), 2);
  o.update(at(180, cfg));  // one reading back in the band restarts the count
  feedN(o, at(250, cfg), 2);
  CHECK_EQ(o.state(), SAFE_OBSTACLE_STOP);
  CHECK_EQ(o.update(at(250, cfg)), EV_CLEAR);
}

TEST(safety_no_echo_counts_as_clear_but_never_while_stopped_by_invalid_data) {
  RobotConfig cfg;
  ObstacleSafety o(cfg);
  EchoReading none = EchoReading::classify(true, false, 20000, cfg);
  CHECK_EQ(feedN(o, none, 3), EV_CLEAR);
  o.update(at(100, cfg));
  EchoReading invalid = at(10, cfg);
  o.update(invalid);  // one invalid reading: no release, not yet a fault
  CHECK_EQ(o.state(), SAFE_OBSTACLE_STOP);
}

TEST(safety_sensor_timeouts_and_invalid_readings_fail_safe) {
  RobotConfig cfg;
  ObstacleSafety o(cfg);
  feedN(o, at(800, cfg), 3);
  EchoReading dead = EchoReading::classify(false, false, 0, cfg);
  CHECK_EQ(o.update(dead), EV_NONE);
  CHECK_EQ(o.update(dead), EV_SENSOR_FAULT);  // 2 consecutive failures
  CHECK(o.blocking());
  CHECK_EQ(o.update(at(100, cfg)), EV_NONE);  // an obstacle does not hide the fault
  CHECK_EQ(o.state(), SAFE_SENSOR_FAULT);
  CHECK_EQ(feedN(o, at(800, cfg), 3), EV_SENSOR_OK);
  CHECK(!o.blocking());
  feedN(o, at(10, cfg), 2);  // invalid (blind zone) readings also count
  CHECK_EQ(o.state(), SAFE_SENSOR_FAULT);
}

TEST(safety_filtered_distance_is_the_median_of_three) {
  RobotConfig cfg;
  ObstacleSafety o(cfg);
  o.update(at(500, cfg));
  o.update(at(1500, cfg));  // spike
  o.update(at(520, cfg));
  CHECK_NEAR(o.filteredMm(), 520, 2);
}

// ------------------------------------------------------------------------------- E-stop

TEST(estop_is_unavailable_until_installed) {
  RobotConfig cfg;
  EmergencyStop e(cfg);
  CHECK(!e.available());
  CHECK_EQ(e.update(false), EV_NONE);  // nothing wired: never pretends to latch
  CHECK(!e.latched());
}

TEST(estop_latches_and_resets_only_with_the_circuit_closed) {
  RobotConfig cfg;
  cfg.estopInstalled = true;
  EmergencyStop e(cfg);
  CHECK_EQ(e.update(true), EV_NONE);
  CHECK_EQ(e.update(false), EV_ESTOP);
  CHECK(e.latched());
  CHECK_EQ(e.requestReset(), EV_NONE);  // still pressed / wire broken
  CHECK_EQ(e.update(true), EV_NONE);
  CHECK(e.latched());  // closing the circuit alone does not release it
  CHECK_EQ(e.requestReset(), EV_ESTOP_RESET);
  CHECK(!e.latched());
}

// ------------------------------------------------------------------------------- button

TEST(button_held_at_boot_never_counts_and_presses_are_debounced) {
  Button b;
  uint32_t t = 0;
  uint8_t ev = BTN_NONE;
  for (; t < 500; t += 10) ev |= b.update(true, t);  // pressed since power-up
  for (; t < 600; t += 10) ev |= b.update(false, t);
  CHECK_EQ(ev, BTN_NONE);
  CHECK(b.armed());
  ev = BTN_NONE;
  for (int i = 0; i < 4; ++i, t += 5) ev |= b.update(i % 2 == 0, t);  // contact bounce
  for (; t < 800; t += 10) ev |= b.update(false, t);
  CHECK_EQ(ev, BTN_NONE);
  for (; t < 900; t += 10) b.update(true, t);
  for (; t < 1000; t += 10) ev |= b.update(false, t);
  CHECK_EQ(ev, BTN_SHORT);
}

TEST(button_long_press_fires_once_and_suppresses_the_short_press) {
  Button b;
  uint32_t t = 0;
  for (; t < 100; t += 10) b.update(false, t);
  int longs = 0, shorts = 0;
  for (; t < 3500; t += 10) {
    uint8_t e = b.update(true, t);
    longs += e == BTN_LONG;
  }
  for (; t < 3600; t += 10) shorts += b.update(false, t) == BTN_SHORT;
  CHECK_EQ(longs, 1);
  CHECK_EQ(shorts, 0);
}

// ------------------------------------------------------------------------------- gripper

TEST(gripper_moves_gradually_and_settles) {
  RobotConfig cfg;  // boot closed at 90, 90°/s, settle 250 ms
  GripperController g(cfg);
  CHECK_EQ(g.servoDeg(), 90);
  CHECK(g.open());
  g.update(100);
  CHECK_EQ(g.servoDeg(), 81);
  CHECK(!g.commandReached());
  for (int t = 0; t < 800; t += 20) g.update(20);
  CHECK(g.commandReached());
  CHECK(!g.servoSettled());  // commanded, but the real servo still needs time
  for (int t = 0; t < 300; t += 20) g.update(20);
  CHECK(g.servoSettled());
  CHECK_EQ(g.servoDeg(), 25);
}

TEST(gripper_refuses_to_release_a_carried_package_unless_delivering) {
  RobotConfig cfg;
  GripperController g(cfg);
  g.setCarrying(true);
  CHECK(!g.open());
  CHECK(g.isClosedCommanded());
  g.authorizeRelease(true);
  CHECK(g.open());
  g.setCarrying(false);  // release authorisation ends with the delivery
  g.setCarrying(true);
  g.close();
  CHECK(!g.open());
}

TEST(gripper_freeze_stops_movement_and_keeps_the_grip) {
  RobotConfig cfg;
  GripperController g(cfg);
  g.open();
  g.update(200);
  uint8_t deg = g.servoDeg();
  g.freeze();
  for (int t = 0; t < 1000; t += 20) g.update(20);
  CHECK_EQ(g.servoDeg(), deg);
  CHECK(!g.close());  // locked while frozen
  g.unfreeze();
  CHECK(g.close());
}

TEST(gripper_verification_is_explicit_about_missing_feedback) {
  RobotConfig cfg;
  GripperController g(cfg);
  CHECK_EQ(g.verify(true), GRIP_UNVERIFIED);  // no sensor: cannot know
  cfg.gripSensorInstalled = true;
  CHECK_EQ(g.verify(true), GRIP_VERIFIED_PRESENT);
  CHECK_EQ(g.verify(false), GRIP_VERIFIED_ABSENT);
}

// ------------------------------------------------------------------------------- telemetry

TEST(telemetry_frames_follow_the_protocol) {
  RobotConfig cfg;
  Telemetry t(cfg);
  StringSink sink;
  t.sendState(MS_NAVIGATING_TO_PICKUP);
  t.sendEvent(EV_OBSTACLE);
  t.schedule(250, 512, 498, 34);
  t.schedule(500, 100, 900, -1);
  for (int i = 0; i < 100; ++i) t.pump(sink, 2);
  CHECK(sink.out == "S:NAVIGATING_TO_PICKUP\nE:OBSTACLE\nD:512,498,34\nD:100,900,-1\nH\n");
}

TEST(telemetry_is_metered_and_keeps_room_for_state_and_event_frames) {
  RobotConfig cfg;
  Telemetry t(cfg);
  StringSink sink;
  t.pump(sink, 2);
  CHECK(sink.out.empty());
  for (uint32_t ms = 250; ms < 250 * 40; ms += 250) t.schedule(ms, 1000, 1000, 199);  // nothing drained
  CHECK(t.droppedPeriodic() > 0);
  CHECK(t.freeBytes() >= Telemetry::PERIODIC_RESERVE);
  t.sendState(MS_ABORTED);  // still fits
  t.pump(sink, 3);
  CHECK_EQ(sink.out.size(), 3u);  // at most the byte budget per call
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out.find("S:ABORTED\n") != std::string::npos);
}

TEST(telemetry_reports_an_overflow_of_priority_frames) {
  RobotConfig cfg;
  Telemetry t(cfg);
  StringSink sink;
  for (int i = 0; i < 20; ++i) t.sendEvent(EV_SENSOR_UNCALIBRATED);  // more than the buffer holds
  while (t.pending() > 0) t.pump(sink, 16);
  t.pump(sink, 16);
  while (t.pending() > 0) t.pump(sink, 16);
  CHECK(sink.out.find("E:TLM_OVERFLOW\n") != std::string::npos);
}

TEST(telemetry_repeats_the_current_state_for_a_receiver_that_joins_late) {
  // Backward compatible: the repeat is the ordinary S:<STATE> frame, nothing new on the wire
  RobotConfig cfg;
  Telemetry t(cfg);
  StringSink sink;
  t.sendState(MS_NAVIGATING_TO_PICKUP);  // a change: sent at once, restarts the repeat timer
  const uint32_t period = cfg.stateRefreshMs;
  for (uint32_t ms = 20; ms + 20 <= period; ms += 20) t.refreshState(ms, MS_NAVIGATING_TO_PICKUP);
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out == "S:NAVIGATING_TO_PICKUP\n");  // no repeat before the period
  t.refreshState(cfg.stateRefreshMs, MS_NAVIGATING_TO_PICKUP);
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out == "S:NAVIGATING_TO_PICKUP\nS:NAVIGATING_TO_PICKUP\n");
  // A change in between restarts the period: a change at about 3500 ms (1500 ms after the
  // repeat) pushes the next repeat to about 5500 ms instead of 4000 ms. sendState() has no clock:
  // it uses the previous control tick (3480 ms), so the repeat is due from 5480 ms.
  sink.out.clear();
  for (uint32_t ms = cfg.stateRefreshMs + 20; ms < 3500; ms += 20) t.refreshState(ms, MS_NAVIGATING_TO_PICKUP);
  t.sendState(MS_PICKUP_IN_PROGRESS);
  for (uint32_t ms = 3500; ms < 5480; ms += 20) t.refreshState(ms, MS_PICKUP_IN_PROGRESS);
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out == "S:PICKUP_IN_PROGRESS\n");  // no repeat at 4000 ms
  t.refreshState(5480, MS_PICKUP_IN_PROGRESS);
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out == "S:PICKUP_IN_PROGRESS\nS:PICKUP_IN_PROGRESS\n");
}

TEST(telemetry_a_state_repeat_that_did_not_fit_is_retried_without_waiting_a_full_period) {
  RobotConfig cfg;
  Telemetry t(cfg);
  StringSink sink;
  for (int i = 0; i < 8; ++i) t.sendEvent(EV_OBSTACLE);  // 88 bytes queued: below the periodic reserve
  t.refreshState(cfg.stateRefreshMs, MS_IDLE);            // due, but no room: dropped
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out.find("S:IDLE") == std::string::npos);
  CHECK(sink.out.find("E:OBSTACLE") != std::string::npos);
  t.refreshState(cfg.stateRefreshMs + 20, MS_IDLE);  // room again: sent on the next tick
  while (t.pending() > 0) t.pump(sink, 8);
  CHECK(sink.out.find("S:IDLE\n") != std::string::npos);
}

TEST(telemetry_state_repeat_is_periodic_traffic_and_can_be_disabled) {
  RobotConfig cfg;
  Telemetry t(cfg);
  StringSink sink;
  // Never drained: the repeat must not eat the room kept for state / event frames
  for (uint32_t ms = 0; ms < 60000; ms += 250) {
    t.schedule(ms, 1000, 1000, 199);
    t.refreshState(ms, MS_IDLE);
  }
  CHECK(t.freeBytes() >= Telemetry::PERIODIC_RESERVE);
  RobotConfig off;
  off.stateRefreshMs = 0;
  Telemetry quiet(off);
  for (uint32_t ms = 0; ms < 20000; ms += 100) quiet.refreshState(ms, MS_IDLE);
  CHECK_EQ(quiet.pending(), 0);
}

TEST(telemetry_formats_integers) {
  char buf[16];
  uint8_t n = Telemetry::appendInt(buf, 0, -2);
  buf[n] = 0;
  CHECK(std::string(buf) == "-2");
  n = Telemetry::appendInt(buf, 0, 1023);
  buf[n] = 0;
  CHECK(std::string(buf) == "1023");
  n = Telemetry::appendInt(buf, 0, 0);
  buf[n] = 0;
  CHECK(std::string(buf) == "0");
}

// ------------------------------------------------------------------------------- indicators

TEST(indicator_patterns_and_non_blocking_beeps) {
  CHECK(StatusIndicator::led(LED_RUNNING, 123));
  CHECK(StatusIndicator::led(LED_READY, 100) && !StatusIndicator::led(LED_READY, 600));
  CHECK(StatusIndicator::led(LED_ESTOP, 10) && !StatusIndicator::led(LED_ESTOP, 60));
  CHECK(!StatusIndicator::led(LED_OFF, 0));
  StatusIndicator s;
  s.beep(2, 100, 1000);
  CHECK(s.buzzer(1050));
  CHECK(!s.buzzer(1150));
  CHECK(s.buzzer(1250));
  CHECK(!s.buzzer(1400));
  CHECK(!s.buzzer(5000));
}

TEST(names_come_from_the_flash_tables) {
  char buf[28];
  Names::copy(MISSION_STATE_NAMES, MS_DELIVERY_CONFIRMED, buf, sizeof(buf));
  CHECK(std::string(buf) == "DELIVERY_CONFIRMED");
  Names::copy(EVENT_NAMES, EV_SENSOR_UNCALIBRATED, buf, sizeof(buf));
  CHECK(std::string(buf) == "SENSOR_UNCALIBRATED");
  Names::copy(MISSION_STATE_NAMES, MS_NAVIGATING_TO_DELIVERY, buf, 8);  // truncated safely
  CHECK(std::string(buf) == "NAVIGAT");
}
