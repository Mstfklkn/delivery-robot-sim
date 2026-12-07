// Motor control, line sensing, line following, junction detection and maneuvers.
#include "TestFramework.h"
#include "../arduino1/src/MotorController.h"
#include "../arduino1/src/LineFollower.h"
#include "../arduino1/src/JunctionDetector.h"
#include "../arduino1/src/Maneuver.h"

namespace {

const int16_t WHITE = 920;
const int16_t BLACK = 90;
const int16_t EDGE = 750;  // line edge in the sensor's view: visible, not black

void runMotor(MotorController &m, int ms) {
  for (int t = 0; t < ms; t += 20) m.update(20);
}

void feed(LineSensor &s, int16_t l, int16_t r, int samples = 5) {
  for (int i = 0; i < samples; ++i) s.update(l, r);
}

}  // namespace

// ------------------------------------------------------------------------------- motors

TEST(motor_direction_mapping_matches_the_l293d_wiring) {
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(200, -200));
  runMotor(m, 1000);
  DriverOutput o = m.output();
  CHECK(o.in1 && !o.in2);  // left forward: IN1 HIGH, IN2 LOW
  CHECK(!o.in3 && o.in4);  // right reverse: IN3 LOW, IN4 HIGH
  CHECK_EQ(o.en1, 200);
  CHECK_EQ(o.en2, 200);
  cfg.invertLeft = true;  // a motor wired the other way round
  o = m.output();
  CHECK(!o.in1 && o.in2);
}

TEST(motor_idle_output_is_all_low) {
  DriverOutput o = MotorController::idle();
  CHECK(!o.in1 && !o.in2 && !o.in3 && !o.in4);
  CHECK_EQ(o.en1, 0);
  CHECK_EQ(o.en2, 0);
}

TEST(motor_speed_limits_trim_and_deadband) {
  RobotConfig cfg;
  cfg.maxPwm = 200;
  cfg.trimRightPct = 90;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(400, 400));
  runMotor(m, 2000);
  CHECK_EQ(m.leftPwm(), 200);   // clamped to maxPwm
  CHECK_EQ(m.rightPwm(), 180);  // trimmed 90 %
  m.setTarget(Fw::cmd(20, -20));  // inside the dead band
  runMotor(m, 2000);
  CHECK_EQ(m.leftPwm(), 0);
  CHECK_EQ(m.rightPwm(), 0);
}

TEST(motor_acceleration_is_rate_limited) {
  RobotConfig cfg;  // 1200 PWM/s up
  MotorController m(cfg);
  m.setTarget(Fw::cmd(240, 240));
  m.update(20);
  CHECK_EQ(m.leftPwm(), 24);  // 1200 × 0.02
  runMotor(m, 100);
  CHECK_EQ(m.leftPwm(), 144);
  runMotor(m, 200);
  CHECK_EQ(m.leftPwm(), 240);
  m.setTarget(Fw::cmd(0, 0));  // 2400 PWM/s down
  m.update(20);
  CHECK_EQ(m.leftPwm(), 192);
}

TEST(motor_direction_change_passes_through_zero_with_a_pause) {
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(150, 150));
  runMotor(m, 1000);
  m.setTarget(Fw::cmd(-150, -150));
  bool sawZero = false;
  int zeroMs = 0;
  for (int t = 0; t < 1000; t += 20) {
    int16_t before = m.leftPwm();
    m.update(20);
    CHECK(!(before > 0 && m.leftPwm() < 0));  // never jumps across zero
    if (m.leftPwm() == 0) {
      sawZero = true;
      zeroMs += 20;
    }
  }
  CHECK(sawZero);
  CHECK(zeroMs >= (int)cfg.reverseDwellMs);
  CHECK_EQ(m.leftPwm(), -150);
}

TEST(motor_reversal_after_an_immediate_stop_still_waits_at_zero) {
  // A safety stop zeroes the output at once, but the motor is still coasting: a following
  // command in the OTHER direction must wait reverseDwellMs at zero like a ramped reversal.
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(200, 200));
  runMotor(m, 1000);
  m.stopNow();
  m.setTarget(Fw::cmd(-150, -150));
  int zeroMs = 0;
  for (int t = 0; t < 1000 && m.leftPwm() >= 0; t += 20) {
    m.update(20);
    if (m.leftPwm() == 0) zeroMs += 20;
  }
  CHECK(zeroMs >= (int)cfg.reverseDwellMs);
  CHECK(m.leftPwm() < 0);
  CHECK(m.rightPwm() < 0);
}

TEST(motor_restart_in_the_same_direction_after_a_stop_is_not_delayed) {
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(200, 200));
  runMotor(m, 1000);
  m.stopNow();
  m.setTarget(Fw::cmd(200, 200));
  m.update(20);
  CHECK(m.leftPwm() > 0);
}

namespace {
/** Drives forward, then pivots; returns the ms the reversing wheel spends at zero output. */
int pivotZeroMs(int16_t left, int16_t right, bool leftReverses, bool &otherKeptDriving) {
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(150, 150));
  runMotor(m, 1000);
  m.setTarget(Fw::cmd(left, right));
  int zeroMs = 0;
  otherKeptDriving = true;
  for (int t = 0; t < 1000; t += 20) {
    m.update(20);
    int16_t rev = leftReverses ? m.leftPwm() : m.rightPwm();
    int16_t other = leftReverses ? m.rightPwm() : m.leftPwm();
    if (rev == 0) zeroMs += 20;
    if (other <= 0) otherKeptDriving = false;
  }
  CHECK_EQ(m.leftPwm(), left);
  CHECK_EQ(m.rightPwm(), right);
  return zeroMs;
}
}  // namespace

TEST(motor_reversal_dwell_applies_per_wheel_during_a_pivot) {
  // Forward → pivot: only the reversing wheel waits at zero; the other one keeps driving
  RobotConfig cfg;
  bool otherDriving = false;
  CHECK(pivotZeroMs(-110, 110, true, otherDriving) >= (int)cfg.reverseDwellMs);  // pivot left
  CHECK(otherDriving);
  CHECK(pivotZeroMs(110, -110, false, otherDriving) >= (int)cfg.reverseDwellMs);  // pivot right
  CHECK(otherDriving);
}

TEST(motor_reversal_after_a_long_safety_block_is_not_delayed_again) {
  // A safety block calls stopNow() every control period: that time at zero counts as dwell
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(200, 200));
  runMotor(m, 1000);
  for (int i = 0; i < 25; ++i) {
    m.stopNow();
    m.update(20);
  }
  m.setTarget(Fw::cmd(-150, -150));
  m.update(20);
  CHECK(m.leftPwm() < 0);
}

TEST(motor_stop_now_is_immediate) {
  RobotConfig cfg;
  MotorController m(cfg);
  m.setTarget(Fw::cmd(255, 255));
  runMotor(m, 1000);
  m.stopNow();
  CHECK_EQ(m.leftPwm(), 0);
  CHECK(!m.moving());
  CHECK_EQ(m.output().en1, 0);
}

// ------------------------------------------------------------------------------- line sensor

TEST(line_sensor_darkness_and_black_hysteresis) {
  RobotConfig cfg;
  LineSensor s(cfg);
  feed(s, WHITE, BLACK);
  CHECK_NEAR(s.darkness(0), 0.0, 0.01);
  CHECK_NEAR(s.darkness(1), 1.0, 0.01);
  CHECK(!s.black(0) && s.black(1));
  // 0.5 darkness is between blackOff (0.45) and blackOn (0.55): keeps the previous state
  int16_t mid = (int16_t)(WHITE - 0.5 * (WHITE - BLACK));
  feed(s, mid, mid, 20);
  CHECK(!s.black(0));
  CHECK(s.black(1));
  CHECK(s.calibrationPlausible());
  CHECK(!s.calibrated());  // Phase 6 fix: the simulator placeholder values never count as calibrated
}

TEST(line_sensor_works_with_an_inverted_divider) {
  RobotConfig cfg;
  cfg.whiteLeft = cfg.whiteRight = 100;  // white reads LOW on this wiring
  cfg.blackLeft = cfg.blackRight = 900;
  LineSensor s(cfg);
  feed(s, 100, 900);
  CHECK(!s.black(0));
  CHECK(s.black(1));
}

TEST(line_sensor_flags_an_uncalibrated_setup_and_captures_a_calibration) {
  RobotConfig cfg;
  cfg.whiteLeft = 500;
  cfg.blackLeft = 450;
  LineSensor s(cfg);
  CHECK(!s.calibrated());
  s.startCapture();
  feed(s, 880, 870, 10);
  feed(s, 120, 140, 10);
  CHECK(s.finishCapture());
  CHECK(s.calibrated());
  CHECK(cfg.whiteLeft > 800 && cfg.blackLeft < 200);
  feed(s, 600, 600, 20);  // let the filter settle first
  s.startCapture();
  feed(s, 600, 600, 10);  // no contrast: refused, calibration kept
  CHECK(!s.finishCapture());
  CHECK(cfg.whiteLeft > 800);
}

TEST(line_sensor_filters_noise) {
  RobotConfig cfg;
  LineSensor s(cfg);
  feed(s, WHITE, WHITE, 10);
  s.update(BLACK, WHITE);  // one noisy sample
  CHECK(s.filtered(0) > BLACK);
  CHECK(s.raw(0) == BLACK);
}

// ------------------------------------------------------------------------------- line follower

TEST(follower_both_white_with_line_between_sensors_drives_straight) {
  RobotConfig cfg;
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, EDGE, EDGE);
  WheelCommand c = f.update(s, 20, ev);
  CHECK_EQ(c.left, cfg.basePwm);
  CHECK_EQ(c.right, cfg.basePwm);
}

TEST(follower_both_black_drives_straight_across_a_bar) {
  RobotConfig cfg;
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, BLACK, BLACK);
  WheelCommand c = f.update(s, 20, ev);
  CHECK_EQ(c.left, c.right);
}

TEST(follower_steers_toward_the_black_sensor) {
  RobotConfig cfg;
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, BLACK, WHITE);
  WheelCommand c = f.update(s, 20, ev);
  CHECK(c.right > c.left);  // line on the left: turn left
  CHECK(c.right - cfg.basePwm <= cfg.maxCorrectionPwm);
  LineFollower g(cfg);
  g.start();
  feed(s, WHITE, BLACK);
  c = g.update(s, 20, ev);
  CHECK(c.left > c.right);
}

TEST(follower_pid_integral_is_bounded_and_unwinds_and_restart_clears_it) {
  RobotConfig cfg;
  cfg.kp = 0.0f;
  cfg.kd = 0.0f;
  cfg.ki = 100.0f;  // integral only, so its contribution is visible in the correction
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, BLACK, WHITE);  // constant error: line under the left sensor
  for (int i = 0; i < 200; ++i) f.update(s, 20, ev);  // 4 s: far past the integral limit
  CHECK(s.error() > 0);
  // Anti-windup: the integral term stops at ki * integralLimit (below the correction clamp)
  CHECK_NEAR(f.lastCorrection(), cfg.ki * cfg.integralLimit, 0.01f);
  CHECK(cfg.ki * cfg.integralLimit < (float)cfg.maxCorrectionPwm);
  // The opposite error unwinds the clamped integral at once (no stored wind-up beyond the limit)
  feed(s, WHITE, BLACK);
  f.update(s, 20, ev);
  CHECK(f.lastCorrection() < cfg.ki * cfg.integralLimit);
  // stop()/start() clears the integral: the first new step carries only one sample of it
  f.stop();
  f.start();
  feed(s, BLACK, WHITE);
  f.update(s, 20, ev);
  CHECK(f.lastCorrection() > 0);
  CHECK(f.lastCorrection() <= cfg.ki * s.error() * 0.02f + 0.01f);
}

TEST(follower_pid_derivative_needs_a_previous_sample_and_the_correction_is_clamped) {
  RobotConfig cfg;
  cfg.kp = 0.0f;
  cfg.ki = 0.0f;
  cfg.kd = 1.0f;
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, BLACK, WHITE);
  f.update(s, 20, ev);
  CHECK_NEAR(f.lastCorrection(), 0.0f, 1e-6f);  // no derivative kick on the first sample
  f.update(s, 20, ev);
  CHECK_NEAR(f.lastCorrection(), 0.0f, 1e-6f);  // constant error: zero derivative
  // A huge gain saturates at maxCorrectionPwm in both directions
  RobotConfig hot;
  hot.kp = 100000.0f;
  LineFollower g(hot);
  LineSensor t(hot);
  g.start();
  feed(t, BLACK, WHITE);
  WheelCommand c = g.update(t, 20, ev);
  CHECK_NEAR(g.lastCorrection(), (float)hot.maxCorrectionPwm, 1e-3f);
  CHECK_EQ(c.left, hot.basePwm - hot.maxCorrectionPwm);
  CHECK_EQ(c.right, hot.basePwm + hot.maxCorrectionPwm);
  LineFollower h(hot);
  h.start();
  feed(t, WHITE, BLACK);
  h.update(t, 20, ev);
  CHECK_NEAR(h.lastCorrection(), -(float)hot.maxCorrectionPwm, 1e-3f);
}

TEST(follower_detects_line_loss_searches_and_recovers) {
  RobotConfig cfg;
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, WHITE, BLACK);
  f.update(s, 20, ev);  // line last seen on the right
  feed(s, WHITE, WHITE);
  WheelCommand c = Fw::stop();
  for (int t = 0; t < (int)cfg.lineLossMs - 40; t += 20) c = f.update(s, 20, ev);
  CHECK_EQ(f.status(), FOLLOW_FOLLOWING);  // short gaps are bridged
  CHECK_EQ(c.left, cfg.basePwm);
  for (int t = 0; t < 60; t += 20) c = f.update(s, 20, ev);
  CHECK_EQ(f.status(), FOLLOW_SEARCHING);
  CHECK(ev.contains(EV_LINE_LOST));
  CHECK(c.left > 0 && c.right < 0);  // pivots right, toward where it was last seen
  feed(s, EDGE, WHITE);
  f.update(s, 20, ev);
  CHECK_EQ(f.status(), FOLLOW_FOLLOWING);
  CHECK(ev.contains(EV_LINE_FOUND));
}

TEST(follower_gives_up_after_the_search_timeout_and_stops) {
  RobotConfig cfg;
  LineSensor s(cfg);
  LineFollower f(cfg);
  EventQueue ev;
  f.start();
  feed(s, WHITE, WHITE);
  WheelCommand c = Fw::cmd(1, 1);
  for (int t = 0; t < (int)(cfg.lineLossMs + cfg.searchTimeoutMs + 100); t += 20) c = f.update(s, 20, ev);
  CHECK_EQ(f.status(), FOLLOW_FAILED);
  CHECK(ev.contains(EV_LINE_FAILED));
  CHECK(Fw::isStop(c));
  CHECK(Fw::isStop(f.update(s, 20, ev)));
}

// ------------------------------------------------------------------------------- junctions

namespace {
uint8_t pattern(JunctionDetector &d, LineSensor &s, int16_t l, int16_t r, int ms) {
  uint8_t found = EV_NONE;
  for (int t = 0; t < ms; t += 20) {
    s.update(l, r);
    uint8_t e = d.update(s, 20);
    if (e != EV_NONE) found = e;
  }
  return found;
}
}  // namespace

TEST(detector_reports_a_bar_as_a_junction_once) {
  RobotConfig cfg;
  LineSensor s(cfg);
  JunctionDetector d(cfg);
  pattern(d, s, EDGE, EDGE, 300);  // arm
  CHECK(d.armed());
  pattern(d, s, BLACK, BLACK, 120);
  CHECK_EQ(pattern(d, s, EDGE, EDGE, 100), EV_JUNCTION);
  CHECK_EQ(pattern(d, s, EDGE, EDGE, 100), EV_NONE);  // not reported twice
  pattern(d, s, BLACK, BLACK, 120);  // a second bar too soon (spacing): ignored
  CHECK_EQ(pattern(d, s, EDGE, EDGE, 100), EV_NONE);
}

TEST(detector_reports_a_station_marker_after_the_dwell_time) {
  RobotConfig cfg;
  LineSensor s(cfg);
  JunctionDetector d(cfg);
  pattern(d, s, EDGE, EDGE, 300);
  CHECK_EQ(pattern(d, s, BLACK, BLACK, 500), EV_NONE);
  CHECK_EQ(pattern(d, s, BLACK, BLACK, 200), EV_MARKER);
  CHECK_EQ(pattern(d, s, BLACK, BLACK, 600), EV_NONE);  // the same pad is not a second marker
  CHECK_EQ(pattern(d, s, EDGE, EDGE, 200), EV_NONE);   // and leaving it is not a junction
}

TEST(detector_ignores_broad_black_that_is_neither_bar_nor_marker) {
  RobotConfig cfg;
  LineSensor s(cfg);
  JunctionDetector d(cfg);
  pattern(d, s, EDGE, EDGE, 300);
  pattern(d, s, BLACK, BLACK, 420);  // longer than a bar, shorter than a marker
  CHECK_EQ(pattern(d, s, EDGE, EDGE, 200), EV_NONE);
}

TEST(detector_bridges_short_flicker_and_ignores_a_region_present_at_reset) {
  RobotConfig cfg;
  LineSensor s(cfg);
  JunctionDetector d(cfg);
  pattern(d, s, BLACK, BLACK, 200);  // already on a pad when detection starts
  d.reset();
  CHECK_EQ(pattern(d, s, BLACK, BLACK, 800), EV_NONE);
  CHECK_EQ(pattern(d, s, EDGE, EDGE, 300), EV_NONE);
  CHECK(d.armed());
  // A marker with a 20 ms white flicker in the middle is still one marker
  pattern(d, s, BLACK, BLACK, 300);
  pattern(d, s, EDGE, EDGE, 20);
  CHECK_EQ(pattern(d, s, BLACK, BLACK, 400), EV_MARKER);
}

TEST(detector_reports_one_sided_deviations_without_events) {
  RobotConfig cfg;
  LineSensor s(cfg);
  JunctionDetector d(cfg);
  CHECK_EQ(pattern(d, s, BLACK, WHITE, 200), EV_NONE);
  CHECK_EQ(d.deviation(), DEV_LEFT);
  CHECK_EQ(pattern(d, s, WHITE, BLACK, 200), EV_NONE);
  CHECK_EQ(d.deviation(), DEV_RIGHT);
}

// ------------------------------------------------------------------------------- maneuvers

TEST(pivot_ends_on_the_new_line_after_the_minimum_time) {
  RobotConfig cfg;
  LineSensor s(cfg);
  Maneuver m;
  WheelCommand out;
  m.pivot(1, 110, 500, 1600);
  feed(s, BLACK, BLACK);  // still on the old line: ignored before the minimum time
  for (int t = 0; t < 480; t += 20) CHECK_EQ(m.update(s, 20, out), MAN_RUNNING);
  CHECK(out.left < 0 && out.right > 0);  // left pivot
  feed(s, WHITE, WHITE);
  for (int t = 0; t < 200; t += 20) CHECK_EQ(m.update(s, 20, out), MAN_RUNNING);
  feed(s, BLACK, WHITE);  // leading (left) sensor crosses the new line
  CHECK_EQ(m.update(s, 20, out), MAN_RUNNING);
  feed(s, WHITE, EDGE);  // line now between the sensors
  CHECK_EQ(m.update(s, 20, out), MAN_DONE);
  CHECK(!m.active());
}

TEST(pivot_fails_when_no_line_is_found_in_time) {
  RobotConfig cfg;
  LineSensor s(cfg);
  Maneuver m;
  WheelCommand out;
  m.pivot(-1, 110, 500, 1600);
  feed(s, WHITE, WHITE);
  uint8_t r = MAN_RUNNING;
  for (int t = 0; t < 1700 && r == MAN_RUNNING; t += 20) r = m.update(s, 20, out);
  CHECK_EQ(r, MAN_FAILED);
  CHECK(Fw::isStop(out));
}

TEST(timed_drive_runs_for_its_duration) {
  RobotConfig cfg;
  LineSensor s(cfg);
  Maneuver m;
  WheelCommand out;
  m.drive(-90, -90, 100);
  CHECK_EQ(m.update(s, 60, out), MAN_RUNNING);
  CHECK_EQ(out.left, -90);
  CHECK_EQ(m.update(s, 60, out), MAN_DONE);
}
