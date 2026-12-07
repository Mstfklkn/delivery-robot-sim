// Host tests: Arduino 2 line assembly, frame parsing and the telemetry model (link, staleness).
#include <string>

#include "../test/TestFramework.h"
#include "../arduino2/src/TelemetryModel.h"

namespace {
/** Feeds a whole string to the model at time t. */
void send(TelemetryModel &m, const std::string &text, uint32_t t) {
  for (char c : text) m.feed((uint8_t)c, t);
}

uint8_t parse(const char *line, RxFrame &f) {
  RxConfig cfg;
  return FrameParser::parse(line, (uint8_t)strlen(line), cfg, f);
}
}  // namespace

// ------------------------------------------------------------------------------- frame parsing

TEST(parser_accepts_a_valid_state_frame) {
  RxFrame f;
  CHECK_EQ(parse("S:NAVIGATING_TO_DELIVERY", f), RXP_OK);
  CHECK_EQ(f.type, RXF_STATE);
  CHECK_EQ(f.index, RXS_NAVIGATING_TO_DELIVERY);
  CHECK_EQ(parse("S:IDLE", f), RXP_OK);
  CHECK_EQ(f.index, RXS_IDLE);
  CHECK_EQ(parse("S:ABORTED", f), RXP_OK);
  CHECK_EQ(f.index, RXS_ABORTED);
}

TEST(parser_accepts_a_valid_event_frame) {
  RxFrame f;
  CHECK_EQ(parse("E:OBSTACLE", f), RXP_OK);
  CHECK_EQ(f.type, RXF_EVENT);
  CHECK_EQ(f.index, RXE_OBSTACLE);
  CHECK_EQ(parse("E:CALIBRATION_FAILED", f), RXP_OK);
  CHECK_EQ(f.index, RXE_CALIBRATION_FAILED);
}

TEST(parser_accepts_a_valid_sensor_frame_with_every_distance_code) {
  RxFrame f;
  CHECK_EQ(parse("D:512,498,34", f), RXP_OK);
  CHECK_EQ(f.type, RXF_DATA);
  CHECK_EQ(f.left, 512);
  CHECK_EQ(f.right, 498);
  CHECK_EQ(f.distanceCm, 34);
  CHECK_EQ(parse("D:0,1023,-1", f), RXP_OK);  // no echo in range
  CHECK_EQ(f.distanceCm, -1);
  CHECK_EQ(parse("D:1023,0,-2", f), RXP_OK);  // fault
  CHECK_EQ(f.distanceCm, -2);
  CHECK_EQ(parse("D:0,0,500", f), RXP_OK);
}

TEST(parser_accepts_the_heartbeat) {
  RxFrame f;
  CHECK_EQ(parse("H", f), RXP_OK);
  CHECK_EQ(f.type, RXF_HEARTBEAT);
}

TEST(parser_rejects_malformed_frames) {
  RxFrame f;
  const char *bad[] = {"S:", "E:", "S:idle", "S:IDLE ", "S IDLE", "SIDLE", "HH", "H:", "D:", "D:1,2", "D:1,2,", "D:,2,3",
                       "D:1,,3", "D:1,2,3,4", "D:1,2,3x", "D:a,b,c", "D:1 ,2,3", "D:--1,2,3", "D:-,2,3", "D:123456,2,3", "S"};
  for (const char *line : bad) {
    uint8_t r = parse(line, f);
    CHECK_EQ(r, RXP_MALFORMED);
    CHECK_EQ(f.type, RXF_NONE);
    if (r != RXP_MALFORMED) std::printf("      (line \"%s\")\n", line);
  }
}

TEST(parser_rejects_missing_fields_and_out_of_range_values) {
  RxFrame f;
  CHECK_EQ(parse("D:512,498", f), RXP_MALFORMED);  // a missing field
  CHECK_EQ(parse("D:1024,0,10", f), RXP_OUT_OF_RANGE);
  CHECK_EQ(parse("D:0,-1,10", f), RXP_OUT_OF_RANGE);
  CHECK_EQ(parse("D:0,0,-3", f), RXP_OUT_OF_RANGE);
  CHECK_EQ(parse("D:0,0,501", f), RXP_OUT_OF_RANGE);
  CHECK_EQ(f.type, RXF_NONE);
}

TEST(parser_rejects_unknown_types_and_names) {
  RxFrame f;
  CHECK_EQ(parse("X:HELLO", f), RXP_UNKNOWN_TYPE);
  CHECK_EQ(parse("Q", f), RXP_UNKNOWN_TYPE);
  CHECK_EQ(parse("hello world", f), RXP_UNKNOWN_TYPE);
  CHECK_EQ(parse("S:FLYING", f), RXP_UNKNOWN_NAME);
  CHECK_EQ(parse("E:OBSTACLES", f), RXP_UNKNOWN_NAME);  // a prefix match is not enough
  CHECK_EQ(parse("E:OBSTACL", f), RXP_UNKNOWN_NAME);
  CHECK_EQ(f.type, RXF_NONE);
}

// ------------------------------------------------------------------------------- line assembly

TEST(assembler_splits_lines_and_tolerates_crlf) {
  LineAssembler a;
  const char *text = "H\r\nE:CLEAR\n";
  int ready = 0;
  for (const char *p = text; *p; ++p) {
    if (a.feed((uint8_t)*p) == LineAssembler::LINE_READY) {
      ++ready;
      CHECK(std::string(a.line()) == (ready == 1 ? "H" : "E:CLEAR"));
    }
  }
  CHECK_EQ(ready, 2);
  CHECK_EQ(a.feed('\n'), LineAssembler::NONE);  // empty lines are ignored
}

TEST(assembler_drops_an_over_long_line_up_to_its_newline_and_recovers) {
  LineAssembler a;
  for (int i = 0; i < 500; ++i) CHECK_EQ(a.feed('A'), LineAssembler::NONE);  // no newline for 500 bytes
  CHECK_EQ(a.feed('\n'), LineAssembler::LINE_REJECTED);
  CHECK_EQ(a.rejection(), RXP_TOO_LONG);
  const char *next = "S:IDLE\n";
  LineAssembler::Status s = LineAssembler::NONE;
  for (const char *p = next; *p; ++p) s = a.feed((uint8_t)*p);
  CHECK_EQ(s, LineAssembler::LINE_READY);
  CHECK(std::string(a.line()) == "S:IDLE");
  // Exactly MAX_LINE characters is still a line; one more is not
  std::string limit(LineAssembler::MAX_LINE, 'Z');
  for (char c : limit) a.feed((uint8_t)c);
  CHECK_EQ(a.feed('\n'), LineAssembler::LINE_READY);
  for (char c : limit + "Z") a.feed((uint8_t)c);
  CHECK_EQ(a.feed('\n'), LineAssembler::LINE_REJECTED);
}

TEST(assembler_rejects_lines_with_control_or_non_ascii_bytes) {
  LineAssembler a;
  const uint8_t noisy[] = {'S', ':', 0xFF, 'I', 'D', 'L', 'E'};
  for (uint8_t b : noisy) a.feed(b);
  CHECK_EQ(a.feed('\n'), LineAssembler::LINE_REJECTED);
  CHECK_EQ(a.rejection(), RXP_BAD_BYTE);
  a.feed('H');
  CHECK_EQ(a.feed('\n'), LineAssembler::LINE_READY);
}

// ------------------------------------------------------------------------------- model

TEST(model_applies_state_event_and_sensor_frames) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  CHECK_EQ(m.link(), RXL_WAITING);
  CHECK(!m.stateKnown());
  send(m, "S:PICKUP_IN_PROGRESS\nE:GRIP_UNVERIFIED\nD:700,120,25\n", 100);
  CHECK_EQ(m.link(), RXL_OK);
  CHECK(m.stateKnown());
  CHECK_EQ(m.state(), RXS_PICKUP_IN_PROGRESS);
  CHECK(m.haveEvent());
  CHECK_EQ(m.event(), RXE_GRIP_UNVERIFIED);
  CHECK(m.dataLive(100));
  CHECK_EQ(m.left(), 700);
  CHECK_EQ(m.right(), 120);
  CHECK_EQ(m.distanceCm(), 25);
  CHECK_EQ(m.validFrames(), 3);
  CHECK_EQ(m.errors(), 0);
}

TEST(model_bad_frames_change_nothing_and_never_count_as_link_activity) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:DELIVERY_IN_PROGRESS\nD:10,20,30\n", 0);
  send(m, "S:FLYING\nD:10,20\nD:2000,0,0\nX:1\n", 100);
  std::string longLine(200, 'D');
  send(m, longLine + "\n", 100);
  CHECK_EQ(m.state(), RXS_DELIVERY_IN_PROGRESS);
  CHECK_EQ(m.left(), 10);
  CHECK_EQ(m.distanceCm(), 30);
  CHECK_EQ(m.errors(), 5);
  CHECK_EQ(m.lastError(), RXP_TOO_LONG);
  // Garbage every 100 ms for 2 s does not keep the link alive
  for (uint32_t t = 200; t <= 2000; t += 100) {
    send(m, "GARBAGE\n", t);
    m.tick(t);
  }
  CHECK_EQ(m.link(), RXL_LOST);
}

TEST(model_heartbeat_timeout_marks_the_link_lost_and_hides_old_values) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:NAVIGATING_TO_DELIVERY\nD:400,600,80\n", 1000);
  for (uint32_t t = 1000; t <= 1000u + cfg.linkTimeoutMs; t += 500) {
    send(m, "H\n", t);  // heartbeats keep the link up...
    m.tick(t);
  }
  CHECK_EQ(m.link(), RXL_OK);
  CHECK(!m.dataLive(1000 + cfg.linkTimeoutMs));  // ...but D: stopped: the readings are stale
  CHECK(m.haveData());
  uint32_t last = 1000 + cfg.linkTimeoutMs;  // the last heartbeat
  m.tick(last + cfg.linkTimeoutMs - 1);
  CHECK_EQ(m.link(), RXL_OK);
  m.tick(last + cfg.linkTimeoutMs);
  CHECK_EQ(m.link(), RXL_LOST);
  CHECK_EQ(m.linkLosses(), 1);
  CHECK(!m.stateKnown());  // the robot may have changed state meanwhile
  CHECK(!m.dataLive(last + cfg.linkTimeoutMs));
}

TEST(model_link_recovers_by_itself_and_waits_for_a_fresh_state) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:NAVIGATING_TO_PICKUP\n", 0);
  m.tick(5000);
  CHECK_EQ(m.link(), RXL_LOST);
  send(m, "H\n", 6000);  // first frame after the loss
  CHECK_EQ(m.link(), RXL_OK);
  CHECK(!m.stateKnown());  // a heartbeat says nothing about the state
  send(m, "D:300,310,40\n", 6100);
  CHECK(m.dataLive(6100));  // fresh data is shown at once
  send(m, "S:NAVIGATING_TO_DELIVERY\n", 6200);
  CHECK(m.stateKnown());
  CHECK_EQ(m.state(), RXS_NAVIGATING_TO_DELIVERY);
}

TEST(model_rapid_consecutive_frames_are_all_applied_in_order) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  std::string burst;
  for (int i = 0; i < 200; ++i) {
    burst += "D:" + std::to_string(i) + "," + std::to_string(1023 - i) + "," + std::to_string(i % 400) + "\n";
    if (i % 10 == 0) burst += "H\n";
  }
  burst += "E:MARKER\nS:DELIVERY_CONFIRMED\n";
  send(m, burst, 42);  // all in the same millisecond, back to back, no gaps
  CHECK_EQ(m.validFrames(), 200 + 20 + 2);
  CHECK_EQ(m.errors(), 0);
  CHECK_EQ(m.left(), 199);
  CHECK_EQ(m.right(), 1023 - 199);
  CHECK_EQ(m.event(), RXE_MARKER);
  CHECK_EQ(m.state(), RXS_DELIVERY_CONFIRMED);
}

TEST(model_buffer_overflow_discards_the_partial_line) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:IDL", 0);
  m.noteOverflow();  // bytes were lost between "S:IDL" and what follows
  send(m, "E:OBSTACLE\n", 0);
  CHECK_EQ(m.overflows(), 1);
  CHECK_EQ(m.event(), RXE_OBSTACLE);  // not glued onto the broken line
  CHECK_EQ(m.errors(), 0);
}

TEST(model_a_possibly_lost_state_change_makes_the_state_unknown_until_the_next_s_frame) {
  // The link stays OK in all three cases, but an S: change may have been lost: the display
  // must not keep showing the previous state as current
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:NAVIGATING_TO_PICKUP\n", 0);
  CHECK(m.stateKnown());
  send(m, "S:PICKUP_IN_PROGRES#\n", 10);  // a corrupted line (could have been the change)
  CHECK_EQ(m.link(), RXL_OK);
  CHECK(!m.stateKnown());
  send(m, "S:PICKUP_IN_PROGRESS\n", 20);
  CHECK(m.stateKnown());
  m.noteOverflow();  // bytes were lost
  CHECK(!m.stateKnown());
  send(m, "S:PICKUP_IN_PROGRESS\n", 30);
  send(m, "E:TLM_OVERFLOW\n", 40);  // Arduino 1 itself dropped a priority frame
  CHECK(!m.stateKnown());
  send(m, "H\nD:1,2,3\nE:CLEAR\n", 50);  // other frames do not restore it
  CHECK(!m.stateKnown());
  send(m, "S:PACKAGE_SECURED\n", 60);
  CHECK(m.stateKnown());
  CHECK_EQ(m.state(), RXS_PACKAGE_SECURED);
}

TEST(model_progress_after_a_reconnect_starts_from_what_is_known) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:NAVIGATING_TO_PICKUP\nS:PICKUP_IN_PROGRESS\nS:PACKAGE_SECURED\nS:NAVIGATING_TO_DELIVERY\n", 0);
  CHECK_EQ(m.reachedPhase(), RXM_CARRYING);
  m.tick(5000);  // link lost; meanwhile another mission may have run and failed
  send(m, "S:FAILED\n", 6000);
  CHECK_EQ(m.reachedPhase(), RXM_IDLE);  // unknown: no stale "stopped at CARRYING" marker
}

TEST(model_tracks_mission_progress_and_where_it_stopped) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  send(m, "S:IDLE\nS:NAVIGATING_TO_PICKUP\nS:PICKUP_IN_PROGRESS\nS:PACKAGE_SECURED\nS:NAVIGATING_TO_DELIVERY\n", 0);
  CHECK_EQ(m.reachedPhase(), RXM_CARRYING);
  send(m, "S:ABORTED\n", 10);
  CHECK_EQ(m.reachedPhase(), RXM_CARRYING);  // kept: shows where the mission stopped
  send(m, "S:NAVIGATING_TO_PICKUP\n", 20);  // a new mission
  CHECK_EQ(m.reachedPhase(), RXM_PICKUP);
  send(m, "S:PICKUP_IN_PROGRESS\nS:PACKAGE_SECURED\nS:NAVIGATING_TO_DELIVERY\nS:DELIVERY_IN_PROGRESS\n", 30);
  send(m, "S:DELIVERY_CONFIRMED\nS:NAVIGATING_TO_END\nS:COMPLETED\n", 40);
  CHECK_EQ(m.reachedPhase(), RXM_COMPLETED);
  send(m, "S:IDLE\n", 50);
  CHECK_EQ(m.reachedPhase(), RXM_IDLE);
}

TEST(model_timing_survives_the_millis_wraparound) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  uint32_t t = 0xFFFFFF00u;
  m.reset(t);
  send(m, "H\nD:1,2,3\n", t);
  m.tick(t + 1000);  // wraps past zero
  CHECK_EQ(m.link(), RXL_OK);
  CHECK(!m.dataLive(t + 1000));
  m.tick(t + cfg.linkTimeoutMs);
  CHECK_EQ(m.link(), RXL_LOST);
}
