// Host tests: Arduino 2 screens, LCD diffing (no flicker), the screen button and labels.
#include <string>
#include <vector>

#include "../test/TestFramework.h"
#include "../arduino2/src/TelemetryDisplay.h"

namespace {
void send(TelemetryModel &m, const std::string &text, uint32_t t) {
  for (char c : text) m.feed((uint8_t)c, t);
}
void send(TelemetryDisplay &d, const std::string &text, uint32_t t) {
  for (char c : text) d.receive((uint8_t)c, t);
}

std::string row(const LcdFrame &f, uint8_t r) {
  char buf[17];
  f.row(r, buf);
  return std::string(buf);
}

std::string screenOf(const TelemetryModel &m, uint8_t screen, uint32_t t, uint8_t r) {
  LcdFrame f;
  ScreenRenderer::render(m, screen, t, f);
  return row(f, r);
}

/** Records LCD calls and keeps a model of the 16x2 character RAM. */
class FakeLcd : public LcdSink {
 public:
  FakeLcd() {
    for (auto &line : ram) line = std::string(16, '?');
  }
  void setCursor(uint8_t col, uint8_t row) {
    ++cursorMoves;
    c_ = col;
    r_ = row;
  }
  void writeChar(char ch) {
    ++writes;
    if (r_ < 2 && c_ < 16) ram[r_][c_] = ch;
    ++c_;
  }
  std::string ram[2];
  int writes = 0;
  int cursorMoves = 0;

 private:
  uint8_t c_ = 0, r_ = 0;
};

std::string pad(const std::string &s) { return s + std::string(16 - s.size(), ' '); }
}  // namespace

// ------------------------------------------------------------------------------- screens

TEST(main_screen_shows_the_state_and_the_link) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  CHECK(screenOf(m, SCR_MAIN, 0, 0) == pad("STATE ?"));
  CHECK(screenOf(m, SCR_MAIN, 0, 1) == pad("WAIT LINK"));
  send(m, "S:NAVIGATING_TO_DELIVERY\n", 100);
  CHECK(screenOf(m, SCR_MAIN, 100, 0) == pad("TO DELIVERY"));
  CHECK(screenOf(m, SCR_MAIN, 100, 1) == pad("LINK OK"));
  m.tick(100 + cfg.linkTimeoutMs + 10400);
  CHECK(screenOf(m, SCR_MAIN, 100 + cfg.linkTimeoutMs + 10400, 0) == pad("STATE ?"));  // never an old state as current
  CHECK(screenOf(m, SCR_MAIN, 100 + cfg.linkTimeoutMs + 10400, 1) == pad("NO LINK 11s"));
}

TEST(sensor_screen_shows_live_values_and_never_stale_ones) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  CHECK(screenOf(m, SCR_SENSORS, 0, 0) == pad("L ----  R ----"));
  CHECK(screenOf(m, SCR_SENSORS, 0, 1) == pad("WAIT LINK"));
  send(m, "D:512,9,34\n", 0);
  CHECK(screenOf(m, SCR_SENSORS, 0, 0) == pad("L  512  R    9"));
  CHECK(screenOf(m, SCR_SENSORS, 0, 1) == pad("DIST  34cm"));
  send(m, "D:1023,0,-1\n", 250);
  CHECK(screenOf(m, SCR_SENSORS, 250, 1) == pad("DIST NO ECHO"));
  send(m, "D:1023,0,-2\n", 500);
  CHECK(screenOf(m, SCR_SENSORS, 500, 1) == pad("DIST FAULT"));
  // Heartbeats only: the link is fine but the readings are old
  send(m, "H\n", 1400);
  CHECK(screenOf(m, SCR_SENSORS, 1500, 0) == pad("L ----  R ----"));
  CHECK(screenOf(m, SCR_SENSORS, 1500, 1) == pad("DATA STALE"));
  m.tick(1400 + cfg.linkTimeoutMs);
  CHECK(screenOf(m, SCR_SENSORS, 1400 + cfg.linkTimeoutMs, 1) == pad("NO LINK 1.5s"));
}

TEST(mission_screen_shows_progress_and_where_a_mission_stopped) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN ?"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == pad("WAIT LINK"));
  send(m, "H\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == pad("WAIT STATE"));
  send(m, "S:IDLE\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN IDLE"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == pad("NO MISSION"));
  send(m, "S:NAVIGATING_TO_PICKUP\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN PICKUP"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == "[P]  C   D   OK ");
  send(m, "S:PICKUP_IN_PROGRESS\nS:PACKAGE_SECURED\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN CARRYING"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == "*P  [C]  D   OK ");
  send(m, "S:NAVIGATING_TO_DELIVERY\nS:DELIVERY_IN_PROGRESS\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == "*P  *C  [D]  OK ");
  send(m, "S:DELIVERY_CONFIRMED\nS:NAVIGATING_TO_END\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN TO END"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == "*P  *C  *D  [OK]");
  send(m, "S:COMPLETED\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN COMPLETED"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == "*P  *C  *D  *OK ");
  send(m, "S:NAVIGATING_TO_PICKUP\nS:PICKUP_IN_PROGRESS\nS:PACKAGE_SECURED\nS:ABORTED\n", 0);
  CHECK(screenOf(m, SCR_MISSION, 0, 0) == pad("MSN ABORTED"));
  CHECK(screenOf(m, SCR_MISSION, 0, 1) == "*P  !C!  D   OK ");
}

TEST(event_screen_shows_the_last_event_its_age_and_marks_safety_events) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  CHECK(screenOf(m, SCR_EVENTS, 0, 1) == pad("NONE YET"));
  send(m, "E:JUNCTION\n", 1000);
  CHECK(screenOf(m, SCR_EVENTS, 1300, 0) == pad("EVENT").replace(12, 4, "0.3s"));
  CHECK(screenOf(m, SCR_EVENTS, 1300, 1) == pad("JUNCTION"));
  send(m, "E:ESTOP\n", 2000);
  CHECK(screenOf(m, SCR_EVENTS, 14000, 0) == pad("!EVENT").replace(13, 3, "12s"));
  CHECK(screenOf(m, SCR_EVENTS, 14000, 1) == pad("E-STOP"));
  send(m, "E:OBSTACLE\nE:PICKUP_FAILED\n", 2000);
  CHECK(screenOf(m, SCR_EVENTS, 2000, 1) == pad("PICKUP FAILED"));
  m.tick(2000 + cfg.linkTimeoutMs);  // link lost: the event may be outdated
  CHECK(screenOf(m, SCR_EVENTS, 2000 + cfg.linkTimeoutMs, 0).substr(0, 10) == "!EVENT OLD");
}

TEST(diagnostics_screen_shows_link_age_and_error_counters) {
  RxConfig cfg;
  TelemetryModel m(cfg);
  CHECK(screenOf(m, SCR_DIAG, 0, 0) == pad("LNK WAIT"));
  CHECK(screenOf(m, SCR_DIAG, 0, 1) == pad("ER  0 OV  0"));
  send(m, "H\nS:FLYING\n", 100);
  CHECK(screenOf(m, SCR_DIAG, 300, 0) == pad("LNK OK   RX0.2s"));
  CHECK(screenOf(m, SCR_DIAG, 300, 1) == pad("ER  1 OV  0 NAME"));
  m.noteOverflow();
  std::string longLine(100, 'A');
  send(m, longLine + "\n", 200);
  CHECK(screenOf(m, SCR_DIAG, 300, 1) == pad("ER  2 OV  1 LONG"));
  m.tick(100 + cfg.linkTimeoutMs);
  CHECK(screenOf(m, SCR_DIAG, 100 + cfg.linkTimeoutMs, 0) == pad("LNK LOST RX1.5s"));
}

TEST(every_screen_fits_the_16x2_lcd_in_every_state) {
  // Render every screen for every state / event / link condition; LcdFrame clips, so check
  // that nothing important was clipped: labels must fit, and rows hold only printable ASCII.
  RxConfig cfg;
  char label[40];
  for (uint8_t i = 0; i < RXS_COUNT; ++i) CHECK(Rx::copyName(RX_STATE_LABELS, i, label, sizeof(label)) <= 16);
  for (uint8_t i = 0; i < RXE_COUNT; ++i) CHECK(Rx::copyName(RX_EVENT_LABELS, i, label, sizeof(label)) <= 16);
  for (uint8_t s = 0; s < RXS_COUNT; ++s) {
    for (uint8_t e = 1; e < RXE_COUNT; ++e) {
      TelemetryModel m(cfg);
      char name[40];
      Rx::copyName(RX_STATE_NAMES, s, name, sizeof(name));
      send(m, std::string("S:") + name + "\n", 0);
      Rx::copyName(RX_EVENT_NAMES, e, name, sizeof(name));
      send(m, std::string("E:") + name + "\nD:1023,1023,500\n", 0);
      for (uint32_t t : {0u, 999999u, 4000000000u}) {
        if (t) m.tick(t);
        for (uint8_t scr = 0; scr < SCR_COUNT; ++scr) {
          LcdFrame f;
          ScreenRenderer::render(m, scr, t, f);
          for (uint8_t r = 0; r < 2; ++r)
            for (uint8_t c = 0; c < 16; ++c) CHECK(f.text[r][c] >= 0x20 && f.text[r][c] <= 0x7E);
        }
      }
    }
  }
}

TEST(age_formatting_covers_every_range) {
  char out[6];
  ScreenRenderer::formatAge(0, out);
  CHECK(std::string(out) == "0.0s");
  ScreenRenderer::formatAge(9999, out);
  CHECK(std::string(out) == "9.9s");
  ScreenRenderer::formatAge(10000, out);
  CHECK(std::string(out) == "10s");
  ScreenRenderer::formatAge(999999, out);
  CHECK(std::string(out) == "999s");
  ScreenRenderer::formatAge(1000000, out);
  CHECK(std::string(out) == ">999s");
}

// ------------------------------------------------------------------------------- LCD writes

TEST(lcd_only_changed_characters_are_written_and_nothing_is_cleared) {
  RxConfig cfg;
  TelemetryDisplay d(cfg);
  FakeLcd lcd;
  d.begin(0);
  send(d, "S:NAVIGATING_TO_PICKUP\n", 0);
  CHECK_EQ(d.update(0, false, lcd), 32);  // first frame: every character once
  CHECK(lcd.ram[0] == pad("TO PICKUP") && lcd.ram[1] == pad("LINK OK"));
  // Same content, many refreshes: no LCD traffic at all (no flicker, no wasted time)
  int before = lcd.writes;
  for (uint32_t t = 200; t <= 2000; t += 200) {
    send(d, "H\n", t);
    d.update(t, false, lcd);
  }
  CHECK_EQ(lcd.writes, before);
  // A state change rewrites only the characters that differ
  send(d, "S:PICKUP_IN_PROGRESS\n", 2100);
  uint8_t written = d.update(2200, false, lcd);
  CHECK(written > 0 && written < 16);
  CHECK(lcd.ram[0] == pad("PICKING UP"));
}

TEST(lcd_refresh_is_rate_limited) {
  RxConfig cfg;
  TelemetryDisplay d(cfg);
  FakeLcd lcd;
  d.begin(0);
  d.update(0, false, lcd);
  int frames = 0;
  for (uint32_t t = 1; t <= 1000; ++t) {
    send(d, "D:" + std::to_string(t % 1000) + ",1,1\n", t);  // data changes every millisecond
    if (d.update(t, false, lcd) > 0) ++frames;
  }
  CHECK(frames <= 1000 / cfg.renderIntervalMs);
}

// ------------------------------------------------------------------------------- screen button

TEST(button_cycles_through_all_screens_and_wraps) {
  RxConfig cfg;
  TelemetryDisplay d(cfg);
  FakeLcd lcd;
  d.begin(0);
  uint32_t t = 0;
  d.update(t, false, lcd);
  std::vector<uint8_t> seen;
  for (int press = 0; press < SCR_COUNT + 1; ++press) {
    for (int i = 0; i < 5; ++i) d.update(t += 10, true, lcd);  // held 50 ms
    for (int i = 0; i < 5; ++i) d.update(t += 10, false, lcd);
    seen.push_back(d.screen());
  }
  CHECK(seen == std::vector<uint8_t>({SCR_SENSORS, SCR_MISSION, SCR_EVENTS, SCR_DIAG, SCR_MAIN, SCR_SENSORS}));
  CHECK(lcd.ram[0] == pad("L ----  R ----"));  // a screen change is drawn at once
}

TEST(button_bounce_counts_as_one_press_and_a_held_button_does_not_repeat) {
  RxConfig cfg;
  TelemetryDisplay d(cfg);
  FakeLcd lcd;
  d.begin(0);
  uint32_t t = 0;
  d.update(t, false, lcd);
  for (int i = 0; i < 6; ++i) d.update(t += 3, i % 2 == 0, lcd);  // contact bounce
  for (int i = 0; i < 300; ++i) d.update(t += 10, true, lcd);  // then held for 3 s
  CHECK_EQ(d.screen(), SCR_SENSORS);
}

TEST(button_held_at_power_up_is_ignored_until_released) {
  RxConfig cfg;
  ScreenButton b(cfg);
  uint32_t t = 0;
  int presses = 0;
  for (int i = 0; i < 100; ++i) presses += b.update(t += 10, true);
  CHECK_EQ(presses, 0);
  for (int i = 0; i < 10; ++i) presses += b.update(t += 10, false);
  for (int i = 0; i < 10; ++i) presses += b.update(t += 10, true);
  CHECK_EQ(presses, 1);
}
