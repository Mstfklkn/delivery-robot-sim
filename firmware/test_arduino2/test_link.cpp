// Host tests: the Arduino 1 → Arduino 2 link end to end. The real Arduino 1 Telemetry (the
// code that runs on the robot) produces the bytes; they cross a 9600-baud wire model into a
// receive ring buffer that Arduino 2 drains in its loop. SoftwareSerial's _SS_MAX_RX_BUFF is 64,
// but one slot always stays empty (head == tail means empty), so it holds 63 bytes.
// Both firmwares are compiled into this one binary, which also proves their names never clash.
#include <deque>
#include <string>

#include "../test/TestFramework.h"
#include "../arduino1/src/Telemetry.h"
#include "../arduino2/src/TelemetryDisplay.h"

namespace {

/** Arduino 1's SoftwareSerial TX onto the wire. */
class WireSink : public ByteSink {
 public:
  void writeByte(uint8_t b) { wire.push_back(b); }
  std::deque<uint8_t> wire;
};

/**
 * One millisecond = about one byte at 9600 baud (10 bits per byte → 1.04 ms). Arduino 1 runs
 * its 20 ms control period and pumps telemetry like RobotController + the sketch do; Arduino 2
 * drains its receive buffer every `pollMs` (its loop period).
 */
struct LinkRig {
  RobotConfig a1cfg;
  Telemetry a1;
  WireSink tx;
  RxConfig a2cfg;
  TelemetryDisplay a2;
  std::deque<uint8_t> rxBuffer;
  static const size_t RX_CAPACITY = 63;
  bool overflowFlag = false;
  uint32_t now = 0;
  uint32_t pollMs = 5;
  bool wireConnected = true;
  uint8_t state = MS_IDLE;
  int16_t ldrL = 500, ldrR = 520, dist = 42;
  uint32_t corruptEvery = 0;  // flip one bit in every Nth byte on the wire (0 = clean)
  uint32_t bytesOnWire = 0;
  uint16_t a2Overflows = 0;

  LinkRig() : a1(a1cfg), a2(a2cfg) {
    a1.reset(0);
    a2.begin(0);
  }

  void setState(uint8_t s) {
    state = s;
    a1.sendState(s);
  }

  void step(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      if (now % 20 == 0) {  // Arduino 1 control period: periodic frames
        a1.schedule(now, ldrL, ldrR, dist);
        a1.refreshState(now, state);
      }
      a1.pump(tx, 1);  // the wire carries ≈ one byte per millisecond
      while (!tx.wire.empty()) {
        uint8_t b = tx.wire.front();
        tx.wire.pop_front();
        ++bytesOnWire;
        if (corruptEvery && bytesOnWire % corruptEvery == 0) b ^= (uint8_t)(1u << (bytesOnWire % 8));
        if (!wireConnected) continue;
        if (rxBuffer.size() >= RX_CAPACITY) overflowFlag = true;  // SoftwareSerial drops the byte
        else rxBuffer.push_back(b);
      }
      if (now % pollMs == 0) poll();
    }
  }

  /** Arduino 2 loop(): bounded drain, overflow check, update. */
  void poll() {
    uint8_t budget = a2cfg.maxBytesPerLoop;
    while (budget > 0 && !rxBuffer.empty()) {
      a2.receive(rxBuffer.front(), now);
      rxBuffer.pop_front();
      --budget;
    }
    if (overflowFlag) {
      overflowFlag = false;
      ++a2Overflows;
      a2.receiveOverflow();
    }
    class NullLcd : public LcdSink {
     public:
      void setCursor(uint8_t, uint8_t) {}
      void writeChar(char) {}
    } lcd;
    a2.update(now, false, lcd);
  }

  const TelemetryModel &m() const { return a2.model(); }
};

}  // namespace

TEST(link_every_arduino1_state_and_event_arrives_with_the_same_meaning) {
  for (uint8_t s = 0; s < MS_COUNT; ++s) {
    LinkRig rig;
    rig.setState(s);
    rig.step(100);
    CHECK(rig.m().stateKnown());
    CHECK_EQ(rig.m().state(), s);
  }
  for (uint8_t e = 0; e < EV_COUNT; ++e) {
    LinkRig rig;
    rig.a1.sendEvent(e);
    rig.step(100);
    CHECK(rig.m().haveEvent());
    CHECK_EQ(rig.m().event(), e);
  }
  CHECK_EQ((int)MS_COUNT, (int)RXS_COUNT);
  CHECK_EQ((int)EV_COUNT, (int)RXE_COUNT);
}

TEST(link_streams_live_sensor_values_at_the_configured_rate) {
  LinkRig rig;
  rig.step(300);
  CHECK_EQ(rig.m().link(), RXL_OK);
  CHECK(rig.m().dataLive(rig.now));
  CHECK_EQ(rig.m().left(), 500);
  CHECK_EQ(rig.m().distanceCm(), 42);
  rig.ldrL = 77;
  rig.dist = -1;
  rig.step(rig.a1cfg.dataIntervalMs + 40);  // next D: frame + its transmission time
  CHECK_EQ(rig.m().left(), 77);
  CHECK_EQ(rig.m().distanceCm(), -1);
  rig.step(10000);
  CHECK(rig.m().dataLive(rig.now));
  CHECK_EQ(rig.m().errors(), 0);
  CHECK_EQ(rig.m().linkLosses(), 0);
}

TEST(link_full_mission_traffic_never_overflows_the_receiver) {
  // A whole mission's state and event frames on top of the periodic traffic. Bursts arrive at
  // the wire rate (≈ 960 B/s), so the 63-byte buffer lasts ≥ 65 ms. Arduino 2's slowest loop
  // pass is a full LCD redraw (32 characters ≈ 7 ms with LiquidCrystal); poll every 50 ms here.
  LinkRig rig;
  rig.pollMs = 50;
  const uint8_t states[] = {MS_NAVIGATING_TO_PICKUP, MS_PICKUP_IN_PROGRESS, MS_PACKAGE_SECURED, MS_NAVIGATING_TO_DELIVERY,
                            MS_DELIVERY_IN_PROGRESS, MS_DELIVERY_CONFIRMED, MS_NAVIGATING_TO_END, MS_COMPLETED};
  for (uint8_t s : states) {
    rig.a1.sendEvent(EV_JUNCTION);
    rig.a1.sendEvent(EV_OBSTACLE);
    rig.a1.sendEvent(EV_CLEAR);
    rig.setState(s);
    rig.step(700);
    CHECK_EQ(rig.m().state(), s);
  }
  CHECK_EQ(rig.a2Overflows, 0);
  CHECK_EQ(rig.m().errors(), 0);
  CHECK_EQ(rig.a1.droppedPeriodic(), 0);
  CHECK_EQ(rig.m().reachedPhase(), RXM_COMPLETED);
}

TEST(link_a_starved_receiver_reports_the_overflow_and_resynchronises) {
  LinkRig rig;
  // Arduino 1 averages ≈ 80 B/s (D: 4/s, H 2/s, S: repeat); a loop stalled for 2 s lets
  // ≈ 160 bytes arrive between drains, far more than the 64-byte buffer holds.
  rig.pollMs = 2000;
  rig.setState(MS_NAVIGATING_TO_DELIVERY);
  rig.step(4000);
  CHECK(rig.a2Overflows > 0);
  CHECK(rig.m().overflows() > 0);
  rig.pollMs = 5;  // the loop recovers
  rig.step(3000);
  CHECK_EQ(rig.m().link(), RXL_OK);
  CHECK(rig.m().stateKnown());  // the 2 s S: repeat restores the state
  CHECK_EQ(rig.m().state(), MS_NAVIGATING_TO_DELIVERY);
  CHECK(rig.m().dataLive(rig.now));
}

TEST(link_cut_shows_no_link_and_reconnect_restores_everything_without_a_state_change) {
  LinkRig rig;
  rig.setState(MS_NAVIGATING_TO_DELIVERY);
  rig.step(1000);
  CHECK_EQ(rig.m().link(), RXL_OK);
  rig.wireConnected = false;  // wire pulled
  rig.step(rig.a2cfg.linkTimeoutMs + 100);
  CHECK_EQ(rig.m().link(), RXL_LOST);
  CHECK(!rig.m().stateKnown());
  CHECK(!rig.m().dataLive(rig.now));
  LcdFrame f;
  ScreenRenderer::render(rig.m(), SCR_MAIN, rig.now, f);
  char row1[17];
  f.row(1, row1);
  CHECK(std::string(row1).substr(0, 7) == "NO LINK");
  rig.wireConnected = true;  // reconnected; the robot never changed state
  rig.step(600);
  CHECK_EQ(rig.m().link(), RXL_OK);
  CHECK(rig.m().dataLive(rig.now));
  rig.step(rig.a1cfg.stateRefreshMs);
  CHECK(rig.m().stateKnown());  // learnt from the periodic S: repeat, not from a change
  CHECK_EQ(rig.m().state(), MS_NAVIGATING_TO_DELIVERY);
  CHECK_EQ(rig.m().linkLosses(), 1);
}

TEST(link_receiver_started_mid_stream_synchronises_on_the_next_line) {
  LinkRig rig;
  rig.setState(MS_PICKUP_IN_PROGRESS);
  rig.step(2000);
  // A fresh Arduino 2 (reset / powered later) joins in the middle of a frame
  rig.a2.begin(rig.now);
  rig.rxBuffer.clear();
  rig.step(3);
  rig.step(rig.a1cfg.stateRefreshMs + 100);
  CHECK_EQ(rig.m().link(), RXL_OK);
  CHECK(rig.m().stateKnown());
  CHECK_EQ(rig.m().state(), MS_PICKUP_IN_PROGRESS);
  CHECK(rig.m().errors() <= 1);  // at most the one partial line it joined in
}

TEST(link_noise_on_the_wire_is_counted_never_displayed_and_never_locks_up) {
  LinkRig rig;
  rig.corruptEvery = 37;  // ~3 % of the bytes have a flipped bit
  rig.setState(MS_NAVIGATING_TO_DELIVERY);
  for (int i = 0; i < 30; ++i) {
    rig.ldrL = (int16_t)(100 + i);
    rig.step(1000);
    // The protocol has no checksum: a flipped bit inside a digit can still form a valid number
    // ('5' → '7'), so a value may be wrong — but it is always in range and well-formed, and a
    // name is never mistaken for another (no two names are one bit apart)
    CHECK(rig.m().left() >= 0 && rig.m().left() <= 1023);
    if (rig.m().stateKnown()) CHECK_EQ(rig.m().state(), MS_NAVIGATING_TO_DELIVERY);
  }
  CHECK(rig.m().errors() > 0);
  CHECK(rig.m().validFrames() > 100);
  rig.corruptEvery = 0;  // clean again: everything recovers by itself
  rig.step(3000);
  CHECK_EQ(rig.m().link(), RXL_OK);
  CHECK(rig.m().stateKnown());
  CHECK_EQ(rig.m().state(), MS_NAVIGATING_TO_DELIVERY);
  CHECK_EQ(rig.m().left(), 129);
}
