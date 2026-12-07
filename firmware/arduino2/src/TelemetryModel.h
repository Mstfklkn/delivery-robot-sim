// ADR-1 Arduino 2 firmware — what the display knows about the robot, and how fresh it is.
//
// Link:   WAITING until the first valid frame, OK while valid frames keep arriving, LOST after
//         linkTimeoutMs without one (Arduino 1 sends H every 500 ms and D: every 250 ms). Only
//         complete, valid frames count: noise on the line cannot keep a dead link "OK". The
//         first valid frame after a loss brings the link back to OK by itself.
// Values: the robot state is "known" only after an S: frame received on the current link
//         session (Arduino 1 repeats S: every 2 s), so a reconnect never shows an old state as
//         current. Sensor values are live only while the link is OK and the last D: frame is
//         younger than dataStaleMs — never are old readings shown as new.
#ifndef ADR2_TELEMETRY_MODEL_H
#define ADR2_TELEMETRY_MODEL_H

#include "FrameParser.h"

enum RxLinkStatus { RXL_WAITING = 0, RXL_OK, RXL_LOST };

/** Mission progress as shown on the Mission screen. */
enum RxMissionPhase { RXM_IDLE = 0, RXM_PICKUP, RXM_CARRYING, RXM_DELIVERY, RXM_RETURNING, RXM_COMPLETED, RXM_FAILED, RXM_ABORTED };

class TelemetryModel {
 public:
  explicit TelemetryModel(const RxConfig &cfg) : cfg_(cfg) { reset(0); }

  void reset(uint32_t nowMs) {
    asm_.reset();
    link_ = RXL_WAITING;
    lastValidMs_ = lastDataMs_ = lastEventMs_ = nowMs;
    stateKnown_ = false;
    state_ = RXS_IDLE;
    haveData_ = false;
    left_ = right_ = 0;
    distanceCm_ = -2;
    event_ = RXE_NONE;
    haveEvent_ = false;
    reached_ = RXM_IDLE;
    validFrames_ = 0;
    errors_ = 0;
    overflows_ = 0;
    lastError_ = RXP_OK;
    linkLosses_ = 0;
  }

  /** One received byte. */
  void feed(uint8_t b, uint32_t nowMs) {
    LineAssembler::Status s = asm_.feed(b);
    if (s == LineAssembler::LINE_REJECTED) {
      fail(asm_.rejection());
      stateKnown_ = false;  // the rejected line may have been an S: change
    } else if (s == LineAssembler::LINE_READY) {
      RxFrame f;
      uint8_t r = FrameParser::parse(asm_.line(), asm_.length(), cfg_, f);
      if (r == RXP_OK) {
        apply(f, nowMs);
      } else {
        fail(r);
        stateKnown_ = false;  // the rejected line may have been an S: change
      }
    }
  }

  /** The receive buffer overflowed: bytes were lost, the line being assembled is unreliable. */
  void noteOverflow() {
    ++overflows_;
    asm_.reset();
    stateKnown_ = false;  // the lost bytes may have held an S: change
  }

  /** Advances the timeouts; call every loop pass. */
  void tick(uint32_t nowMs) {
    if (link_ == RXL_OK && Rx::elapsed(nowMs, lastValidMs_, cfg_.linkTimeoutMs)) {
      link_ = RXL_LOST;
      ++linkLosses_;
      stateKnown_ = false;  // Arduino 1 may change state while we cannot hear it
    }
  }

  uint8_t link() const { return link_; }
  bool stateKnown() const { return stateKnown_ && link_ == RXL_OK; }
  uint8_t state() const { return state_; }  // last state received (check stateKnown())
  bool dataLive(uint32_t nowMs) const { return haveData_ && link_ == RXL_OK && !Rx::elapsed(nowMs, lastDataMs_, cfg_.dataStaleMs); }
  bool haveData() const { return haveData_; }
  int16_t left() const { return left_; }
  int16_t right() const { return right_; }
  int16_t distanceCm() const { return distanceCm_; }
  bool haveEvent() const { return haveEvent_; }
  uint8_t event() const { return event_; }
  uint32_t eventAgeMs(uint32_t nowMs) const { return Rx::age(nowMs, lastEventMs_); }
  uint32_t rxAgeMs(uint32_t nowMs) const { return Rx::age(nowMs, lastValidMs_); }
  uint32_t dataAgeMs(uint32_t nowMs) const { return Rx::age(nowMs, lastDataMs_); }
  uint16_t validFrames() const { return validFrames_; }
  uint16_t errors() const { return errors_; }
  uint16_t overflows() const { return overflows_; }
  uint16_t linkLosses() const { return linkLosses_; }
  uint8_t lastError() const { return lastError_; }

  /** Furthest phase of the current mission (kept on FAILED / ABORTED to show where it stopped). */
  uint8_t reachedPhase() const { return reached_; }

  static uint8_t phaseOf(uint8_t state) {
    switch (state) {
      case RXS_NAVIGATING_TO_PICKUP:
      case RXS_PICKUP_IN_PROGRESS:
        return RXM_PICKUP;
      case RXS_PACKAGE_SECURED:
      case RXS_NAVIGATING_TO_DELIVERY:
        return RXM_CARRYING;
      case RXS_DELIVERY_IN_PROGRESS:
        return RXM_DELIVERY;
      case RXS_DELIVERY_CONFIRMED:
      case RXS_NAVIGATING_TO_END:
        return RXM_RETURNING;
      case RXS_COMPLETED:
        return RXM_COMPLETED;
      case RXS_FAILED:
        return RXM_FAILED;
      case RXS_ABORTED:
        return RXM_ABORTED;
      default:
        return RXM_IDLE;
    }
  }

 private:
  void fail(uint8_t code) {
    if (errors_ < 0xFFFF) ++errors_;
    lastError_ = code;
  }

  void apply(const RxFrame &f, uint32_t nowMs) {
    lastValidMs_ = nowMs;
    if (validFrames_ < 0xFFFF) ++validFrames_;
    link_ = RXL_OK;
    switch (f.type) {
      case RXF_STATE:
        applyState(f.index);
        break;
      case RXF_EVENT:
        event_ = f.index;
        haveEvent_ = true;
        lastEventMs_ = nowMs;
        if (f.index == RXE_TLM_OVERFLOW) stateKnown_ = false;  // Arduino 1 dropped a frame, maybe an S:
        break;
      case RXF_DATA:
        left_ = f.left;
        right_ = f.right;
        distanceCm_ = f.distanceCm;
        haveData_ = true;
        lastDataMs_ = nowMs;
        break;
      default:
        break;  // heartbeat: liveness only
    }
  }

  void applyState(uint8_t s) {
    uint8_t phase = phaseOf(s);
    // Unknown before (start-up, link loss, possibly lost frame): progress restarts from what is known
    if (!stateKnown_) reached_ = RXM_IDLE;
    uint8_t before = stateKnown_ ? phaseOf(state_) : (uint8_t)RXM_IDLE;
    bool wasIdleOrOver = before == RXM_IDLE || before >= RXM_COMPLETED;
    bool active = phase >= RXM_PICKUP && phase <= RXM_COMPLETED;
    if (phase == RXM_IDLE || (active && wasIdleOrOver)) reached_ = RXM_IDLE;  // a new mission starts
    if (active && phase > reached_) reached_ = phase;
    state_ = s;
    stateKnown_ = true;
  }

  const RxConfig &cfg_;
  LineAssembler asm_;
  uint8_t link_ = RXL_WAITING;
  uint32_t lastValidMs_ = 0;
  uint32_t lastDataMs_ = 0;
  uint32_t lastEventMs_ = 0;
  bool stateKnown_ = false;
  uint8_t state_ = RXS_IDLE;
  bool haveData_ = false;
  int16_t left_ = 0;
  int16_t right_ = 0;
  int16_t distanceCm_ = -2;
  uint8_t event_ = RXE_NONE;
  bool haveEvent_ = false;
  uint8_t reached_ = RXM_IDLE;
  uint16_t validFrames_ = 0;
  uint16_t errors_ = 0;
  uint16_t overflows_ = 0;
  uint16_t linkLosses_ = 0;
  uint8_t lastError_ = RXP_OK;
};

#endif
