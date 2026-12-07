// ADR-1 Arduino 2 firmware — the display unit: receive, keep time, switch screens, draw.
//
// The sketch calls, every loop pass (nothing here blocks; all timing is millis()-based):
//   receive(byte, now) for each byte available (bounded by RxConfig::maxBytesPerLoop)
//   update(now, buttonDown, lcd)  timeouts, the screen button and a rate-limited LCD refresh
#ifndef ADR2_TELEMETRY_DISPLAY_H
#define ADR2_TELEMETRY_DISPLAY_H

#include "Screens.h"

/**
 * Debounced push button (active = pressed). A button already held at power-up is ignored
 * until it has been released once, so a stuck or held button cannot cycle the screens.
 */
class ScreenButton {
 public:
  explicit ScreenButton(const RxConfig &cfg) : cfg_(cfg) {}

  /** @return true once per debounced press */
  bool update(uint32_t nowMs, bool down) {
    if (!started_) {
      started_ = true;
      raw_ = stable_ = down;
      armed_ = !down;
      changedMs_ = nowMs;
      return false;
    }
    if (down != raw_) {
      raw_ = down;
      changedMs_ = nowMs;
    }
    if (raw_ == stable_ || !Rx::elapsed(nowMs, changedMs_, cfg_.buttonDebounceMs)) return false;
    stable_ = raw_;
    if (!stable_) {
      armed_ = true;
      return false;
    }
    return armed_;
  }

 private:
  const RxConfig &cfg_;
  bool started_ = false;
  bool raw_ = false;
  bool stable_ = false;
  bool armed_ = false;
  uint32_t changedMs_ = 0;
};

class TelemetryDisplay {
 public:
  explicit TelemetryDisplay(const RxConfig &cfg) : cfg_(cfg), model_(cfg), button_(cfg) {}

  void begin(uint32_t nowMs) {
    model_.reset(nowMs);
    screen_ = SCR_MAIN;
    lastRenderMs_ = nowMs;
    forceRender_ = true;
    shadow_.invalidate();
  }

  void receive(uint8_t b, uint32_t nowMs) { model_.feed(b, nowMs); }
  void receiveOverflow() { model_.noteOverflow(); }

  /**
   * Timeouts, button, and the LCD refresh: at most every renderIntervalMs (ages tick on screen),
   * immediately after a screen change. @return characters written to the LCD
   */
  uint8_t update(uint32_t nowMs, bool buttonDown, LcdSink &lcd) {
    model_.tick(nowMs);
    if (button_.update(nowMs, buttonDown)) {
      screen_ = (uint8_t)((screen_ + 1) % SCR_COUNT);
      forceRender_ = true;
    }
    if (!forceRender_ && !Rx::elapsed(nowMs, lastRenderMs_, cfg_.renderIntervalMs)) return 0;
    forceRender_ = false;
    lastRenderMs_ = nowMs;
    LcdFrame frame;
    ScreenRenderer::render(model_, screen_, nowMs, frame);
    return shadow_.apply(frame, lcd);
  }

  uint8_t screen() const { return screen_; }
  const TelemetryModel &model() const { return model_; }
  const LcdFrame &shown() const { return shadow_.shown(); }

 private:
  const RxConfig &cfg_;
  TelemetryModel model_;
  ScreenButton button_;
  LcdShadow shadow_;
  uint8_t screen_ = SCR_MAIN;
  uint32_t lastRenderMs_ = 0;
  bool forceRender_ = true;
};

#endif
