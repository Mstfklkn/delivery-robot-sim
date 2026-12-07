// ADR-1 Arduino 1 firmware — configurable route (junction decision queue).
//
// Two LDRs cannot localise the robot on a graph. The physical robot therefore follows a
// KNOWN route: an ordered list of what the sensors must see next and what to do there.
//   expect  JUNCTION  a bar across both sensors (four-way crossing, T entered from its stem)
//           MARKER    a station pad (both sensors black ≥ markerMs)
//           LINE_END  the tape ends (dead end)
//   action  STRAIGHT / LEFT / RIGHT / UTURN at junctions and line ends;
//           PICKUP / DELIVERY / END at markers (or END at a line end)
// Side branches (a pulse under ONE sensor) are not detectable reliably with two sensors
// (they look like steering corrections), so decision points must present a bar or a marker.
//
// minMs: events earlier than this after the step began are ignored (debounce).
// maxSec: the expected feature must appear within this time, else JUNCTION_MISSED (0 = none).
#ifndef ADR_ROUTE_H
#define ADR_ROUTE_H

#include "FwCommon.h"

enum RouteExpect { EXPECT_JUNCTION = 0, EXPECT_MARKER, EXPECT_LINE_END };
enum RouteAction { ACT_STRAIGHT = 0, ACT_LEFT, ACT_RIGHT, ACT_UTURN, ACT_PICKUP, ACT_DELIVERY, ACT_END };

struct RouteStep {
  uint8_t expect;
  uint8_t action;
  uint16_t minMs;
  uint16_t maxSec;
};

/**
 * Default route for the example track in docs/ARDUINO1_FIRMWARE.md:
 *   START → crossing (straight) → PICKUP pad → T from its stem (left) → crossing (right)
 *   → DELIVERY pad → crossing (straight) → END pad
 * Edit this table for your track; RouteTable::validate() checks it at boot.
 */
static const RouteStep DEFAULT_ROUTE[] = {
    {EXPECT_JUNCTION, ACT_STRAIGHT, 300, 40},
    {EXPECT_MARKER, ACT_PICKUP, 0, 40},
    {EXPECT_JUNCTION, ACT_LEFT, 300, 40},
    {EXPECT_JUNCTION, ACT_RIGHT, 300, 40},
    {EXPECT_MARKER, ACT_DELIVERY, 0, 40},
    {EXPECT_JUNCTION, ACT_STRAIGHT, 300, 40},
    {EXPECT_MARKER, ACT_END, 0, 40},
};

class RouteTable {
 public:
  RouteTable() : steps_(DEFAULT_ROUTE), count_(sizeof(DEFAULT_ROUTE) / sizeof(DEFAULT_ROUTE[0])) {}
  RouteTable(const RouteStep *steps, uint8_t count) : steps_(steps), count_(count) {}

  uint8_t count() const { return count_; }
  const RouteStep &at(uint8_t i) const { return steps_[i]; }

  /**
   * A valid route has exactly one PICKUP marker, then exactly one DELIVERY marker, and ends
   * with an END step (marker or line end); actions must fit what is expected.
   * @return index of the first bad step, or -1 if valid
   */
  int8_t validate() const {
    int8_t pickup = -1, delivery = -1;
    if (count_ == 0) return 0;
    for (uint8_t i = 0; i < count_; ++i) {
      const RouteStep &s = steps_[i];
      bool station = s.action == ACT_PICKUP || s.action == ACT_DELIVERY || s.action == ACT_END;
      if (s.expect == EXPECT_JUNCTION && station) return (int8_t)i;
      if (s.expect == EXPECT_MARKER && !station) return (int8_t)i;
      if (s.expect == EXPECT_LINE_END && !(s.action == ACT_UTURN || s.action == ACT_END)) return (int8_t)i;
      if (s.action == ACT_PICKUP) {
        if (pickup >= 0) return (int8_t)i;
        pickup = (int8_t)i;
      }
      if (s.action == ACT_DELIVERY) {
        if (delivery >= 0 || pickup < 0) return (int8_t)i;
        delivery = (int8_t)i;
      }
      if (s.action == ACT_END && i != count_ - 1) return (int8_t)i;
    }
    if (pickup < 0 || delivery < 0) return (int8_t)(count_ - 1);
    if (steps_[count_ - 1].action != ACT_END) return (int8_t)(count_ - 1);
    return -1;
  }

  /** First step of a mission leg: 0 = to pickup, 1 = to delivery, 2 = to end. */
  uint8_t legStart(uint8_t leg) const {
    if (leg == 0) return 0;
    uint8_t stationAction = leg == 1 ? ACT_PICKUP : ACT_DELIVERY;
    for (uint8_t i = 0; i < count_; ++i)
      if (steps_[i].action == stationAction) return (uint8_t)(i + 1);
    return count_;
  }

 private:
  const RouteStep *steps_;
  uint8_t count_;
};

#endif
