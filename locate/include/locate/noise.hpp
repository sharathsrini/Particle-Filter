// How wrong the sensors are, and how likely a reading is. Both filters use exactly this.
#pragma once
#include <cstddef>

#include "locate/geometry.hpp"

namespace locate {

struct Noise {
  double speed_floor = 0.05, speed_share = 0.05;   // sd of speed: floor + share * |speed|, m/s
  double turn_floor = 0.03, turn_share = 0.05;     // sd of turn rate, rad/s
  double range = 0.25, bearing = 0.04;             // sd of a reading, m and rad
  double junk = 0.02;                              // share of readings that match no post
  double reach = 9.0;                              // how far the scanner sees, m
  double scan_worth = 1.0;                         // a whole scan counts as this many readings

  double speed_sd(const Motion& m) const { return speed_floor + speed_share * std::abs(m.speed); }
  // Ten scans a second are not ten times the evidence, so a scan is toned down to scan_worth
  // readings. (Section 6.3.4 raises the likelihood to a power below one for the same reason.)
  double tone(std::size_t readings) const { return readings > scan_worth ? scan_worth / readings : 1.0; }
  double turn_sd(const Motion& m) const { return turn_floor + turn_share * std::abs(m.turn); }
};

// How far a reading is from the expected one, in standard deviations, squared.
double surprise(const Reading& seen, const Reading& expected, const Noise& noise);

// Density of a reading whose surprise is known: a bell curve around the post, plus a thin even
// layer for junk. (Section 6.3 mixes the same way for range beams.)
double density(double surprise, const Noise& noise);

}  // namespace locate
