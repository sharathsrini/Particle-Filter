// A small seeded generator. The browser page has the same one, so a seed gives the same run in both.
#pragma once
#include <cmath>
#include <cstdint>

#include "locate/geometry.hpp"

namespace locate {

// sfc32 by Chris Doty-Humphrey (public domain, from PractRand).
class Dice {
 public:
  explicit Dice(std::uint32_t seed) : a_(0x9e3779b9u), b_(0x243f6a88u), c_(seed), count_(1) {
    for (int i = 0; i < 16; ++i) bits();
  }

  std::uint32_t bits() {
    const std::uint32_t out = a_ + b_ + count_++;
    a_ = b_ ^ (b_ >> 9);
    b_ = c_ + (c_ << 3);
    c_ = ((c_ << 21) | (c_ >> 11)) + out;
    return out;
  }

  // Even over [0, 1), with 53 random bits.
  double even() {
    const double high = bits() >> 5, low = bits() >> 6;
    return (high * 67108864.0 + low) / 9007199254740992.0;
  }
  double between(double low, double high) { return low + (high - low) * even(); }
  int pick(int count) { return static_cast<int>(even() * count); }

  // Standard normal, by the Box-Muller transform.
  double bell() {
    if (spare_ready_) { spare_ready_ = false; return spare_; }
    const double radius = std::sqrt(-2 * std::log(1 - even())), angle = 2 * kPi * even();
    spare_ = radius * std::sin(angle);
    spare_ready_ = true;
    return radius * std::cos(angle);
  }

 private:
  std::uint32_t a_, b_, c_, count_;
  double spare_ = 0;
  bool spare_ready_ = false;
};

}  // namespace locate
