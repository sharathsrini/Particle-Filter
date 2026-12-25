#include "locate/geometry.hpp"

namespace locate {

double wrap(double angle) { return angle - 2 * kPi * std::floor((angle + kPi) / (2 * kPi)); }

double sinc(double a) { return std::abs(a) < 1e-4 ? 1 - a * a / 6 : std::sin(a) / a; }

double sinc_slope(double a) { return std::abs(a) < 1e-4 ? -a / 3 : (std::cos(a) - std::sin(a) / a) / a; }

Pose advance(const Pose& from, const Motion& motion, double dt) {
  const double half = 0.5 * motion.turn * dt;
  const double chord = motion.speed * dt * sinc(half);
  return {from.x + chord * std::cos(from.heading + half),
          from.y + chord * std::sin(from.heading + half),
          wrap(from.heading + 2 * half)};
}

Reading look(const Pose& from, const Post& post) {
  const double east = post.x - from.x, north = post.y - from.y;
  return {std::sqrt(east * east + north * north), wrap(std::atan2(north, east) - from.heading)};
}

}  // namespace locate
