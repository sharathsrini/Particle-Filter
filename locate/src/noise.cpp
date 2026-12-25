#include "locate/noise.hpp"

namespace locate {

double surprise(const Reading& seen, const Reading& expected, const Noise& noise) {
  const double r = (seen.range - expected.range) / noise.range;
  const double b = wrap(seen.bearing - expected.bearing) / noise.bearing;
  return r * r + b * b;
}

double density(double surprise, const Noise& noise) {
  const double bell = std::exp(-0.5 * surprise) / (2 * kPi * noise.range * noise.bearing);
  const double layer = 1 / (noise.reach * 2 * kPi);
  return (1 - noise.junk) * bell + noise.junk * layer;
}

}  // namespace locate
