// One round: a truck, a world, and both filters fed with the very same readings.
#pragma once
#include "locate/cloud.hpp"
#include "locate/single.hpp"
#include "locate/yard.hpp"

namespace locate {

struct RoundSettings {
  Noise real;                   // how the sensors behave
  Noise told;                   // how the filters think they behave
  CloudSettings cloud;
  SingleSettings single;
  std::uint32_t seed = 1;
};

class Round {
 public:
  Round(const Yard& yard, const RoundSettings& settings);

  void know();                  // tell both filters roughly where the truck is
  void forget();                // tell them nothing
  void drop(double away);       // carry the truck to a random place at least this far off
  void shove(double metres);    // push it this far, keeping its heading
  void step();                  // a tenth of a second

  static constexpr double kStep = 0.1;

  Yard yard;
  Dice world;                   // the world's own dice, so the cloud's size cannot change the readings
  Truck truck;
  Cloud cloud;
  Single single;
  std::vector<Reading> readings;
  Motion measured;

 private:
  Noise real_;
};

double apart(const Pose& a, const Pose& b);

}  // namespace locate
