// The simulated world: a yard with two aisles, a truck that drives round it, and a scanner.
#pragma once
#include <vector>

#include "locate/noise.hpp"
#include "locate/random.hpp"

namespace locate {

struct Yard {
  double half_width = 16, half_height = 23;
  double rack_x = 3.6, rack_y = 12.5;                // half size of the rack in the middle
  double floor_x = 11, floor_y = 19;                 // the truck stays inside this
  std::vector<Post> posts;

  static Yard ordinary();      // posts in no particular pattern
  static Yard mirrored();      // each aisle is the mirror image of the other, end to end as well
  static Yard one_mirror();    // mirrored left to right only

  bool free(double x, double y, double margin = 1) const;
};

class Truck {
 public:
  Truck(const Yard& yard, const Pose& start) : yard_(yard) { put(start); }

  void put(const Pose& where);        // set it down here, standing still
  void drive(double dt);              // one step round the loop
  const Pose& pose() const { return pose_; }
  const Motion& motion() const { return motion_; }

 private:
  Yard yard_;
  Pose pose_;
  Motion motion_;
  int way_ = 1;
};

// What the wheels and the gyro report, and what the scanner sees.
Motion feel(const Motion& real, const Noise& noise, Dice& dice);
std::vector<Reading> scan(const Pose& from, const std::vector<Post>& posts, const Noise& noise, Dice& dice);

// A random free place, at least `away` metres from `from`.
Pose somewhere(const Yard& yard, const Pose& from, double away, Dice& dice);

}  // namespace locate
