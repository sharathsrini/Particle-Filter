// The Kalman filter: one guess and one ellipse. Same truck, same posts, same noise figures.
// Extended Kalman localization with unknown post identity (Probabilistic Robotics, section 7.5).
#pragma once
#include <array>
#include <vector>

#include "locate/cloud.hpp"

namespace locate {

using Grid3 = std::array<std::array<double, 3>, 3>;

struct SingleSettings {
  double gate = 13.816;       // refuse a reading more surprising than 999 in 1000 (chi-square, 2 dof)
  double fast = 0.6;          // how quickly the alarm reacts
  double alarm = 0.1;         // share of refused readings that means "I am lost"
  bool can_restart = true;    // when lost, widen the ellipse to the whole yard
};

class Single {
 public:
  Single(SingleSettings settings, Noise noise, double half_width, double half_height);

  void gather(const Pose& around, double metres, double radians);
  void scatter();                   // one guess in the middle, with an ellipse as wide as the yard

  void move(const Motion& measured, double dt);
  // Match each reading to the post that explains it best, then correct. Returns readings refused.
  int weigh(const std::vector<Reading>& readings, const std::vector<Post>& posts);

  Belief belief() const;
  const Pose& pose() const { return pose_; }
  const Grid3& spread() const { return spread_; }
  void set(const Pose& pose, const Grid3& spread) { pose_ = pose; spread_ = spread; }
  const std::vector<int>& matches() const { return matches_; }     // post per reading, -1 = refused
  int restarts() const { return restarts_; }
  Noise& noise() { return noise_; }

 private:
  void widen();
  int correct(const Reading& seen, const std::vector<Post>& posts, double tone);

  SingleSettings settings_;
  Noise noise_;
  double half_width_, half_height_;
  Pose pose_;
  Grid3 spread_{};
  double refused_ = 0;
  int restarts_ = 0;
  std::vector<int> matches_;
};

}  // namespace locate
