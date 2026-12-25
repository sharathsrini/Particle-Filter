// The particle filter: many guesses, so it can hold several ideas at once.
// Monte Carlo localization with recovery, after Probabilistic Robotics, chapters 4 and 8.
#pragma once
#include <vector>

#include "locate/noise.hpp"
#include "locate/random.hpp"

namespace locate {

struct Guess { Pose pose; double weight = 0; };

// One estimate and how far off it claims to be.
struct Belief {
  Pose pose;
  double doubt = 0;          // root mean square distance the filter expects, m
  double xx = 0, xy = 0, yy = 0;
};

// Low-variance resampling: one random number, then evenly spaced picks along the weights.
// `offset` is in [0, 1). A guess that holds a share s of the weight is copied floor(s*n) or
// ceil(s*n) times, and s*n times on average. (Table 4.4)
std::vector<int> comb(const std::vector<Guess>& guesses, double offset);

// How many equally good guesses the weights are worth: 1 / sum(w^2).
double worth(const std::vector<Guess>& guesses);

// Where fresh guesses come from when the cloud is lost.
enum class Fresh {
  kNone,          // never add any
  kAnywhere,      // evenly over the yard, all headings
  kReadings,      // random poses that explain two of the current readings
};

struct CloudSettings {
  int size = 1000;
  double keep_above = 0.5;    // resample only when worth() falls below this share of the cloud
  double fast = 0.3;          // how quickly the alarm reacts
  double healthy = 0.08;      // below this fit, the readings have stopped making sense
  double most_fresh = 0.25;   // never replace more than this share in one step
  int tries = 5;              // each fresh guess is the best of this many
  Fresh fresh = Fresh::kReadings;
};

class Cloud {
 public:
  Cloud(CloudSettings settings, Noise noise, double half_width, double half_height, std::uint32_t seed);

  void gather(const Pose& around, double metres, double radians);   // told roughly where it is
  void scatter();                                                   // told nothing

  void move(const Motion& measured, double dt);
  void weigh(const std::vector<Reading>& readings, const std::vector<Post>& posts);
  // Resample if needed. When readings stop making sense, swap some guesses for fresh ones.
  void renew(const std::vector<Reading>& readings, const std::vector<Post>& posts);

  void resize(int size);
  Belief belief() const;
  double fit() const { return fit_; }                 // 0 = nonsense, 1 = perfect
  double fresh_share() const;
  const std::vector<Guess>& guesses() const { return guesses_; }
  std::vector<Guess>& guesses() { return guesses_; }
  Noise& noise() { return noise_; }

 private:
  double agreement(const Pose& pose, const std::vector<Reading>& readings, const std::vector<Post>& posts);
  Pose anywhere();
  Pose from_readings(const std::vector<Reading>& readings, const std::vector<Post>& posts);
  Pose fresh(const std::vector<Reading>& readings, const std::vector<Post>& posts);

  CloudSettings settings_;
  Noise noise_;
  double half_width_, half_height_;
  Dice dice_;
  double fit_;
  std::vector<Guess> guesses_;
  std::vector<double> ranges_, bearings_;             // scratch space for agreement()
};

}  // namespace locate
