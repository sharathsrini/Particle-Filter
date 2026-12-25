#include "locate/cloud.hpp"

#include <algorithm>
#include <limits>

namespace locate {

// Two fits this close are a tie, and the first one wins. Regular maps produce exact ties, and
// rounding must not decide them.
constexpr double kTie = 1e-9;

std::vector<int> comb(const std::vector<Guess>& guesses, double offset) {
  const int n = static_cast<int>(guesses.size());
  std::vector<int> kept;
  kept.reserve(n);
  double covered = guesses.empty() ? 0 : guesses[0].weight;
  int at = 0;
  for (int tooth = 0; tooth < n; ++tooth) {
    const double height = (tooth + offset) / n;
    while (height >= covered && at < n - 1) covered += guesses[++at].weight;
    kept.push_back(at);
  }
  return kept;
}

double worth(const std::vector<Guess>& guesses) {
  double squares = 0;
  for (const Guess& g : guesses) squares += g.weight * g.weight;
  return 1 / squares;
}

Cloud::Cloud(CloudSettings settings, Noise noise, double half_width, double half_height, std::uint32_t seed)
    : settings_(settings), noise_(noise), half_width_(half_width), half_height_(half_height),
      dice_(seed), fit_(settings.healthy), guesses_(settings.size) {
  scatter();
}

void Cloud::gather(const Pose& around, double metres, double radians) {
  for (Guess& g : guesses_) {
    g.pose.x = around.x + metres * dice_.bell();
    g.pose.y = around.y + metres * dice_.bell();
    g.pose.heading = wrap(around.heading + radians * dice_.bell());
    g.weight = 1.0 / guesses_.size();
  }
  fit_ = settings_.healthy;
}

Pose Cloud::anywhere() {
  const double x = dice_.between(-half_width_, half_width_), y = dice_.between(-half_height_, half_height_);
  return {x, y, dice_.between(-kPi, kPi)};
}

void Cloud::scatter() {
  for (Guess& g : guesses_) g = {anywhere(), 1.0 / guesses_.size()};
  fit_ = settings_.healthy;
}

void Cloud::move(const Motion& measured, double dt) {
  const double speed_sd = noise_.speed_sd(measured), turn_sd = noise_.turn_sd(measured);
  for (Guess& g : guesses_) {
    const double speed = measured.speed + speed_sd * dice_.bell();
    const double turn = measured.turn + turn_sd * dice_.bell();
    g.pose = advance(g.pose, {speed, turn}, dt);
  }
}

// How well a pose explains a scan: 1 if every reading sits exactly on a post. Each reading adds one
// factor, its density as a share of the highest possible. The junk layer keeps factors above zero.
double Cloud::agreement(const Pose& pose, const std::vector<Reading>& readings, const std::vector<Post>& posts) {
  constexpr double kUnknown = 1e9;
  const std::size_t known = posts.size();
  ranges_.resize(known);
  bearings_.assign(known, kUnknown);
  for (std::size_t j = 0; j < known; ++j) {
    const double dx = posts[j].x - pose.x, dy = posts[j].y - pose.y;
    ranges_[j] = std::sqrt(dx * dx + dy * dy);
  }
  // Ten standard deviations out, the bell curve is lost in the rounding of the junk layer.
  const double furthest = noise_.junk > 0 ? 100 : std::numeric_limits<double>::infinity();
  const double highest = density(0, noise_);
  double product = 1;
  for (const Reading& seen : readings) {
    // The best match is the least surprising post. An arctangent is slow, so work out a bearing
    // only when the range alone does not already rule the post out.
    double least = furthest;
    for (std::size_t j = 0; j < known; ++j) {
      const double off = (seen.range - ranges_[j]) / noise_.range;
      if (off * off >= least) continue;
      if (bearings_[j] == kUnknown)
        bearings_[j] = std::atan2(posts[j].y - pose.y, posts[j].x - pose.x) - pose.heading;
      least = std::min(least, surprise(seen, {ranges_[j], bearings_[j]}, noise_));
    }
    product *= density(least, noise_) / highest;
  }
  return product;
}

void Cloud::weigh(const std::vector<Reading>& readings, const std::vector<Post>& posts) {
  if (readings.empty() || posts.empty()) return;
  const double tone = noise_.tone(readings.size());
  double total = 0, average = 0;
  for (Guess& guess : guesses_) {
    const double agreed = agreement(guess.pose, readings, posts);
    average += guess.weight * agreed;
    guess.weight *= std::pow(agreed, tone);
    total += guess.weight;
  }
  // With no junk layer the total can be zero: nobody can explain the readings. Start level again.
  for (Guess& guess : guesses_) guess.weight = total > 0 ? guess.weight / total : 1.0 / guesses_.size();
  // The average agreement per reading: 1 is perfect, 0 is nonsense.
  fit_ += settings_.fast * (std::pow(average, 1.0 / readings.size()) - fit_);
}

double Cloud::fresh_share() const {
  if (settings_.fresh == Fresh::kNone) return 0;
  return std::clamp(1 - fit_ / settings_.healthy, 0.0, settings_.most_fresh);
}

// A random pose that explains two of the readings. One reading only says "somewhere on a circle
// around some post" (Table 6.5). A second one, matched to a second post, settles where on the
// circle and which way the truck faces. Pairs of posts that are the wrong distance apart are
// skipped, so most tries cost next to nothing.
Pose Cloud::from_readings(const std::vector<Reading>& readings, const std::vector<Post>& posts) {
  const int seen = static_cast<int>(readings.size()), known = static_cast<int>(posts.size());
  if (seen == 1 || known == 1) {
    const Reading& only = readings[dice_.pick(seen)];
    const Post& post = posts[dice_.pick(known)];
    const double around = dice_.between(-kPi, kPi);
    return {post.x + only.range * std::cos(around), post.y + only.range * std::sin(around),
            wrap(around + kPi - only.bearing)};
  }
  const double slack = 3 * std::hypot(noise_.range, noise_.bearing * noise_.reach);
  for (int attempt = 0; attempt < 200; ++attempt) {
    const int i = dice_.pick(seen), k = (i + 1 + dice_.pick(seen - 1)) % seen;
    const int j = dice_.pick(known), l = (j + 1 + dice_.pick(known - 1)) % known;
    // Both readings as points around the truck: x ahead, y to the left.
    const double ax = readings[i].range * std::cos(readings[i].bearing);
    const double ay = readings[i].range * std::sin(readings[i].bearing);
    const double bx = readings[k].range * std::cos(readings[k].bearing);
    const double by = readings[k].range * std::sin(readings[k].bearing);
    const double east = posts[l].x - posts[j].x, north = posts[l].y - posts[j].y;
    if (std::abs(std::hypot(bx - ax, by - ay) - std::hypot(east, north)) > slack) continue;
    const double heading = wrap(std::atan2(north, east) - std::atan2(by - ay, bx - ax));
    const double c = std::cos(heading), s = std::sin(heading);
    const Pose pose{posts[j].x - c * ax + s * ay, posts[j].y - s * ax - c * ay, heading};
    if (std::abs(pose.x) <= half_width_ && std::abs(pose.y) <= half_height_) return pose;
  }
  return anywhere();
}

Pose Cloud::fresh(const std::vector<Reading>& readings, const std::vector<Post>& posts) {
  if (settings_.fresh == Fresh::kAnywhere) return anywhere();
  Pose best;
  double most = 0;
  for (int i = 0; i < settings_.tries; ++i) {
    const Pose pose = from_readings(readings, posts);
    const double agreed = agreement(pose, readings, posts);
    if (i == 0 || agreed > most * (1 + kTie)) { most = agreed; best = pose; }
  }
  return best;
}

void Cloud::renew(const std::vector<Reading>& readings, const std::vector<Post>& posts) {
  const double share = readings.empty() || posts.empty() ? 0 : fresh_share();
  if (share == 0 && worth(guesses_) >= settings_.keep_above * guesses_.size()) return;
  const std::vector<int> kept = comb(guesses_, dice_.even());
  std::vector<Guess> next;
  next.reserve(kept.size());
  for (int index : kept) next.push_back({guesses_[index].pose, 1.0 / kept.size()});
  if (share > 0) {
    for (Guess& g : next) if (dice_.even() < share) g.pose = fresh(readings, posts);
  }
  guesses_.swap(next);
}

void Cloud::resize(int size) {
  std::vector<Guess> next;
  next.reserve(size);
  const double offset = dice_.even();
  double covered = guesses_[0].weight;
  std::size_t at = 0;
  for (int tooth = 0; tooth < size; ++tooth) {
    while ((tooth + offset) / size >= covered && at + 1 < guesses_.size()) covered += guesses_[++at].weight;
    next.push_back({guesses_[at].pose, 1.0 / size});
  }
  guesses_.swap(next);
  settings_.size = size;
}

Belief Cloud::belief() const {
  Belief out;
  double east = 0, north = 0;
  for (const Guess& g : guesses_) {
    out.pose.x += g.weight * g.pose.x;
    out.pose.y += g.weight * g.pose.y;
    east += g.weight * std::cos(g.pose.heading);
    north += g.weight * std::sin(g.pose.heading);
  }
  out.pose.heading = std::atan2(north, east);
  for (const Guess& g : guesses_) {
    const double dx = g.pose.x - out.pose.x, dy = g.pose.y - out.pose.y;
    out.xx += g.weight * dx * dx;
    out.xy += g.weight * dx * dy;
    out.yy += g.weight * dy * dy;
  }
  out.doubt = std::sqrt(out.xx + out.yy);
  return out;
}

}  // namespace locate
