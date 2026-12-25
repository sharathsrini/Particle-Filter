#include "locate/single.hpp"

#include <limits>

namespace locate {
namespace {

Grid3 times(const Grid3& a, const Grid3& b) {
  Grid3 out{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) out[i][j] += a[i][k] * b[k][j];
  return out;
}

Grid3 flip(const Grid3& a) {
  Grid3 out{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) out[i][j] = a[j][i];
  return out;
}

}  // namespace

Single::Single(SingleSettings settings, Noise noise, double half_width, double half_height)
    : settings_(settings), noise_(noise), half_width_(half_width), half_height_(half_height) {
  scatter();
}

void Single::gather(const Pose& around, double metres, double radians) {
  pose_ = around;
  spread_ = {};
  spread_[0][0] = spread_[1][1] = metres * metres;
  spread_[2][2] = radians * radians;
  refused_ = 0;
}

void Single::scatter() {
  pose_ = {};
  widen();
}

// An even spread over a width of 2h has variance h^2 / 3.
void Single::widen() {
  spread_ = {};
  spread_[0][0] = half_width_ * half_width_ / 3;
  spread_[1][1] = half_height_ * half_height_ / 3;
  spread_[2][2] = kPi * kPi / 3;
  refused_ = 0;
}

void Single::move(const Motion& measured, double dt) {
  const double half = 0.5 * measured.turn * dt, middle = pose_.heading + half;
  const double c = std::cos(middle), s = std::sin(middle), reach = measured.speed * dt * sinc(half);
  // How the new pose shifts when the old pose shifts...
  Grid3 by_pose{{{1, 0, -reach * s}, {0, 1, reach * c}, {0, 0, 1}}};
  // ...and when the speed or the turn rate is a little off.
  const double per_speed = dt * sinc(half);
  const double stretch = measured.speed * dt * 0.5 * dt * sinc_slope(half), swing = reach * 0.5 * dt;
  const double by_speed[3] = {per_speed * c, per_speed * s, 0};
  const double by_turn[3] = {stretch * c - swing * s, stretch * s + swing * c, dt};

  pose_ = advance(pose_, measured, dt);
  spread_ = times(times(by_pose, spread_), flip(by_pose));
  const double vs = std::pow(noise_.speed_sd(measured), 2), vt = std::pow(noise_.turn_sd(measured), 2);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) spread_[i][j] += vs * by_speed[i] * by_speed[j] + vt * by_turn[i] * by_turn[j];
}

int Single::correct(const Reading& seen, const std::vector<Post>& posts, double tone) {
  // Toning the evidence down by a factor is the same as raising the variance by that factor.
  const double vr = noise_.range * noise_.range / tone, vb = noise_.bearing * noise_.bearing / tone;
  int chosen = -1;
  double least = std::numeric_limits<double>::infinity();
  double gain[3][2] = {}, slope[2][3] = {}, miss[2] = {};
  for (std::size_t j = 0; j < posts.size(); ++j) {
    const Reading e = look(pose_, posts[j]);
    if (e.range < 1e-6) continue;
    const double ux = (posts[j].x - pose_.x) / e.range, uy = (posts[j].y - pose_.y) / e.range;
    const double h[2][3] = {{-ux, -uy, 0}, {uy / e.range, -ux / e.range, -1}};
    double ph[3][2] = {};
    for (int i = 0; i < 3; ++i)
      for (int k = 0; k < 2; ++k)
        for (int m = 0; m < 3; ++m) ph[i][k] += spread_[i][m] * h[k][m];
    double s[2][2] = {{vr, 0}, {0, vb}};
    for (int k = 0; k < 2; ++k)
      for (int l = 0; l < 2; ++l)
        for (int m = 0; m < 3; ++m) s[k][l] += h[k][m] * ph[m][l];
    const double det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
    const double r = seen.range - e.range, b = wrap(seen.bearing - e.bearing);
    const double square = (s[1][1] * r * r - 2 * s[0][1] * r * b + s[0][0] * b * b) / det;
    if (square > settings_.gate) continue;
    const double cost = square + std::log(det);            // -2 log of the bell curve, less a constant
    if (cost >= least - 1e-9) continue;               // a tie goes to the first post
    least = cost;
    chosen = static_cast<int>(j);
    miss[0] = r;
    miss[1] = b;
    for (int i = 0; i < 3; ++i) {
      gain[i][0] = (ph[i][0] * s[1][1] - ph[i][1] * s[1][0]) / det;
      gain[i][1] = (ph[i][1] * s[0][0] - ph[i][0] * s[0][1]) / det;
    }
    for (int k = 0; k < 2; ++k)
      for (int m = 0; m < 3; ++m) slope[k][m] = h[k][m];
  }
  if (chosen < 0) return chosen;

  pose_.x += gain[0][0] * miss[0] + gain[0][1] * miss[1];
  pose_.y += gain[1][0] * miss[0] + gain[1][1] * miss[1];
  pose_.heading = wrap(pose_.heading + gain[2][0] * miss[0] + gain[2][1] * miss[1]);
  // Joseph form: slower than (I - KH)P, but the ellipse can never turn negative.
  Grid3 left{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (int i = 0; i < 3; ++i)
    for (int m = 0; m < 3; ++m) left[i][m] -= gain[i][0] * slope[0][m] + gain[i][1] * slope[1][m];
  spread_ = times(times(left, spread_), flip(left));
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) spread_[i][j] += vr * gain[i][0] * gain[j][0] + vb * gain[i][1] * gain[j][1];
  return chosen;
}

int Single::weigh(const std::vector<Reading>& readings, const std::vector<Post>& posts) {
  matches_.clear();
  if (readings.empty()) return 0;
  int refused = 0;
  for (const Reading& seen : readings) {
    matches_.push_back(correct(seen, posts, noise_.tone(readings.size())));
    if (matches_.back() < 0) ++refused;
  }
  refused_ += settings_.fast * (static_cast<double>(refused) / readings.size() - refused_);
  if (settings_.can_restart && refused_ > settings_.alarm) {
    widen();
    ++restarts_;
  }
  return refused;
}

Belief Single::belief() const {
  return {pose_, std::sqrt(spread_[0][0] + spread_[1][1]), spread_[0][0], spread_[0][1], spread_[1][1]};
}

}  // namespace locate
