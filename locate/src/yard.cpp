#include "locate/yard.hpp"

#include <algorithm>

namespace locate {
namespace {

constexpr double kLoopX = 8, kLoopY = 16.5;            // the loop is a rectangle of this half size
constexpr double kCruise = 3.0, kPush = 1.5, kMostTurn = 0.9, kSteer = 1.5, kLookAhead = 4.5;
constexpr double kRound = 4 * (kLoopX + kLoopY);

// A point on the loop, `along` metres counter-clockwise from its lower right corner.
Post loop_point(double along) {
  along -= kRound * std::floor(along / kRound);
  const double up = 2 * kLoopY, across = 2 * kLoopX;
  if (along < up) return {kLoopX, -kLoopY + along};
  if (along < up + across) return {kLoopX - (along - up), kLoopY};
  if (along < 2 * up + across) return {-kLoopX, kLoopY - (along - up - across)};
  return {-kLoopX + (along - 2 * up - across), -kLoopY};
}

double nearest_on_loop(const Pose& p) {
  const double x = std::clamp(p.x, -kLoopX, kLoopX), y = std::clamp(p.y, -kLoopY, kLoopY);
  const double up = 2 * kLoopY, across = 2 * kLoopX;
  const double along[4] = {y + kLoopY, up + kLoopX - x, up + across + kLoopY - y, 2 * up + across + x + kLoopX};
  double best = 0, least = 1e9;
  for (double a : along) {
    const Post q = loop_point(a);
    const double d = std::hypot(q.x - p.x, q.y - p.y);
    if (d < least) { least = d; best = a; }
  }
  return best;
}

}  // namespace

Yard Yard::ordinary() {
  Yard yard;
  yard.posts = {{13, -17}, {13, -8.5}, {13, -4}, {13, 6.5}, {13, 15}, {4, -11}, {4, -1}, {4, 3.5}, {4, 12},
                {9, 21}, {-2, 21}, {-10.5, 21}, {-13, 12}, {-13, 9}, {-13, -2}, {-13, -13.5}, {-4, 8}, {-4, -5.5},
                {-7, -21}, {5.5, -21}};
  return yard;
}

Yard Yard::mirrored() {
  Yard yard;
  for (const Post& p : {Post{13, 4}, Post{13, 13.5}, Post{4, 1.5}, Post{4, 9}, Post{6, 21}})
    for (double sx : {1.0, -1.0})
      for (double sy : {1.0, -1.0}) yard.posts.push_back({sx * p.x, sy * p.y});
  return yard;
}

Yard Yard::one_mirror() {
  Yard yard;
  for (const Post& p : {Post{13, -17}, Post{13, -8.5}, Post{13, -4}, Post{13, 6.5}, Post{13, 15}, Post{4, -11},
                        Post{4, -1}, Post{4, 3.5}, Post{4, 12}, Post{9, 21}})
    for (double sx : {1.0, -1.0}) yard.posts.push_back({sx * p.x, p.y});
  return yard;
}

bool Yard::free(double x, double y, double margin) const {
  return std::abs(x) <= floor_x && std::abs(y) <= floor_y &&
         (std::abs(x) >= rack_x + margin || std::abs(y) >= rack_y + margin);
}

void Truck::put(const Pose& where) {
  pose_ = where;
  motion_ = {};
  // Drive on in whichever direction it already faces.
  const double at = nearest_on_loop(where);
  const Post here = loop_point(at), next = loop_point(at + 1);
  const double agree = (next.x - here.x) * std::cos(where.heading) + (next.y - here.y) * std::sin(where.heading);
  way_ = agree >= 0 ? 1 : -1;
}

void Truck::drive(double dt) {
  const Post aim = loop_point(nearest_on_loop(pose_) + way_ * kLookAhead);
  const Reading ahead = look(pose_, aim);
  const double wanted = kCruise * (0.35 + 0.65 * std::max(0.0, std::cos(ahead.bearing)));
  motion_.speed += std::clamp(wanted - motion_.speed, -kPush * dt, kPush * dt);
  motion_.turn = std::clamp(kSteer * ahead.bearing, -kMostTurn, kMostTurn);
  pose_ = advance(pose_, motion_, dt);
}

Motion feel(const Motion& real, const Noise& noise, Dice& dice) {
  Motion out;
  out.speed = real.speed + noise.speed_sd(real) * dice.bell();
  out.turn = real.turn + noise.turn_sd(real) * dice.bell();
  return out;
}

std::vector<Reading> scan(const Pose& from, const std::vector<Post>& posts, const Noise& noise, Dice& dice) {
  std::vector<Reading> seen;
  for (const Post& post : posts) {
    const Reading real = look(from, post);
    if (real.range > noise.reach) continue;
    const double range = real.range + noise.range * dice.bell();
    const double bearing = wrap(real.bearing + noise.bearing * dice.bell());
    seen.push_back({std::max(range, 0.0), bearing});
  }
  return seen;
}

Pose somewhere(const Yard& yard, const Pose& from, double away, Dice& dice) {
  Pose pose;
  do {
    pose.x = dice.between(-yard.floor_x, yard.floor_x);
    pose.y = dice.between(-yard.floor_y, yard.floor_y);
  } while (!yard.free(pose.x, pose.y) || std::hypot(pose.x - from.x, pose.y - from.y) < away);
  pose.heading = dice.between(-kPi, kPi);
  return pose;
}

}  // namespace locate
