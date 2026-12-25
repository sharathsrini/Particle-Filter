#include "locate/round.hpp"

namespace locate {

double apart(const Pose& a, const Pose& b) { return std::hypot(a.x - b.x, a.y - b.y); }

Round::Round(const Yard& y, const RoundSettings& settings)
    : yard(y), world(settings.seed), truck(y, somewhere(y, {}, 0, world)),
      cloud(settings.cloud, settings.told, y.half_width, y.half_height, settings.seed + 1000003u),
      single(settings.single, settings.told, y.half_width, y.half_height), real_(settings.real) {}

void Round::know() {
  cloud.gather(truck.pose(), 0.5, 0.1);
  single.gather(truck.pose(), 0.5, 0.1);
}

void Round::forget() {
  cloud.scatter();
  single.scatter();
}

void Round::drop(double away) { truck.put(somewhere(yard, truck.pose(), away, world)); }

void Round::shove(double metres) {
  Pose to = truck.pose();
  const Pose from = to;
  // On a corner it may have swung a little outside the floor, where a short push cannot reach back.
  for (int attempt = 0; attempt < 100; ++attempt) {
    const double way = world.between(-kPi, kPi);
    to.x = from.x + metres * std::cos(way);
    to.y = from.y + metres * std::sin(way);
    if (yard.free(to.x, to.y, 0)) break;
  }
  truck.put(to);
}

void Round::step() {
  truck.drive(kStep);
  measured = feel(truck.motion(), real_, world);
  readings = scan(truck.pose(), yard.posts, real_, world);
  cloud.move(measured, kStep);
  cloud.weigh(readings, yard.posts);
  cloud.renew(readings, yard.posts);
  single.move(measured, kStep);
  single.weigh(readings, yard.posts);
}

}  // namespace locate
