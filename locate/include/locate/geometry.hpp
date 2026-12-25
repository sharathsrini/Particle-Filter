// Poses, arcs and what a post looks like from a pose.
#pragma once
#include <cmath>

namespace locate {

inline constexpr double kPi = 3.14159265358979323846;

struct Pose { double x = 0, y = 0, heading = 0; };
struct Motion { double speed = 0, turn = 0; };       // metres and radians per second
struct Post { double x = 0, y = 0; };
struct Reading { double range = 0, bearing = 0; };   // no name on it: any post could have caused it

// The same angle, expressed in [-pi, pi].
double wrap(double angle);

// sin(a) / a, and its slope. Both stay exact at a = 0, where the truck drives straight.
double sinc(double a);
double sinc_slope(double a);

// Drive along a circular arc for dt seconds. The chord of an arc that turns by 2a is
// speed * dt * sinc(a) long and points along heading + a. (Probabilistic Robotics, section 5.3)
Pose advance(const Pose& from, const Motion& motion, double dt);

// Range and bearing of a post as seen from a pose. (Section 6.6)
Reading look(const Pose& from, const Post& post);

}  // namespace locate
