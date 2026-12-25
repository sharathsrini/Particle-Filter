// Plain C functions, so that the Python tests can call the library and compare it with scipy.
#include <algorithm>

#include "locate/round.hpp"

using namespace locate;

namespace {

Pose pose_at(const double* p) { return {p[0], p[1], p[2]}; }
void store(const Pose& p, double* out) { out[0] = p.x; out[1] = p.y; out[2] = p.heading; }

template <class T> std::vector<T> pairs(const double* flat, int count) {
  std::vector<T> out;
  for (int i = 0; i < count; ++i) out.push_back({flat[2 * i], flat[2 * i + 1]});
  return out;
}

// speed_floor, speed_share, turn_floor, turn_share, range, bearing, junk, reach, scan_worth
Noise noise_from(const double* n) {
  Noise out;
  double* fields[] = {&out.speed_floor, &out.speed_share, &out.turn_floor, &out.turn_share, &out.range,
                      &out.bearing, &out.junk, &out.reach, &out.scan_worth};
  for (double* field : fields) *field = *n++;
  return out;
}

Yard yard_named(int which) { return which == 1 ? Yard::mirrored() : which == 2 ? Yard::one_mirror() : Yard::ordinary(); }

}  // namespace

extern "C" {

double t_wrap(double a) { return wrap(a); }
double t_sinc_slope(double a) { return sinc_slope(a); }
void t_advance(const double* from, double speed, double turn, double dt, double* out) { store(advance(pose_at(from), {speed, turn}, dt), out); }
void t_look(const double* from, const double* post, double* out) {
  const Reading r = look(pose_at(from), {post[0], post[1]});
  out[0] = r.range;
  out[1] = r.bearing;
}
double t_surprise(const double* seen, const double* expected, const double* noise) {
  return surprise({seen[0], seen[1]}, {expected[0], expected[1]}, noise_from(noise));
}
double t_density(double square, const double* noise) { return density(square, noise_from(noise)); }

void t_dice(std::uint32_t seed, int kind, int count, double* out) {
  Dice dice(seed);
  for (int i = 0; i < count; ++i) out[i] = kind == 0 ? dice.bits() : kind == 1 ? dice.even() : dice.bell();
}

void t_comb(const double* weights, int count, double offset, int* out) {
  std::vector<Guess> guesses(count);
  for (int i = 0; i < count; ++i) guesses[i].weight = weights[i];
  const std::vector<int> kept = comb(guesses, offset);
  std::copy(kept.begin(), kept.end(), out);
}

// ---- the cloud. Guesses travel as rows of x, y, heading, weight.
Cloud* cloud_new(int size, const double* noise, double half_width, double half_height, std::uint32_t seed, int fresh) {
  CloudSettings s;
  s.size = size;
  s.fresh = static_cast<Fresh>(fresh);
  return new Cloud(s, noise_from(noise), half_width, half_height, seed);
}
void cloud_free(Cloud* c) { delete c; }
int cloud_size(Cloud* c) { return static_cast<int>(c->guesses().size()); }
void cloud_get(Cloud* c, double* out) {
  for (const Guess& g : c->guesses()) { store(g.pose, out); out[3] = g.weight; out += 4; }
}
void cloud_set(Cloud* c, const double* in) {
  for (Guess& g : c->guesses()) { g = {pose_at(in), in[3]}; in += 4; }
}
void cloud_gather(Cloud* c, const double* around, double metres, double radians) { c->gather(pose_at(around), metres, radians); }
void cloud_scatter(Cloud* c) { c->scatter(); }
void cloud_move(Cloud* c, double speed, double turn, double dt) { c->move({speed, turn}, dt); }
void cloud_weigh(Cloud* c, const double* readings, int seen, const double* posts, int known) {
  c->weigh(pairs<Reading>(readings, seen), pairs<Post>(posts, known));
}
void cloud_renew(Cloud* c, const double* readings, int seen, const double* posts, int known) {
  c->renew(pairs<Reading>(readings, seen), pairs<Post>(posts, known));
}
void cloud_resize(Cloud* c, int size) { c->resize(size); }
double cloud_worth(Cloud* c) { return worth(c->guesses()); }
double cloud_fit(Cloud* c) { return c->fit(); }
double cloud_fresh_share(Cloud* c) { return c->fresh_share(); }
void cloud_belief(Cloud* c, double* out) {
  const Belief b = c->belief();
  store(b.pose, out);
  out[3] = b.doubt; out[4] = b.xx; out[5] = b.xy; out[6] = b.yy;
}

// ---- the Kalman filter. The spread travels as nine numbers, row by row.
Single* single_new(const double* noise, double half_width, double half_height, int can_restart) {
  SingleSettings s;
  s.can_restart = can_restart != 0;
  return new Single(s, noise_from(noise), half_width, half_height);
}
void single_free(Single* s) { delete s; }
void single_set(Single* s, const double* pose, const double* spread) {
  Grid3 grid{};
  for (int i = 0; i < 9; ++i) grid[i / 3][i % 3] = spread[i];
  s->set(pose_at(pose), grid);
}
void single_get(Single* s, double* pose, double* spread) {
  store(s->pose(), pose);
  for (int i = 0; i < 9; ++i) spread[i] = s->spread()[i / 3][i % 3];
}
void single_move(Single* s, double speed, double turn, double dt) { s->move({speed, turn}, dt); }
int single_weigh(Single* s, const double* readings, int seen, const double* posts, int known, int* matches) {
  const int refused = s->weigh(pairs<Reading>(readings, seen), pairs<Post>(posts, known));
  std::copy(s->matches().begin(), s->matches().end(), matches);
  return refused;
}
int single_restarts(Single* s) { return s->restarts(); }

// ---- the world
int yard_posts(int which, double* out) {
  const Yard yard = yard_named(which);
  for (const Post& p : yard.posts) { *out++ = p.x; *out++ = p.y; }
  return static_cast<int>(yard.posts.size());
}
int yard_free(double x, double y, double margin) { return Yard::ordinary().free(x, y, margin); }
int t_scan(const double* from, int which, const double* noise, std::uint32_t seed, double* out) {
  Dice dice(seed);
  const std::vector<Reading> seen = scan(pose_at(from), yard_named(which).posts, noise_from(noise), dice);
  for (const Reading& r : seen) { *out++ = r.range; *out++ = r.bearing; }
  return static_cast<int>(seen.size());
}
void t_feel(double speed, double turn, const double* noise, std::uint32_t seed, int count, double* out) {
  Dice dice(seed);
  for (int i = 0; i < count; ++i) {
    const Motion m = feel({speed, turn}, noise_from(noise), dice);
    *out++ = m.speed;
    *out++ = m.turn;
  }
}

// Runs a round and writes, per step: truth (3), Kalman estimate (3) and doubt, cloud estimate (3) and doubt.
void t_round(int which, std::uint32_t seed, int size, int fresh, int restart, int warm, double away, int steps, double* out) {
  RoundSettings s;
  s.seed = seed;
  s.cloud.size = size;
  s.cloud.fresh = static_cast<Fresh>(fresh);
  s.single.can_restart = restart != 0;
  Round round(yard_named(which), s);
  round.know();
  for (int i = 0; i < steps; ++i) {
    if (i == warm && away > 0) round.drop(away);
    round.step();
    const Belief a = round.single.belief(), b = round.cloud.belief();
    store(round.truck.pose(), out);
    store(a.pose, out + 3);
    out[6] = a.doubt;
    store(b.pose, out + 7);
    out[10] = b.doubt;
    out += 11;
  }
}

}  // extern "C"
