// Offline check of the particle filter in src/particle_filter.cpp.
//
// The Udacity simulator is not available on a CI runner, so this drives a car
// round a loop through the landmarks in data/map_data.txt, makes the noisy
// landmark observations the simulator would send (vehicle frame, 50 m range,
// 0.3 m noise), and runs init, prediction, updateWeights and resample with the
// same settings as src/main.cpp. It writes one row per step to
// results/pf_run.csv and prints the worst and mean errors of the best particle.
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "../src/particle_filter.h"

int main() {
  const double dt = 0.1, sensor_range = 50, v = 10.0, R = 15.0, straight = 240.0;
  double sigma_pos[3] = {0.3, 0.3, 0.01};
  double sigma_landmark[2] = {0.3, 0.3};
  Map map;
  if (!read_map_data("data/map_data.txt", map)) { std::fprintf(stderr, "no map\n"); return 1; }

  std::mt19937 gen(42);
  std::normal_distribution<double> n_lm(0.0, sigma_landmark[0]);
  std::normal_distribution<double> nx(0.0, sigma_pos[0]), ny(0.0, sigma_pos[1]), nt(0.0, sigma_pos[2]);

  // Stadium-shaped loop through the landmarks: east along y = 5, a right-hand
  // half turn, west along y = -25, another right-hand half turn, twice round.
  const double t_straight = straight / v, t_turn = M_PI * R / v;
  const double lap = 2 * (t_straight + t_turn);
  double x = 0, y = 5, th = 0;
  ParticleFilter pf;
  FILE *f = std::fopen("results/pf_run.csv", "w");
  if (!f) return 1;
  std::fprintf(f, "t,gt_x,gt_y,gt_theta,pf_x,pf_y,pf_theta,err_x,err_y,err_theta,n_obs\n");
  double prev_v = v, prev_yr = 0, max_ex = 0, max_ey = 0, max_et = 0, sum_e = 0;
  int steps = 0;
  for (double t = 0; t < 2 * lap; t += dt, ++steps) {
    double phase = std::fmod(t, t_straight + t_turn);
    double yaw_rate = phase < t_straight ? 0.0 : -v / R;
    if (steps == 0) {
      pf.init(x + nx(gen), y + ny(gen), th + nt(gen), sigma_pos);
    } else {
      pf.prediction(dt, sigma_pos, prev_v, prev_yr);
    }
    std::vector<LandmarkObs> obs;
    for (const auto &lm : map.landmark_list) {
      double dx = lm.x_f - x, dy = lm.y_f - y;
      if (std::hypot(dx, dy) > sensor_range) continue;
      LandmarkObs o;
      o.id = lm.id_i;
      o.x = std::cos(th) * dx + std::sin(th) * dy + n_lm(gen);
      o.y = -std::sin(th) * dx + std::cos(th) * dy + n_lm(gen);
      obs.push_back(o);
    }
    pf.updateWeights(sensor_range, sigma_landmark, obs, map);
    pf.resample();

    const Particle *best = &pf.particles[0];
    for (const auto &p : pf.particles) if (p.weight > best->weight) best = &p;
    double ex = std::fabs(best->x - x), ey = std::fabs(best->y - y);
    double et = std::fabs(std::remainder(best->theta - th, 2 * M_PI));
    max_ex = std::fmax(max_ex, ex); max_ey = std::fmax(max_ey, ey); max_et = std::fmax(max_et, et);
    sum_e += std::hypot(ex, ey);
    std::fprintf(f, "%.1f,%.3f,%.3f,%.4f,%.3f,%.3f,%.4f,%.4f,%.4f,%.5f,%zu\n", t, x, y, th,
                 best->x, best->y, best->theta, ex, ey, et, obs.size());

    // Move the true car with the control the filter will see next step.
    if (std::fabs(yaw_rate) < 1e-6) {
      x += v * dt * std::cos(th); y += v * dt * std::sin(th);
    } else {
      x += v / yaw_rate * (std::sin(th + yaw_rate * dt) - std::sin(th));
      y += v / yaw_rate * (std::cos(th) - std::cos(th + yaw_rate * dt));
      th += yaw_rate * dt;
    }
    prev_v = v; prev_yr = yaw_rate;
  }
  std::fclose(f);
  std::printf("steps %d\nmax_err_x %.4f\nmax_err_y %.4f\nmax_err_yaw %.5f\nmean_pos_err %.4f\n",
              steps, max_ex, max_ey, max_et, sum_e / steps);
  return 0;
}
