// Runs many rounds and prints one line of numbers per round. limits.py turns them into tables.
//   bench key=value ...
#include <chrono>
#include <cstdio>
#include <map>
#include <string>
#include <thread>

#include "locate/round.hpp"

using namespace locate;

namespace {

std::map<std::string, std::string> options = {
    {"yard", "ordinary"}, {"start", "know"}, {"runs", "200"}, {"seed", "1"}, {"size", "1000"}, {"fresh", "readings"},
    {"warm", "2"}, {"event", "none"}, {"metres", "8"}, {"seconds", "30"}, {"restart", "1"}, {"alarm", "0.1"},
    {"fast", "0.6"}, {"told_reading", "1"}, {"told_motion", "1"}, {"mark", "0"}, {"threads", "4"}, {"job", "rounds"}};

double number(const char* key) { return std::stod(options.at(key)); }

Yard yard() {
  const std::string& name = options.at("yard");
  return name == "mirrored" ? Yard::mirrored() : name == "one_mirror" ? Yard::one_mirror() : Yard::ordinary();
}

RoundSettings settings(int run) {
  RoundSettings s;
  s.seed = static_cast<std::uint32_t>(number("seed")) + run;
  s.cloud.size = static_cast<int>(number("size"));
  const std::string& fresh = options.at("fresh");
  s.cloud.fresh = fresh == "none" ? Fresh::kNone : fresh == "anywhere" ? Fresh::kAnywhere : Fresh::kReadings;
  s.single.can_restart = number("restart") != 0;
  s.single.alarm = number("alarm");
  s.single.fast = number("fast");
  s.told.range *= number("told_reading");
  s.told.bearing *= number("told_reading");
  for (double* sd : {&s.told.speed_floor, &s.told.speed_share, &s.told.turn_floor, &s.told.turn_share}) *sd *= number("told_motion");
  return s;
}

// The place that looks exactly the same in the mirrored yard: half a turn round the middle.
Pose twin(const Pose& p) { return {-p.x, -p.y, wrap(p.heading + kPi)}; }

struct Track {                       // how one filter did
  double lost_at = -1;               // last moment it was more than a metre off
  double error = 0, claim = 0;       // averages over the last ten seconds
  void note(double t, double off, double doubt, bool late, double share) {
    if (off > 1) lost_at = t;
    if (late) { error += off * share; claim += doubt * share; }
  }
};

std::string one_round(int run) {
  Round r(yard(), settings(run));
  if (options.at("start") == "know") r.know(); else r.forget();
  const int warm = static_cast<int>(std::lround(number("warm") / Round::kStep));
  const int steps = static_cast<int>(std::lround(number("seconds") / Round::kStep));
  const int mark = static_cast<int>(std::lround(number("mark") / Round::kStep));
  for (int i = 0; i < warm; ++i) r.step();
  if (options.at("event") == "drop") r.drop(number("metres"));
  if (options.at("event") == "shove") r.shove(number("metres"));
  Track one, many;
  double here[2] = {}, there[2] = {}, worthwhile = 0;
  int single_here[2] = {}, single_there[2] = {};
  const int restarts = r.single.restarts();
  const int tail = std::min(steps, 100);
  for (int i = 1; i <= steps; ++i) {
    r.step();
    const double t = i * Round::kStep;
    const Belief a = r.single.belief(), b = r.cloud.belief();
    one.note(t, apart(a.pose, r.truck.pose()), a.doubt, i > steps - tail, 1.0 / tail);
    many.note(t, apart(b.pose, r.truck.pose()), b.doubt, i > steps - tail, 1.0 / tail);
    worthwhile += worth(r.cloud.guesses()) / steps;
    for (int k = 0; k < 2; ++k) {
      if (i != (k == 0 ? mark : steps)) continue;
      const Pose other = twin(r.truck.pose());
      for (const Guess& g : r.cloud.guesses()) {
        if (apart(g.pose, r.truck.pose()) < 1.5) here[k] += g.weight;
        if (apart(g.pose, other) < 1.5) there[k] += g.weight;
      }
      single_here[k] = apart(a.pose, r.truck.pose()) < 1.5;
      single_there[k] = apart(a.pose, other) < 1.5;
    }
  }
  char line[400];
  std::snprintf(line, sizeof line, "%d,%.1f,%.6f,%.6f,%d,%.1f,%.6f,%.6f,%.2f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d", run, one.lost_at,
                one.error, one.claim, r.single.restarts() - restarts, many.lost_at, many.error, many.claim, worthwhile,
                here[0], there[0], here[1], there[1], single_here[0], single_there[0], single_here[1], single_there[1]);
  return line;
}

void rounds() {
  const int runs = static_cast<int>(number("runs")), workers = static_cast<int>(number("threads"));
  std::vector<std::string> lines(runs);
  std::vector<std::thread> pool;
  for (int w = 0; w < workers; ++w)
    pool.emplace_back([&, w] { for (int i = w; i < runs; i += workers) lines[i] = one_round(i); });
  for (std::thread& t : pool) t.join();
  std::puts("run,k_lost_at,k_error,k_claim,k_restarts,c_lost_at,c_error,c_claim,c_worth,c_here1,c_there1,c_here2,c_there2,k_here1,k_there1,k_here2,k_there2");
  for (const std::string& line : lines) std::puts(line.c_str());
}

// Microseconds per step for each filter, one line per run, on one thread.
void times() {
  using Clock = std::chrono::steady_clock;
  std::puts("run,kalman_us,cloud_us");
  for (int run = 0; run < static_cast<int>(number("runs")); ++run) {
    Round r(yard(), settings(run));
    r.know();
    const int steps = static_cast<int>(std::lround(number("seconds") / Round::kStep));
    double single = 0, cloud = 0;
    for (int i = 0; i < steps; ++i) {
      r.step();                       // makes the readings; the filters are then timed on copies
      Single s = r.single;
      Cloud c = r.cloud;
      const auto t0 = Clock::now();
      s.move(r.measured, Round::kStep);
      s.weigh(r.readings, r.yard.posts);
      const auto t1 = Clock::now();
      c.move(r.measured, Round::kStep);
      c.weigh(r.readings, r.yard.posts);
      c.renew(r.readings, r.yard.posts);
      const auto t2 = Clock::now();
      single += std::chrono::duration<double, std::micro>(t1 - t0).count() / steps;
      cloud += std::chrono::duration<double, std::micro>(t2 - t1).count() / steps;
    }
    std::printf("%d,%.4f,%.4f\n", run, single, cloud);
  }
}

}  // namespace

int main(int count, char** words) {
  for (int i = 1; i < count; ++i) {
    const std::string word = words[i];
    const auto cut = word.find('=');
    if (cut == std::string::npos || !options.count(word.substr(0, cut))) {
      std::fprintf(stderr, "unknown option: %s\n", words[i]);
      return 2;
    }
    options[word.substr(0, cut)] = word.substr(cut + 1);
  }
  options.at("job") == "times" ? times() : rounds();
}
