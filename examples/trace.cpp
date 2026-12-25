// Prints one short round as JSON, so that the browser page's code can be checked against this library.
//   trace yard seed size steps
#include <cstdio>
#include <cstdlib>
#include <string>

#include "locate/round.hpp"

int main(int count, char** words) {
  using namespace locate;
  if (count != 5) return 2;
  RoundSettings settings;
  settings.seed = std::strtoul(words[2], nullptr, 10);
  settings.cloud.size = std::atoi(words[3]);
  Round round(std::string(words[1]) == "mirrored" ? Yard::mirrored() : Yard::ordinary(), settings);
  round.know();
  const int steps = std::atoi(words[4]);
  std::printf("[");
  for (int i = 0; i < steps; ++i) {
    if (i == steps / 3) round.drop(8);
    if (i == 2 * steps / 3) round.forget();
    round.step();
    const Pose& t = round.truck.pose();
    const Belief a = round.single.belief(), b = round.cloud.belief();
    std::printf("%s\n[%.17g,%.17g,%.17g,%zu,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g]", i ? "," : "",
                t.x, t.y, t.heading, round.readings.size(), a.pose.x, a.pose.y, a.pose.heading, a.doubt, round.single.restarts(),
                b.pose.x, b.pose.y, b.pose.heading, b.doubt, round.cloud.fit(), worth(round.cloud.guesses()));
  }
  std::printf("]\n");
}
