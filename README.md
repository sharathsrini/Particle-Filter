<p align="center"><a href="https://sharathsrini.github.io/lost/"><img src="docs/lost.gif" width="100%" alt="The same yard drawn twice. The truck is picked up and dropped in the other aisle. On the right the cloud of guesses finds it at once. On the left the single guess keeps looking. Then the aisles become mirror images: the cloud splits in two."></a></p>

<h3 align="center"><a href="https://sharathsrini.github.io/lost/">Try it: pick up the truck and lose it →</a></h3>

# Where am I?

A truck has a map of posts and a scanner that measures the way to each post it sees. It has no GPS, and the posts look alike. Two programs try to keep track of it:

- A **Kalman filter** holds one guess and an ellipse of doubt around it.
- A **particle filter** holds many guesses and lets the readings decide which survive.

While nothing goes wrong, you cannot tell them apart. Pick the truck up, set it down somewhere else, and you can. Both get exactly the same readings. The picture shows one run, picked because it is clear. How often each filter finds the truck is measured below.

<!-- limits:start -->
## Where it breaks

Every line below is 200 runs, seeds 1 to 200, in the simulated yard of the page. "Found" means less than a metre off for the last three seconds of the run. A count comes with the 95% range for the true rate. Other numbers are a median, with the range of the middle 80% of runs. `python3 examples/limits.py` prints all of it.

### Picked up and set down at least 8 m away

The truck then drives for 30 seconds. How often is it found?

| Particles | Fresh guesses fit the readings | Seconds needed | Fresh guesses are blind | Seconds needed |
| --- | --- | --- | --- | --- |
| 20 | 200 (98 to 100%) | 1.1 (0.5 to 4.2) | 11 (3 to 10%) | 14.3 (5.1 to 22.5) |
| 50 | 200 (98 to 100%) | 1.1 (0.5 to 4.8) | 27 (9 to 19%) | 14.6 (5.6 to 23.2) |
| 100 | 200 (98 to 100%) | 1.2 (0.5 to 4.2) | 31 (11 to 21%) | 13.9 (4.5 to 22.9) |
| 200 | 200 (98 to 100%) | 1.1 (0.6 to 3.1) | 63 (26 to 38%) | 10.7 (2.9 to 24.3) |
| 500 | 200 (98 to 100%) | 1.1 (0.6 to 2.7) | 115 (51 to 64%) | 12.6 (3.7 to 22.2) |
| 1,000 | 200 (98 to 100%) | 1.0 (0.6 to 2.7) | 152 (70 to 81%) | 10.0 (3.2 to 21.9) |
| 2,000 | 200 (98 to 100%) | 1.0 (0.6 to 2.6) | 182 (86 to 94%) | 7.8 (2.2 to 19.1) |

Without any fresh guesses, 1,000 particles found it in 0 of 200 runs. Resampling only copies guesses that already exist, and none of them is near the truck.

A blind guess must land close to the truck and point the right way, so it takes many of them. A guess worked out from two readings needs far less luck. **The way fresh guesses are made mattered more than how many particles there are.**

The Kalman filter found the truck in 143 runs (65 to 77%) with its restart, after 10.8 (2.0 to 22.8) seconds, and in 0 without it. Its formulas are straight lines drawn at its one guess. When the ellipse is as big as the yard, that guess is far from the truth and the lines point the wrong way. The restart goes off when the filter refuses too many readings. We tried 5 alarm levels, which gave 143, 143, 119, 83, 36 runs found, and none beats the one we use.

### A yard that looks the same from both ends

The yard is mirrored both ways and the truck is dropped again. Both aisles explain every reading equally well, so the right answer is "one of these two".

| Particles | Both aisles, after 10 s | Both aisles, after 60 s | Only the right one, after 60 s | Only the wrong one, after 60 s |
| --- | --- | --- | --- | --- |
| 20 | 2 (0 to 4%) | 0 (0 to 2%) | 107 (47 to 60%) | 93 (40 to 53%) |
| 100 | 21 (7 to 16%) | 2 (0 to 4%) | 116 (51 to 65%) | 82 (34 to 48%) |
| 300 | 67 (27 to 40%) | 25 (9 to 18%) | 89 (38 to 51%) | 86 (36 to 50%) |
| 1,000 | 138 (62 to 75%) | 107 (47 to 60%) | 49 (19 to 31%) | 44 (17 to 28%) |
| 2,000 | 160 (74 to 85%) | 145 (66 to 78%) | 28 (10 to 20%) | 27 (9 to 19%) |

With endless particles both aisles would stay. With a real number, one gets lost in the end. Resampling is a lottery, and with no reading to tell the aisles apart, one of them slowly wins by luck.

The Kalman filter cannot say "one of these two". After 60 seconds it was in the right aisle in 94 runs (40 to 54%) and in the wrong one in 106 runs (46 to 60%). When it was wrong it was 26 (24 to 32) metres off, and thought it was off by 0.09 (0.08 to 0.09).

A yard with one mirror did not fool the cloud: 1,000 particles found the truck in 200 runs (98 to 100%), because the scanner can tell left from right.

### Too little noise

Nobody touches the truck here. For 60 seconds the filters are told that wheels and gyro never err, and recovery is off.

| Told about the wheels | Filter | Found | Off by, metres | Thinks it is off by |
| --- | --- | --- | --- | --- |
| the truth | 300 particles | 200 (98 to 100%) | 0.06 (0.04 to 0.07) | 0.09 (0.08 to 0.09) |
| the truth | Kalman | 200 (98 to 100%) | 0.06 (0.04 to 0.07) | 0.09 (0.08 to 0.09) |
| they are perfect | 300 particles | 38 (14 to 25%) | 1.85 (0.66 to 3.06) | 0.00 (0.00 to 0.00) |
| they are perfect | Kalman | 60 (24 to 37%) | 1.26 (0.46 to 2.65) | 0.02 (0.02 to 0.02) |

With no noise to spread them, copies of a guess stay copies. After some resampling, all 300 particles are the same one. It cannot move closer to the truth, and a cloud with no width reports no doubt.

### A surprise: recovery can lose a truck that was never lost

Nobody touches the truck here either. For 60 seconds the filters, one with 300 particles, are told the scanner is better than it is.

| Told about the scanner | Particles, recovery on | Particles, recovery off | Kalman, restart on | Kalman, restart off |
| --- | --- | --- | --- | --- |
| the truth | 200 (98 to 100%) | 200 (98 to 100%) | 199 (97 to 100%) | 200 (98 to 100%) |
| 30% less noise than it has | 180 (85 to 93%) | 200 (98 to 100%) | 179 (84 to 93%) | 200 (98 to 100%) |
| half the noise it has | 1 (0 to 3%) | 200 (98 to 100%) | 64 (26 to 39%) | 200 (98 to 100%) |

Ordinary readings now look too bad to be true. The alarm goes off, and good guesses are thrown out for random ones, again and again. With recovery off, both filters shrug off the same mistake. If you add recovery to a filter, be generous with the sensor noise.

### Computing time

| Filter | Microseconds per step |
| --- | --- |
| Kalman | 3.3 (2.3 to 4.3) |
| 20 particles | 9.3 (6.7 to 14.0) |
| 50 particles | 21.2 (16.7 to 25.3) |
| 100 particles | 41.7 (33.1 to 49.4) |
| 200 particles | 83.6 (65.8 to 97.8) |
| 500 particles | 207.8 (164.0 to 245.8) |
| 1,000 particles | 411.9 (327.3 to 490.9) |
| 2,000 particles | 827.3 (663.6 to 984.3) |

Every guess checks every reading against the posts, so time grows with the number of guesses. This was measured on one thread of the machine that made this table; yours will differ.

### Where the Kalman filter is the better choice

If the truck starts at a known place and nobody carries it, use the Kalman filter. Over 60 seconds of plain driving it was off by 0.055 (0.042 to 0.073) metres, and 1,000 particles were off by 0.055 (0.043 to 0.072). It needed about 125 times less computing.

Small surprises do not hurt it either. Shoved by 1 m, with its restart switched off, it recovered in 200 runs (98 to 100%). At 2 m it was 196 (95 to 99%), at 3 m 148 (68 to 80%), and at 4 m 115 (51 to 64%).
<!-- limits:end -->

## How it works

Ten times a second, both filters do the same two things. The third step is only for particles.

1. **Move.** The wheels and the gyro report a speed and a turn rate. Every guess drives that arc, each with slightly different errors. The Kalman filter drives its one guess and stretches the ellipse.
2. **Weigh.** The scanner reports ranges and bearings, with no names on them. Each reading is matched to the post that explains it best. A guess that explains the scan well gains weight. The Kalman filter shifts its guess, or refuses a reading that lies too far out.
3. **Resample.** Good guesses are copied, bad ones are dropped. This uses low-variance resampling, and only happens when the weights have become uneven.

Both have a way back when the readings stop making sense. The particle filter swaps up to a quarter of its guesses for random ones that explain two of the current readings. The Kalman filter widens its ellipse to the whole yard and starts again, because a wide ellipse is the only way it can say "anywhere".

Two choices matter for a fair comparison. A whole scan counts as one reading's worth of evidence, for both filters. And the Kalman filter's alarm is tuned in its favour.

**Why mirror images, and not just one mirror?** A single mirror swaps left and right, and the scanner can tell left from right. A yard that is mirrored both ways also looks the same after half a turn. That is what fools it.

The equations are from Thrun, Burgard and Fox, *Probabilistic Robotics*: motion in 5.3, likelihood in 6.3 and 6.6, the Kalman filter in 7.5, resampling in 4.3, and recovery in 8.3. The comments in the code say where each one is used and where it departs from the book.

## Use it

```cpp
#include "locate/round.hpp"
using namespace locate;

Yard yard = Yard::ordinary();
Cloud cloud({}, Noise{}, yard.half_width, yard.half_height, /*seed=*/1);

cloud.move({3.0, 0.1}, 0.1);          // speed, turn rate, seconds
cloud.weigh(readings, yard.posts);    // readings: {range, bearing} each
cloud.renew(readings, yard.posts);
Belief b = cloud.belief();            // b.pose, and b.doubt in metres
```

`Single` is the Kalman filter and has the same `move`, `weigh` and `belief`. The library is plain C++17 and needs nothing else.

```bash
python3 -m http.server -d playground              # the page, on http://localhost:8000
cmake -B build && cmake --build build             # the library
pip install -r tests/requirements.txt
python3 -m pytest tests                           # formulas against scipy, exact grids and brute force
node --test tests/page.test.mjs                   # the page's code against the C++, step by step
python3 examples/limits.py                        # every number above, in a few minutes
```

| Folder | What is in it |
|---|---|
| [`locate/`](locate) | The library: the cloud, the Kalman filter, the yard and the truck |
| [`playground/`](playground) | The page. `locate.js` and `yard.js` hold the algorithm, `app.js` only draws |
| [`examples/`](examples) | `limits.py` measures, `record.mjs` makes the pictures |
| [`tests/`](tests) | Tests for all of it, also run by [GitHub Actions](.github/workflows/test.yml) |

## Credits

Written by [Sharath Srinivasan](https://github.com/sharathsrini). MIT licence. The random number generator is sfc32 by Chris Doty-Humphrey (public domain).

Earlier versions of this repository, from 2018, were a project in the Udacity Self-Driving Car Engineer Nanodegree. They used Udacity's starter code, simulator link and map (MIT, © Udacity, Inc.). None of that is left here, but it is all in the git history. The University of Texas has a good general [interactive explainer of particle filters](https://amrl.cs.utexas.edu/interactive-particle-filters/).
