<p align="center"><img src="assets/banner.svg" width="100%" alt="Particle Filter: Finding a kidnapped car on a map with weighted guesses"></p>

A car has been moved somewhere on a known map. It has a rough GPS fix, its own wheel and yaw-rate readings, and range readings to nearby landmarks. This filter scatters guesses ("particles") around the GPS fix, moves them all the way the car moved, scores each one by how well its view of the landmarks matches what the car actually sees, and keeps the best. After a few steps the survivors sit on top of the true position.

Unlike a Kalman filter, nothing here assumes the belief is a single bell curve, so it copes with ambiguous places and sharp turns.

### How it works

```mermaid
flowchart LR
    G["GPS fix<br/>x, y, θ"] --> I["Init<br/>N particles<br/>with Gaussian noise"]
    I --> P["Predict<br/>bicycle motion model<br/>velocity, yaw rate, dt"]
    P --> T["Transform each<br/>observation to map frame"]
    T --> A["Associate<br/>nearest landmark"]
    A --> W["Weight<br/>multivariate Gaussian<br/>likelihood"]
    W --> S["Resample<br/>discrete distribution<br/>by weight"]
    S --> P
    S --> B(["Best particle"])
```

### Result

<table>
<tr><td width="80%" align="center"><img src="Particle_filter_output.png" width="100%" alt="Simulator run: the blue circle (best particle) tracks the car to the end of the course"><br><sub>Simulator run: the blue circle (best particle) tracks the car to the end of the course</sub></td></tr>
</table>

### Run it

```bash
git clone https://github.com/sharathsrini/Particle-Filter.git
cd Particle-Filter
./install-ubuntu.sh     # or install-mac.sh
./build.sh && ./run.sh  # then start the term 2 simulator, kidnapped vehicle project
```

### Files

| File | What it does |
|---|---|
| [`src/particle_filter.cpp`](src/particle_filter.cpp) | `init`, `prediction`, `dataAssociation`, `updateWeights`, `resample` |
| [`src/helper_functions.h`](src/helper_functions.h) | Distance, error and map-reading helpers |
| [`data/map_data.txt`](data/map_data.txt) | Landmark map: x, y, id |

Built during the Udacity Self-Driving Car Engineer Nanodegree; the simulator and scaffolding are Udacity's, the filter is mine.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
