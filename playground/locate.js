// Two ways to find a truck on a map: one guess (Kalman) or many (particles).
// No drawing in here. The C++ in ../locate is the same code, and tests/page.test.mjs holds the two together.

const TAU = 2 * Math.PI;
export const wrap = (angle) => angle - TAU * Math.floor((angle + Math.PI) / TAU);
export const apart = (a, b) => Math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2);
const sinc = (a) => (Math.abs(a) < 1e-4 ? 1 - (a * a) / 6 : Math.sin(a) / a);
const sincSlope = (a) => (Math.abs(a) < 1e-4 ? -a / 3 : (Math.cos(a) - Math.sin(a) / a) / a);
const clamp = (v, low, high) => Math.min(high, Math.max(low, v));
const TIE = 1e-9;                  // closer than this is a tie, and the first one wins: rounding must not decide it

// Drive along an arc: its chord is speed * dt * sinc(half) long and points along heading + half.
export function advance(from, motion, dt) {
  const half = 0.5 * motion.turn * dt, chord = motion.speed * dt * sinc(half);
  return {
    x: from.x + chord * Math.cos(from.heading + half),
    y: from.y + chord * Math.sin(from.heading + half),
    heading: wrap(from.heading + 2 * half),
  };
}

// Range and bearing of a post, seen from a pose.
export function look(from, post) {
  const east = post.x - from.x, north = post.y - from.y;
  return { range: Math.sqrt(east * east + north * north), bearing: wrap(Math.atan2(north, east) - from.heading) };
}

// Seeded random numbers: sfc32 by Chris Doty-Humphrey (public domain). A seed gives the same run here and in C++.
export class Dice {
  constructor(seed) {
    this.a = 0x9e3779b9 | 0; this.b = 0x243f6a88 | 0; this.c = seed | 0; this.count = 1; this.spare = null;
    for (let i = 0; i < 16; i++) this.bits();
  }
  bits() {
    const out = (((this.a + this.b) | 0) + this.count) | 0;
    this.count = (this.count + 1) | 0;
    this.a = this.b ^ (this.b >>> 9);
    this.b = (this.c + (this.c << 3)) | 0;
    this.c = (((this.c << 21) | (this.c >>> 11)) + out) | 0;
    return out >>> 0;
  }
  even() { const high = this.bits() >>> 5, low = this.bits() >>> 6; return (high * 67108864 + low) / 9007199254740992; }
  between(low, high) { return low + (high - low) * this.even(); }
  pick(count) { return Math.floor(this.even() * count); }
  bell() {
    if (this.spare !== null) { const kept = this.spare; this.spare = null; return kept; }
    const radius = Math.sqrt(-2 * Math.log(1 - this.even())), angle = TAU * this.even();
    this.spare = radius * Math.sin(angle);
    return radius * Math.cos(angle);
  }
}

// Standard deviations of the sensors. Both filters use exactly this.
export const NOISE = {
  speedFloor: 0.05, speedShare: 0.05, turnFloor: 0.03, turnShare: 0.05,
  range: 0.25, bearing: 0.04, junk: 0.02, reach: 9, scanWorth: 1,
};
export const speedSd = (n, m) => n.speedFloor + n.speedShare * Math.abs(m.speed);
export const turnSd = (n, m) => n.turnFloor + n.turnShare * Math.abs(m.turn);
const toneOf = (n, readings) => (readings > n.scanWorth ? n.scanWorth / readings : 1);

// How likely a reading is, given its distance from the expected one in squared standard deviations.
export function density(surprise, n) {
  const bell = Math.exp(-0.5 * surprise) / (TAU * n.range * n.bearing);
  return (1 - n.junk) * bell + n.junk / (n.reach * TAU);
}

// Low-variance resampling: one random offset, then evenly spaced picks along the weights.
export function comb(weights, offset, teeth = weights.length) {
  const kept = new Int32Array(teeth), last = weights.length - 1;
  let covered = weights[0], at = 0;
  for (let tooth = 0; tooth < teeth; tooth++) {
    const height = (tooth + offset) / teeth;
    while (height >= covered && at < last) covered += weights[++at];
    kept[tooth] = at;
  }
  return kept;
}

export function worth(weights) {
  let squares = 0;
  for (const w of weights) squares += w * w;
  return 1 / squares;
}

export const CLOUD = { size: 1000, keepAbove: 0.5, fast: 0.3, healthy: 0.08, mostFresh: 0.25, tries: 5 };

// ---------------------------------------------------------------- many guesses

export class Cloud {
  constructor(settings, noise, halfWidth, halfHeight, seed) {
    this.set = { ...CLOUD, ...settings }; this.noise = noise; this.halfWidth = halfWidth; this.halfHeight = halfHeight;
    this.dice = new Dice(seed);
    this.allocate(this.set.size);
    this.scatter();
  }

  allocate(size) {
    this.x = new Float64Array(size); this.y = new Float64Array(size);
    this.heading = new Float64Array(size); this.weight = new Float64Array(size).fill(1 / size);
  }
  get size() { return this.x.length; }
  place(i, pose) { this.x[i] = pose.x; this.y[i] = pose.y; this.heading[i] = pose.heading; }

  gather(around, metres, radians) {
    const d = this.dice;
    for (let i = 0; i < this.size; i++) {
      this.x[i] = around.x + metres * d.bell();
      this.y[i] = around.y + metres * d.bell();
      this.heading[i] = wrap(around.heading + radians * d.bell());
    }
    this.weight.fill(1 / this.size);
    this.fit = this.set.healthy;
  }

  anywhere() {
    const x = this.dice.between(-this.halfWidth, this.halfWidth), y = this.dice.between(-this.halfHeight, this.halfHeight);
    return { x, y, heading: this.dice.between(-Math.PI, Math.PI) };
  }

  scatter() {
    for (let i = 0; i < this.size; i++) this.place(i, this.anywhere());
    this.weight.fill(1 / this.size);
    this.fit = this.set.healthy;
  }

  move(measured, dt) {
    const speedSpread = speedSd(this.noise, measured), turnSpread = turnSd(this.noise, measured), d = this.dice;
    for (let i = 0; i < this.size; i++) {
      const speed = measured.speed + speedSpread * d.bell(), turn = measured.turn + turnSpread * d.bell();
      const half = 0.5 * turn * dt, chord = speed * dt * sinc(half), middle = this.heading[i] + half;
      this.x[i] += chord * Math.cos(middle);
      this.y[i] += chord * Math.sin(middle);
      this.heading[i] = wrap(this.heading[i] + 2 * half);
    }
  }

  // How well a pose explains a scan: 1 if every reading sits exactly on a post.
  agreement(x, y, heading, readings, posts) {
    const n = this.noise, known = posts.length;
    if (!this.ranges || this.ranges.length !== known) { this.ranges = new Float64Array(known); this.bearings = new Float64Array(known); }
    const { ranges, bearings } = this;
    for (let j = 0; j < known; j++) {
      const dx = posts[j].x - x, dy = posts[j].y - y;
      ranges[j] = Math.sqrt(dx * dx + dy * dy);
      bearings[j] = NaN;
    }
    // Ten standard deviations out, the bell curve is lost in the rounding of the junk layer.
    const furthest = n.junk > 0 ? 100 : Infinity, highest = density(0, n);
    let product = 1;
    for (const seen of readings) {
      let least = furthest;
      for (let j = 0; j < known; j++) {
        const r = (seen.range - ranges[j]) / n.range;
        if (r * r >= least) continue;                               // the range alone rules this post out
        if (Number.isNaN(bearings[j])) bearings[j] = Math.atan2(posts[j].y - y, posts[j].x - x) - heading;
        const b = wrap(seen.bearing - bearings[j]) / n.bearing;
        least = Math.min(least, r * r + b * b);
      }
      product *= density(least, n) / highest;
    }
    return product;
  }

  weigh(readings, posts) {
    if (!readings.length || !posts.length) return;
    const tone = toneOf(this.noise, readings.length);
    let total = 0, average = 0;
    for (let i = 0; i < this.size; i++) {
      const agreed = this.agreement(this.x[i], this.y[i], this.heading[i], readings, posts);
      average += this.weight[i] * agreed;
      this.weight[i] *= agreed ** tone;
      total += this.weight[i];
    }
    for (let i = 0; i < this.size; i++) this.weight[i] = total > 0 ? this.weight[i] / total : 1 / this.size;
    this.fit += this.set.fast * (average ** (1 / readings.length) - this.fit);
  }

  freshShare() { return clamp(1 - this.fit / this.set.healthy, 0, this.set.mostFresh); }

  // A random pose that explains two of the readings by two posts the right distance apart.
  fromReadings(readings, posts) {
    const d = this.dice, seen = readings.length, known = posts.length;
    if (seen === 1 || known === 1) {
      const only = readings[d.pick(seen)], post = posts[d.pick(known)], around = d.between(-Math.PI, Math.PI);
      return { x: post.x + only.range * Math.cos(around), y: post.y + only.range * Math.sin(around), heading: wrap(around + Math.PI - only.bearing) };
    }
    const sideways = this.noise.bearing * this.noise.reach, slack = 3 * Math.sqrt(this.noise.range ** 2 + sideways ** 2);
    for (let attempt = 0; attempt < 200; attempt++) {
      const i = d.pick(seen), k = (i + 1 + d.pick(seen - 1)) % seen;
      const j = d.pick(known), l = (j + 1 + d.pick(known - 1)) % known;
      const ax = readings[i].range * Math.cos(readings[i].bearing), ay = readings[i].range * Math.sin(readings[i].bearing);
      const bx = readings[k].range * Math.cos(readings[k].bearing), by = readings[k].range * Math.sin(readings[k].bearing);
      const east = posts[l].x - posts[j].x, north = posts[l].y - posts[j].y;
      if (Math.abs(Math.sqrt((bx - ax) ** 2 + (by - ay) ** 2) - Math.sqrt(east * east + north * north)) > slack) continue;
      const heading = wrap(Math.atan2(north, east) - Math.atan2(by - ay, bx - ax)), c = Math.cos(heading), s = Math.sin(heading);
      const x = posts[j].x - c * ax + s * ay, y = posts[j].y - s * ax - c * ay;
      if (Math.abs(x) <= this.halfWidth && Math.abs(y) <= this.halfHeight) return { x, y, heading };
    }
    return this.anywhere();
  }

  fresh(readings, posts) {
    let best = null, most = 0;
    for (let i = 0; i < this.set.tries; i++) {
      const pose = this.fromReadings(readings, posts), agreed = this.agreement(pose.x, pose.y, pose.heading, readings, posts);
      if (!best || agreed > most * (1 + TIE)) { most = agreed; best = pose; }
    }
    return best;
  }

  copyFrom(kept) {
    const old = { x: this.x, y: this.y, heading: this.heading };
    this.allocate(kept.length);
    for (let i = 0; i < kept.length; i++) { this.x[i] = old.x[kept[i]]; this.y[i] = old.y[kept[i]]; this.heading[i] = old.heading[kept[i]]; }
  }

  // Resample if needed, and swap some guesses for fresh ones when the readings stop making sense.
  renew(readings, posts) {
    const share = readings.length && posts.length ? this.freshShare() : 0;
    if (share === 0 && worth(this.weight) >= this.set.keepAbove * this.size) return;
    this.copyFrom(comb(this.weight, this.dice.even()));
    if (share > 0) for (let i = 0; i < this.size; i++) if (this.dice.even() < share) this.place(i, this.fresh(readings, posts));
  }

  resize(size) { this.copyFrom(comb(this.weight, this.dice.even(), size)); }

  belief() {
    let x = 0, y = 0, c = 0, s = 0, xx = 0, xy = 0, yy = 0;
    for (let i = 0; i < this.size; i++) {
      const w = this.weight[i];
      x += w * this.x[i]; y += w * this.y[i]; c += w * Math.cos(this.heading[i]); s += w * Math.sin(this.heading[i]);
    }
    for (let i = 0; i < this.size; i++) {
      const w = this.weight[i], dx = this.x[i] - x, dy = this.y[i] - y;
      xx += w * dx * dx; xy += w * dx * dy; yy += w * dy * dy;
    }
    return { x, y, heading: Math.atan2(s, c), doubt: Math.sqrt(xx + yy), xx, xy, yy };
  }
}

// ---------------------------------------------------------------- one guess

const by3 = (f) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => f(i, j)));
const times = (a, b) => by3((i, j) => a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]);
const around = (a, p) => times(times(a, p), by3((i, j) => a[j][i]));      // a p a'

export const SINGLE = { gate: 13.816, fast: 0.6, alarm: 0.1, canRestart: true };

export class Single {
  constructor(settings, noise, halfWidth, halfHeight) {
    this.set = { ...SINGLE, ...settings }; this.noise = noise; this.halfWidth = halfWidth; this.halfHeight = halfHeight;
    this.restarts = 0; this.matches = [];
    this.scatter();
  }

  gather(pose, metres, radians) {
    this.pose = { ...pose }; this.refused = 0;
    this.spread = [[metres ** 2, 0, 0], [0, metres ** 2, 0], [0, 0, radians ** 2]];
  }
  scatter() { this.pose = { x: 0, y: 0, heading: 0 }; this.widen(); }
  widen() {
    this.refused = 0;
    this.spread = [[this.halfWidth ** 2 / 3, 0, 0], [0, this.halfHeight ** 2 / 3, 0], [0, 0, Math.PI ** 2 / 3]];
  }

  move(measured, dt) {
    const half = 0.5 * measured.turn * dt, middle = this.pose.heading + half, c = Math.cos(middle), s = Math.sin(middle);
    const reach = measured.speed * dt * sinc(half), perSpeed = dt * sinc(half);
    const stretch = measured.speed * dt * 0.5 * dt * sincSlope(half), swing = reach * 0.5 * dt;
    const bySpeed = [perSpeed * c, perSpeed * s, 0], byTurn = [stretch * c - swing * s, stretch * s + swing * c, dt];
    const vs = speedSd(this.noise, measured) ** 2, vt = turnSd(this.noise, measured) ** 2;
    this.pose = advance(this.pose, measured, dt);
    const moved = around([[1, 0, -reach * s], [0, 1, reach * c], [0, 0, 1]], this.spread);
    this.spread = by3((i, j) => moved[i][j] + vs * bySpeed[i] * bySpeed[j] + vt * byTurn[i] * byTurn[j]);
  }

  // Match a reading to the post that explains it best, and correct. Returns the post, or -1 if refused.
  correct(seen, posts, tone) {
    const P = this.spread, p = this.pose, vr = this.noise.range ** 2 / tone, vb = this.noise.bearing ** 2 / tone;
    let best = null, least = Infinity;
    posts.forEach((post, index) => {
      const e = look(p, post);
      if (e.range < 1e-6) return;
      const ux = (post.x - p.x) / e.range, uy = (post.y - p.y) / e.range;
      const h = [[-ux, -uy, 0], [uy / e.range, -ux / e.range, -1]];
      const ph = P.map((row) => h.map((k) => row[0] * k[0] + row[1] * k[1] + row[2] * k[2]));
      const cross = (k, l) => h[k][0] * ph[0][l] + h[k][1] * ph[1][l] + h[k][2] * ph[2][l];
      const s00 = cross(0, 0) + vr, s01 = cross(0, 1), s11 = cross(1, 1) + vb, det = s00 * s11 - s01 * s01;
      const r = seen.range - e.range, b = wrap(seen.bearing - e.bearing);
      const square = (s11 * r * r - 2 * s01 * r * b + s00 * b * b) / det, cost = square + Math.log(det);
      if (square > this.set.gate || cost >= least - TIE) return;
      least = cost;
      best = { index, h, r, b, gain: ph.map(([u, v]) => [(u * s11 - v * s01) / det, (v * s00 - u * s01) / det]) };
    });
    if (!best) return -1;
    const { h, r, b, gain } = best;
    this.pose = {
      x: p.x + gain[0][0] * r + gain[0][1] * b,
      y: p.y + gain[1][0] * r + gain[1][1] * b,
      heading: wrap(p.heading + gain[2][0] * r + gain[2][1] * b),
    };
    const left = around(by3((i, j) => (i === j ? 1 : 0) - gain[i][0] * h[0][j] - gain[i][1] * h[1][j]), P);
    this.spread = by3((i, j) => left[i][j] + vr * gain[i][0] * gain[j][0] + vb * gain[i][1] * gain[j][1]);
    return best.index;
  }

  weigh(readings, posts) {
    this.matches = [];
    if (!readings.length) return 0;
    const tone = toneOf(this.noise, readings.length);
    this.matches = readings.map((seen) => this.correct(seen, posts, tone));
    const refused = this.matches.filter((m) => m < 0).length;
    this.refused += this.set.fast * (refused / readings.length - this.refused);
    if (this.set.canRestart && this.refused > this.set.alarm) { this.widen(); this.restarts++; }
    return refused;
  }

  belief() {
    const P = this.spread;
    return { ...this.pose, doubt: Math.sqrt(P[0][0] + P[1][1]), xx: P[0][0], xy: P[0][1], yy: P[1][1] };
  }
}
