// The simulated world: a yard with two aisles, a truck that drives round it, and a scanner. No drawing in here.
import { Cloud, Dice, NOISE, Single, advance, apart, look, speedSd, turnSd, wrap } from './locate.js';

export const STEP = 0.1;                                                 // seconds
export const YARD = { halfWidth: 16, halfHeight: 23, rackX: 3.6, rackY: 12.5, floorX: 11, floorY: 19 };

const list = (pairs) => pairs.map(([x, y]) => ({ x, y }));
export const MAPS = {
  ordinary: list([[13, -17], [13, -8.5], [13, -4], [13, 6.5], [13, 15], [4, -11], [4, -1], [4, 3.5], [4, 12], [9, 21], [-2, 21],
    [-10.5, 21], [-13, 12], [-13, 9], [-13, -2], [-13, -13.5], [-4, 8], [-4, -5.5], [-7, -21], [5.5, -21]]),
  mirrored: list([[13, 4], [13, 13.5], [4, 1.5], [4, 9], [6, 21]].flatMap(([x, y]) => [[x, y], [x, -y], [-x, y], [-x, -y]])),
};

export const twin = (p) => ({ x: -p.x, y: -p.y, heading: wrap(p.heading + Math.PI) });
export const free = (x, y, margin = 1) => Math.abs(x) <= YARD.floorX && Math.abs(y) <= YARD.floorY
  && (Math.abs(x) >= YARD.rackX + margin || Math.abs(y) >= YARD.rackY + margin);

const LOOP = { x: 8, y: 16.5, cruise: 3, push: 1.5, turn: 0.9, steer: 1.5, ahead: 4.5 };
const UP = 2 * LOOP.y, ACROSS = 2 * LOOP.x, ROUND = 2 * (UP + ACROSS);
const clamp = (v, low, high) => Math.min(high, Math.max(low, v));

export function loopPoint(along) {
  const a = along - ROUND * Math.floor(along / ROUND);
  if (a < UP) return { x: LOOP.x, y: a - LOOP.y };
  if (a < UP + ACROSS) return { x: LOOP.x - (a - UP), y: LOOP.y };
  if (a < 2 * UP + ACROSS) return { x: -LOOP.x, y: LOOP.y - (a - UP - ACROSS) };
  return { x: a - 2 * UP - ACROSS - LOOP.x, y: -LOOP.y };
}
function nearestOnLoop(p) {
  const x = clamp(p.x, -LOOP.x, LOOP.x), y = clamp(p.y, -LOOP.y, LOOP.y);
  let best = 0, least = Infinity;
  for (const a of [y + LOOP.y, UP + LOOP.x - x, UP + ACROSS + LOOP.y - y, 2 * UP + ACROSS + x + LOOP.x]) {
    const d = apart(loopPoint(a), p);
    if (d < least) { least = d; best = a; }
  }
  return best;
}

export class Truck {
  constructor(start) { this.put(start); }
  put(pose) {
    this.pose = { ...pose }; this.motion = { speed: 0, turn: 0 };
    const at = nearestOnLoop(pose), here = loopPoint(at), next = loopPoint(at + 1);
    this.way = (next.x - here.x) * Math.cos(pose.heading) + (next.y - here.y) * Math.sin(pose.heading) >= 0 ? 1 : -1;
  }
  drive(dt) {
    const m = this.motion, ahead = look(this.pose, loopPoint(nearestOnLoop(this.pose) + this.way * LOOP.ahead));
    const wanted = LOOP.cruise * (0.35 + 0.65 * Math.max(0, Math.cos(ahead.bearing)));
    m.speed += clamp(wanted - m.speed, -LOOP.push * dt, LOOP.push * dt);
    m.turn = clamp(LOOP.steer * ahead.bearing, -LOOP.turn, LOOP.turn);
    this.pose = advance(this.pose, m, dt);
  }
}

export function feel(real, noise, dice) {
  const speed = real.speed + speedSd(noise, real) * dice.bell();
  return { speed, turn: real.turn + turnSd(noise, real) * dice.bell() };
}

export function scan(from, posts, noise, dice) {
  const seen = [];
  for (const post of posts) {
    const real = look(from, post);
    if (real.range > noise.reach) continue;
    const range = Math.max(0, real.range + noise.range * dice.bell());
    seen.push({ range, bearing: wrap(real.bearing + noise.bearing * dice.bell()) });
  }
  return seen;
}

export function somewhere(from, away, dice) {
  let x, y;
  do { x = dice.between(-YARD.floorX, YARD.floorX); y = dice.between(-YARD.floorY, YARD.floorY); } while (!free(x, y) || apart({ x, y }, from) < away);
  return { x, y, heading: dice.between(-Math.PI, Math.PI) };
}

// One round: a truck, and both filters fed with the very same readings.
export class Round {
  constructor({ posts = MAPS.ordinary, seed = 1, size = 1000, noise = { ...NOISE }, single = {} } = {}) {
    this.posts = posts; this.noise = noise; this.world = new Dice(seed);
    this.truck = new Truck(somewhere({ x: 0, y: 0 }, 0, this.world));
    this.cloud = new Cloud({ size }, noise, YARD.halfWidth, YARD.halfHeight, seed + 1000003);
    this.single = new Single(single, noise, YARD.halfWidth, YARD.halfHeight);
    this.readings = []; this.measured = { speed: 0, turn: 0 };
  }
  know() { this.cloud.gather(this.truck.pose, 0.5, 0.1); this.single.gather(this.truck.pose, 0.5, 0.1); }
  forget() { this.cloud.scatter(); this.single.scatter(); }
  drop(away) { this.truck.put(somewhere(this.truck.pose, away, this.world)); }
  step() {
    this.truck.drive(STEP);
    this.measured = feel(this.truck.motion, this.noise, this.world);
    this.readings = scan(this.truck.pose, this.posts, this.noise, this.world);
    this.cloud.move(this.measured, STEP); this.cloud.weigh(this.readings, this.posts); this.cloud.renew(this.readings, this.posts);
    this.single.move(this.measured, STEP); this.single.weigh(this.readings, this.posts);
  }
}
