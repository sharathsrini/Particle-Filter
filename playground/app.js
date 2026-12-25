// Draws the yard twice and wires up the controls. The filters live in locate.js, the world in yard.js.
import { NOISE, advance, apart, wrap } from './locate.js';
import { MAPS, Round, STEP, YARD, free, somewhere, twin } from './yard.js';

const $ = (id) => document.getElementById(id);
const COLOUR = { bg: '#0b0e13', truth: '#f1f3f7', belief: '#6ea0ff', wrong: '#ff6a5e', post: '#c5ccd8' };
const SIZES = [20, 50, 100, 200, 500, 1000, 2000], ERRORS = [0.4, 1, 2, 3, 4, 6];
const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;
const metres = (m) => `${m.toFixed(m < 10 ? 1 : 0)} m`;

let round, clock, map = 'ordinary', gone, history, held = null, running = true, speed = 1, story, touched = false;
const posts = () => MAPS[map].filter((_, i) => !gone.has(i));

// ---------------------------------------------------------------- the round

function begin(seed = Number(new URLSearchParams(location.search).get('seed')) || Math.floor(Math.random() * 1e9)) {
  gone = new Set(); history = []; clock = 0; held = null; story = null;
  round = new Round({ posts: MAPS[map], seed, size: SIZES[$('size').value], noise: { ...NOISE } });
  setNoise(); setDefences();
  round.know();
  for (let i = 0; i < 60; i++) tick();
  refreshPosts();
}

function setNoise() {
  const times = ERRORS[$('noise').value];
  Object.assign(round.noise, { range: NOISE.range * times, bearing: NOISE.bearing * times });
}
function setDefences() {
  round.single.set.canRestart = $('restart').getAttribute('aria-checked') === 'true';
  round.cloud.set.mostFresh = $('fresh').getAttribute('aria-checked') === 'true' ? 0.25 : 0;
}

function tick() {
  round.step();
  clock += STEP;
  const truth = round.truck.pose, one = round.single.belief(), many = round.cloud.belief();
  history.push([apart(one, truth), one.doubt, apart(many, truth), many.doubt]);
  if (history.length > 400) history.shift();
  watch(truth, one);
  speak();
}

// How much of the cloud is near the truck, and how much is near the place that looks just like it.
function shares(truth) {
  const other = twin(truth), { x, y, weight } = round.cloud;
  let here = 0, there = 0;
  for (let i = 0; i < x.length; i++) {
    if (Math.hypot(x[i] - truth.x, y[i] - truth.y) < 2) here += weight[i];
    else if (Math.hypot(x[i] - other.x, y[i] - other.y) < 2) there += weight[i];
  }
  return [here, there];
}

// ---------------------------------------------------------------- one line about what just happened

let nextWord = 0;
const waiting = [];
function say(text) { waiting.length = 0; $('says').textContent = text; nextWord = clock + 2.5; }
function later(text) { waiting.push(text); }
function speak() {
  if (!waiting.length || clock < nextWord) return;
  $('says').textContent = waiting.shift();
  nextWord = clock + 3.5;
}

// After the truck was moved or the filters were told nothing, follow how each of them gets on.
function follow() { story = { since: clock, guesses: round.single.restarts, one: 0, many: 0, split: 0, stuck: 0, single: 0, told: new Set() }; }
function watch(truth, one) {
  if (!story) return;
  const s = story, once = (key, text) => { if (!s.told.has(key)) { s.told.add(key); later(text); } };
  const [here, there] = shares(truth), took = (n) => Math.max(0.1, clock - s.since - n * STEP).toFixed(1);
  const guesses = round.single.restarts - s.guesses, off = apart(one, truth), mirror = map === 'mirrored' && apart(one, twin(truth)) < 1.5;
  s.one = off < 1 ? s.one + 1 : 0;
  s.many = here > 0.8 ? s.many + 1 : 0;
  s.split = here > 0.15 && there > 0.15 ? s.split + 1 : 0;
  s.single = here > 0.95 || there > 0.95 ? s.single + 1 : 0;

  if (s.split === 15 && !s.told.has('split')) {
    if (!mirror && off >= 1) s.told.add('unsettled');
    once('split', mirror && one.doubt < 1 ? 'Two places fit equally well, so the cloud keeps both. The Kalman filter picked one, and it is the wrong one.'
      : off < 1 ? 'Two places fit equally well, so the cloud keeps both. The Kalman filter picked one. This time it guessed right.'
        : 'Two places fit equally well, so the cloud keeps both. The Kalman filter can only hold one, and has not settled yet.');
  }
  s.stuck = off < 1.5 || mirror ? s.stuck + 1 : 0;
  if (s.told.has('unsettled') && s.split && s.stuck === 20 && !s.told.has('settled')) {
    once('settled', mirror ? `The Kalman filter has now settled in the wrong aisle, and thinks it is ${metres(one.doubt)} off.` : 'The Kalman filter has now settled too. This time it guessed right.');
  }
  if (s.told.has('split') && s.single > 20) {
    once('forgot', there > 0.95 ? 'The cloud has let one of its two ideas die out, and kept the wrong one. More particles hold both for longer.'
      : 'One of the two ideas died out by chance. The cloud kept the right one, but it was a coin toss.');
  }
  if (!s.told.has('split') && s.many === 10 && s.one === 0 && !s.told.has('many')) {
    once('many', `The cloud found the truck in ${took(10)} s. The Kalman filter is still ${metres(off)} off${guesses > 1 ? `, on guess ${guesses}` : ' and sticks to its story'}.`);
  }
  if (!s.told.has('split') && s.one === 20 && !s.told.has('one')) {
    once('one', guesses > 1 ? `The Kalman filter found it too, after ${took(20)} s and ${guesses} guesses, one at a time.`
      : s.many > 10 ? 'Both have it. The Kalman filter was lucky, or the truck did not go far.' : 'The Kalman filter was first this time.');
  }
  if (map === 'mirrored' && !s.told.has('split') && s.single > 25 && there > 0.95) {
    once('fooled', 'The cloud found the twin place first and settled there. It is wrong, and has no way to know.');
  }
}

// ---------------------------------------------------------------- drawing

const canvas = $('yard'), g = canvas.getContext('2d'), chart = $('chart'), q = chart.getContext('2d');
const view = { zoom: 10, middle: [0, 0], y: 0, width: 0 };
const shown = { wide: 1, narrow: 1 };

function fit(element, context) {
  const ratio = devicePixelRatio || 1, w = element.clientWidth, h = element.clientHeight;
  if (element.width !== Math.round(w * ratio) || element.height !== Math.round(h * ratio)) { element.width = Math.round(w * ratio); element.height = Math.round(h * ratio); }
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  return [w, h];
}

function draw(ahead) {
  const [w, h] = fit(canvas, g);
  Object.assign(view, { width: w, y: h / 2, middle: [w / 4, (3 * w) / 4], zoom: Math.min(w / 2 / (2 * YARD.halfWidth + 1.5), h / (2 * YARD.halfHeight + 1.5)) });
  g.clearRect(0, 0, w, h);
  const truth = held ? held.pose : advance(round.truck.pose, round.truck.motion, ahead);
  for (const side of [0, 1]) {
    g.save();
    g.beginPath(); g.rect(side * (w / 2), 0, w / 2, h); g.clip();
    const X = (x) => view.middle[side] + x * view.zoom, Y = (y) => view.y - y * view.zoom;
    drawYard(X, Y);
    if (!held) for (const r of round.readings) line(X, Y, truth, along(truth, r), 'rgba(241,243,247,.13)', 1);
    drawTruck(X, Y, truth, COLOUR.truth, true);
    if (side === 0) drawSingle(X, Y, truth, ahead); else drawCloud(X, Y, ahead);
    if (held || !touched) drawHandle(X, Y, truth);
    g.restore();
  }
}

const along = (pose, r) => ({ x: pose.x + r.range * Math.cos(pose.heading + r.bearing), y: pose.y + r.range * Math.sin(pose.heading + r.bearing) });

function line(X, Y, a, b, colour, width, dash = []) {
  g.strokeStyle = colour; g.lineWidth = width; g.setLineDash(dash);
  g.beginPath(); g.moveTo(X(a.x), Y(a.y)); g.lineTo(X(b.x), Y(b.y)); g.stroke();
  g.setLineDash([]);
}

function drawYard(X, Y) {
  const z = view.zoom, block = (x, y, w, h) => { g.beginPath(); g.roundRect(X(x), Y(y + h), w * z, h * z, 4); g.fill(); };
  g.fillStyle = 'rgba(255,255,255,.022)'; block(-YARD.halfWidth, -YARD.halfHeight, 2 * YARD.halfWidth, 2 * YARD.halfHeight);
  g.fillStyle = 'rgba(255,255,255,.055)';
  block(-YARD.rackX, -YARD.rackY, 2 * YARD.rackX, 2 * YARD.rackY);
  for (const x of [-YARD.halfWidth, 13.6]) block(x, -17.5, 2.4, 35);
  const r = Math.max(2.4, 0.3 * z);
  MAPS[map].forEach((post, i) => {
    g.beginPath(); g.arc(X(post.x), Y(post.y), gone.has(i) ? r + 1 : r, 0, 7);
    if (gone.has(i)) { g.strokeStyle = 'rgba(197,204,216,.4)'; g.lineWidth = 1; g.setLineDash([2, 3]); g.stroke(); g.setLineDash([]); } else { g.fillStyle = COLOUR.post; g.fill(); }
  });
}

function drawTruck(X, Y, pose, colour, solid) {
  const z = Math.max(view.zoom, 7.5);
  g.save(); g.translate(X(pose.x), Y(pose.y)); g.rotate(-pose.heading);
  g.fillStyle = g.strokeStyle = colour; g.lineWidth = 2;
  g.beginPath(); g.roundRect(-0.8 * z, -0.95 * z, 3.4 * z, 1.9 * z, 0.35 * z);
  g.globalAlpha = solid ? 1 : 0.28; g.fill();
  g.globalAlpha = 1; if (!solid) g.stroke();
  g.beginPath(); g.roundRect(1.35 * z, -0.75 * z, 0.75 * z, 1.5 * z, 0.18 * z);
  g.fillStyle = solid ? '#39414f' : colour; g.globalAlpha = solid ? 1 : 0.6; g.fill();
  g.restore();
}

function drawHandle(X, Y, pose) {
  const x = X(pose.x), y = Y(pose.y), beat = calm || held ? 0.5 : 0.5 + 0.5 * Math.sin(performance.now() / 350);
  g.strokeStyle = `rgba(241,243,247,${0.35 + 0.4 * beat})`; g.lineWidth = 2;
  g.beginPath(); g.arc(x, y, Math.max(24, 3.2 * view.zoom) + 5 * beat, 0, 7); g.stroke();
  if (held) return;
  g.fillStyle = COLOUR.truth; g.font = '700 14px "Nunito Sans",sans-serif'; g.textAlign = 'center';
  g.strokeStyle = COLOUR.bg; g.lineWidth = 5; g.lineJoin = 'round';
  const below = y + (pose.y > 0 ? 1 : -1) * (Math.max(24, 3.2 * view.zoom) + 20) + 5;
  g.strokeText('drag me', x, below); g.fillText('drag me', x, below);
}

function drawSingle(X, Y, truth, ahead) {
  const one = round.single, pose = held ? one.pose : advance(one.pose, round.measured, ahead), { xx, xy, yy } = one.belief();
  const mean = (xx + yy) / 2, half = Math.hypot((xx - yy) / 2, xy), ease = calm ? 1 : 0.3;
  shown.wide += (Math.sqrt(mean + half) - shown.wide) * ease;                  // eased, so that restarts pulse and do not flash
  shown.narrow += (Math.sqrt(Math.max(mean - half, 0)) - shown.narrow) * ease;
  g.save(); g.translate(X(pose.x), Y(pose.y)); g.rotate(-0.5 * Math.atan2(2 * xy, xx - yy));
  g.beginPath(); g.ellipse(0, 0, Math.max(2 * shown.wide * view.zoom, 5), Math.max(2 * shown.narrow * view.zoom, 5), 0, 0, 7);
  g.fillStyle = 'rgba(110,160,255,.14)'; g.fill(); g.strokeStyle = COLOUR.belief; g.lineWidth = 1.6; g.stroke();
  g.restore();
  if (apart(pose, truth) > 3) line(X, Y, truth, pose, 'rgba(241,243,247,.35)', 1.2, [5, 6]);
  drawTruck(X, Y, pose, COLOUR.belief, false);
  if (held) return;
  round.readings.forEach((r, i) => {                                             // where it would put what it sees
    const p = along(pose, r), x = X(p.x), y = Y(p.y), a = 4;
    if (one.matches[i] >= 0) { g.fillStyle = COLOUR.belief; g.beginPath(); g.arc(x, y, 2.6, 0, 7); g.fill(); return; }
    g.strokeStyle = COLOUR.wrong; g.lineWidth = 2.2;
    g.beginPath(); g.moveTo(x - a, y - a); g.lineTo(x + a, y + a); g.moveTo(x + a, y - a); g.lineTo(x - a, y + a); g.stroke();
  });
}

// The places the cloud believes in: groups of guesses that hold at least a tenth of the weight.
// This looks only at the guesses, never at the real truck.
function ideas() {
  const { x, y, heading, weight } = round.cloud, cells = new Map(), found = [];
  for (let i = 0; i < x.length; i++) { const key = `${Math.round(x[i] / 2)},${Math.round(y[i] / 2)}`; cells.set(key, (cells.get(key) || 0) + weight[i]); }
  for (const [key, holds] of [...cells].sort((a, b) => b[1] - a[1]).slice(0, 8)) {
    if (holds < 0.03) break;
    let [cx, cy] = key.split(',').map((v) => 2 * v), share = 0, c = 0, s = 0;
    for (let pass = 0; pass < 3; pass++) {
      let sx = 0, sy = 0;
      share = c = s = 0;
      for (let i = 0; i < x.length; i++) {
        if ((x[i] - cx) ** 2 + (y[i] - cy) ** 2 > 4) continue;
        const w = weight[i];
        share += w; sx += w * x[i]; sy += w * y[i]; c += w * Math.cos(heading[i]); s += w * Math.sin(heading[i]);
      }
      if (share > 0) { cx = sx / share; cy = sy / share; }
    }
    const idea = { x: cx, y: cy, heading: Math.atan2(s, c), share };
    if (share > 0.1 && Math.hypot(c, s) > 0.8 * share && found.every((f) => apart(f, idea) > 2)) found.push(idea);
  }
  return found;
}

// The guesses summed up in squares of 1.5 m, for the glow under the cloud: x, y, share.
function mist() {
  const { x, y, weight } = round.cloud, cells = new Map();
  for (let i = 0; i < x.length; i++) {
    const key = 1000 * Math.round(x[i] / 1.5) + Math.round(y[i] / 1.5), cell = cells.get(key) || [0, 0, 0];
    cell[0] += weight[i] * x[i]; cell[1] += weight[i] * y[i]; cell[2] += weight[i];
    cells.set(key, cell);
  }
  return [...cells.values()].filter((c) => c[2] > 0).map(([sx, sy, share]) => [sx / share, sy / share, share]);
}
const seen = {};                                   // both of the above, worked out once per step

// A soft blue spot, drawn once and stamped wherever there are guesses, so that a tight cloud still shows.
const glow = document.createElement('canvas');
glow.width = glow.height = 64;
{
  const c = glow.getContext('2d'), fade = c.createRadialGradient(32, 32, 0, 32, 32, 32);
  fade.addColorStop(0, 'rgba(110,160,255,1)'); fade.addColorStop(1, 'rgba(110,160,255,0)');
  c.fillStyle = fade; c.fillRect(0, 0, 64, 64);
}

function drawCloud(X, Y, ahead) {
  const { x, y, heading, weight } = round.cloud, n = x.length, { speed: v, turn } = round.measured;
  const chord = held ? 0 : v * ahead, half = held ? 0 : 0.5 * turn * ahead, wide = Math.max(4.6 * view.zoom, 34);
  if (seen.at !== clock || seen.round !== round || seen.size !== n) Object.assign(seen, { at: clock, round, size: n, ideas: ideas(), mist: mist() });
  for (const [mx, my, share] of seen.mist) {
    g.globalAlpha = Math.min(0.6, 1.1 * Math.sqrt(share));
    g.drawImage(glow, X(mx) - wide / 2, Y(my) - wide / 2, wide, wide);
  }
  g.globalAlpha = 1;
  for (const idea of seen.ideas) {
    const p = held ? idea : advance(idea, round.measured, ahead);
    drawTruck(X, Y, p, COLOUR.belief, false);
    if (idea.share > 0.9) continue;
    g.fillStyle = COLOUR.belief; g.font = '700 14px "Nunito Sans",sans-serif'; g.textAlign = 'center';
    g.fillText(`${Math.round(100 * idea.share)}%`, X(p.x), Y(p.y) - Math.max(2.6 * view.zoom, 20) - 4);
  }
  const tail = Math.max(0.55 * view.zoom, 4), dot = n > 300 ? 1.5 : n > 60 ? 2.1 : 2.8;
  g.strokeStyle = COLOUR.belief; g.fillStyle = COLOUR.belief; g.lineWidth = 1;
  g.globalAlpha = n > 300 ? 0.28 : 0.5;                                          // a short line shows which way each guess faces
  g.beginPath();
  for (let i = 0; i < n; i++) {
    const a = X(x[i] + chord * Math.cos(heading[i] + half)), b = Y(y[i] + chord * Math.sin(heading[i] + half));
    g.moveTo(a, b); g.lineTo(a + tail * Math.cos(heading[i]), b - tail * Math.sin(heading[i]));
  }
  g.stroke();
  for (let i = 0; i < n; i++) {
    g.globalAlpha = Math.min(0.9, 0.3 + 0.35 * weight[i] * n);
    const a = X(x[i] + chord * Math.cos(heading[i] + half)), b = Y(y[i] + chord * Math.sin(heading[i] + half));
    g.fillRect(a - dot / 2, b - dot / 2, dot, dot);
  }
  g.globalAlpha = 1;
}

function drawChart() {
  const [w, h] = fit(chart, q), gap = 16, wide = (w - gap) / 2, top = Math.max(2, ...history.map((p) => Math.max(p[0], p[2]))) * 1.1;
  q.clearRect(0, 0, w, h);
  [0, 1].forEach((side) => {
    const left = side * (wide + gap);
    q.save(); q.beginPath(); q.rect(left, 0, wide, h); q.clip();
    q.strokeStyle = 'rgba(255,255,255,.14)'; q.lineWidth = 1; q.beginPath(); q.moveTo(left, h - 0.5); q.lineTo(left + wide, h - 0.5); q.stroke();
    [[0, COLOUR.truth, [], 1.8], [1, COLOUR.belief, [4, 3], 1.6]].forEach(([k, colour, dash, width]) => {
      q.strokeStyle = colour; q.setLineDash(dash); q.lineWidth = width; q.beginPath();
      history.forEach((p, i) => { q.lineTo(left + wide - ((history.length - i) * wide) / 400, h - 2 - (Math.min(p[2 * side + k], top) / top) * (h - 6)); });
      q.stroke();
    });
    q.restore();
  });
  q.fillStyle = '#8b94a5'; q.font = '11px "JetBrains Mono",monospace'; q.fillText(metres(top / 1.1), 0, 9);
}

function showNumbers() {
  const [one, oneDoubt, many, manyDoubt] = history[history.length - 1];
  for (const [who, off, doubt] of [['one', one, oneDoubt], ['many', many, manyDoubt]]) {
    $(`off-${who}`).textContent = metres(off);
    $(`off-${who}`).classList.toggle('wrong', off > 1 && off > 3 * doubt);      // wrong, and not aware of it
    $(`doubt-${who}`).textContent = metres(doubt);
  }
}

// ---------------------------------------------------------------- moving the truck

function lift(side) {
  held = { pose: { ...round.truck.pose }, from: { ...round.truck.pose }, side };
  touched = true;
  canvas.classList.add('held');
  say('Lifted. The wheels feel nothing and the scanner is off. Set it down somewhere else.');
}

// The nearest spot on the open floor.
function onFloor(p) {
  const x = Math.max(-YARD.floorX, Math.min(YARD.floorX, p.x)), y = Math.max(-YARD.floorY, Math.min(YARD.floorY, p.y));
  if (free(x, y)) return { ...p, x, y };
  const outX = YARD.rackX + 1 - Math.abs(x), outY = YARD.rackY + 1 - Math.abs(y);
  return outX < outY ? { ...p, x: Math.sign(x || 1) * (YARD.rackX + 1), y } : { ...p, x, y: Math.sign(y || 1) * (YARD.rackY + 1) };
}

function setDown(pose) {
  const from = held ? held.from : round.truck.pose, moved = apart(from, pose);
  round.truck.put(pose);
  held = null; touched = true;
  canvas.classList.remove('held');
  follow();
  say(moved < 0.5 ? 'Back where it was. Nobody noticed.' : `Moved ${metres(moved)}. Nobody told the filters. Now nothing they see fits the map.`);
  after();
}

// With reduced motion the page stands still, so an action jumps ahead to its result.
function after() {
  if (!calm || running) return;
  for (let i = 0; i < 80; i++) tick();
  if (waiting.length) $('says').textContent = waiting.pop();
  waiting.length = 0;
}

const spot = (e) => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
const place = (side, x, y) => ({ x: (x - view.middle[side]) / view.zoom, y: (view.y - y) / view.zoom });
function under(e) {
  const [x, y] = spot(e), side = x < view.width / 2 ? 0 : 1, p = place(side, x, y), truth = round.truck.pose;
  const centre = { x: truth.x + 0.9 * Math.cos(truth.heading), y: truth.y + 0.9 * Math.sin(truth.heading) };
  if (apart(p, centre) * view.zoom < Math.max(24, 2.4 * view.zoom)) return { side, truck: true };
  let post = -1, least = 24 / view.zoom;
  MAPS[map].forEach((q2, i) => { const d = apart(p, q2); if (d < least) { least = d; post = i; } });
  return { side, post };
}

canvas.addEventListener('pointerdown', (e) => {
  const hit = under(e);
  if (!hit.truck) { if (hit.post >= 0) togglePost(hit.post); else say('Drag the white truck, or tap a post to remove it.'); return; }
  const [x, y] = spot(e), p = place(hit.side, x, y);
  lift(hit.side);
  held.grip = { x: held.pose.x - p.x, y: held.pose.y - p.y };
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener('pointermove', (e) => {
  if (!held || !held.grip) { const hit = under(e); canvas.classList.toggle('near', !!hit.truck); canvas.classList.toggle('post', hit.post >= 0); return; }
  const p = place(held.side, ...spot(e));
  held.pose = onFloor({ ...held.pose, x: p.x + held.grip.x, y: p.y + held.grip.y });
});
const release = () => { if (held && held.grip) setDown(held.pose); };
canvas.addEventListener('pointerup', release);
canvas.addEventListener('pointercancel', release);
// A finger on the truck drags it. Anywhere else the page scrolls as usual.
canvas.addEventListener('touchstart', (e) => { if (held) e.preventDefault(); }, { passive: false });
canvas.addEventListener('touchmove', (e) => { if (held) e.preventDefault(); }, { passive: false });

const ARROWS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
canvas.addEventListener('keydown', (e) => {
  if (ARROWS[e.key]) {
    e.preventDefault();
    if (!held) { lift(0); say('Lifted. Carry it with the arrow keys, press Enter to set it down, or Escape to put it back.'); }
    // Step over the rack in the middle, so that both aisles can be reached.
    let { x, y } = held.pose;
    const [dx, dy] = ARROWS[e.key];
    do { x += dx; y += dy; } while (Math.abs(x) < YARD.rackX + 1 && Math.abs(y) < YARD.rackY + 1);
    held.pose = onFloor({ ...held.pose, x, y });
  } else if ((e.key === 'Enter' || e.key === ' ') && held) { e.preventDefault(); setDown(held.pose); } else if (e.key === 'Escape' && held) { setDown(held.from); }
});
canvas.addEventListener('blur', () => { if (held && !held.grip) setDown(held.pose); });

// ---------------------------------------------------------------- controls

function refreshPosts() { round.posts = posts(); $('back').disabled = gone.size === 0; $('take').disabled = round.posts.length === 0; }
function togglePost(i) {
  if (gone.delete(i)) { refreshPosts(); say('Post back in place, in the yard and on both maps.'); return; }
  gone.add(i); refreshPosts();
  const left = round.posts.length;
  say(left === 0 ? 'No posts left. Both filters now only count wheel turns, and their doubt grows.'
    : map === 'mirrored' && gone.size === 1 ? 'Post removed, also from both maps. The two aisles are no longer exact twins. Give the truck time to pass it.'
      : `Post removed, also from both maps. ${left} left.`);
  after();
}
$('take').onclick = () => {
  const truth = round.truck.pose;
  let best = -1, least = Infinity;
  MAPS[map].forEach((p, i) => { const d = apart(p, truth); if (!gone.has(i) && d < least) { least = d; best = i; } });
  if (best >= 0) togglePost(best);
};
$('back').onclick = () => { gone.clear(); refreshPosts(); say('All posts are back.'); after(); };

$('drop').onclick = () => {
  let to = null;
  for (let i = 0; i < 50 && (!to || (map === 'mirrored' && apart(to, twin(round.truck.pose)) < 6)); i++) to = somewhere(round.truck.pose, 10, round.world);
  setDown(to);
};

function choose(name) {
  map = name; gone.clear(); refreshPosts();
  round.truck.put(onFloor(round.truck.pose));
  round.forget(); follow(); touched = true;
  $('ordinary').setAttribute('aria-pressed', name === 'ordinary'); $('mirrored').setAttribute('aria-pressed', name === 'mirrored');
  say(name === 'mirrored' ? 'Now every spot has a twin in the other aisle that looks exactly the same. Both filters start with no idea where the truck is.'
    : 'No two spots look alike here. Both filters start with no idea where the truck is.');
  after();
}
$('ordinary').onclick = () => choose('ordinary');
$('mirrored').onclick = () => choose('mirrored');

function showDials() {
  const size = SIZES[$('size').value], error = NOISE.range * ERRORS[$('noise').value];
  $('size-says').textContent = size.toLocaleString('en'); $('size').setAttribute('aria-valuetext', `${size} particles`);
  $('how-many').textContent = `${size.toLocaleString('en')} guesses`;
  $('noise-says').textContent = `${error.toFixed(2)} m`; $('noise').setAttribute('aria-valuetext', `${error.toFixed(2)} metres`);
  return [size, error];
}
$('size').oninput = () => {
  const [size] = showDials();
  round.cloud.resize(size);
  say(size <= 50 ? `Only ${size} particles. It still tracks, but it cannot hold two ideas for long. Try the mirror-image aisles.`
    : size >= 2000 ? 'With 2,000 particles, an idea takes much longer to die out by chance.' : `${size.toLocaleString('en')} particles now.`);
};
$('noise').oninput = () => {
  const [, error] = showDials();
  setNoise();
  say(`The scanner is now typically ${error.toFixed(2)} m off. Both filters are told, so both trust it ${error > NOISE.range ? 'less' : 'accordingly'}.`);
};
const flip = (id, off, on) => {
  $(id).onclick = (e) => {
    const now = e.currentTarget.getAttribute('aria-checked') !== 'true';
    e.currentTarget.setAttribute('aria-checked', now); setDefences(); say(now ? on : off);
  };
};
flip('restart', 'The Kalman filter now sticks to its guess whatever it sees. Drop the truck and watch the red crosses.',
  'When most readings make no sense, the Kalman filter widens its ellipse to the whole yard and guesses again.');
flip('fresh', 'The cloud now only reshuffles the guesses it has. Drop the truck, and none of them will be near it.',
  'When the readings make no sense, the cloud swaps some guesses for new ones that would explain them.');
const go = (on) => { running = on; $('pause').textContent = on ? 'Pause' : 'Go on'; };
$('pause').onclick = () => go(!running);
$('fast').onclick = (e) => { speed = speed === 1 ? 3 : 1; e.currentTarget.setAttribute('aria-pressed', speed > 1); e.currentTarget.textContent = `Speed: ${speed}×`; };
const WELCOME = 'Both filters know where the truck is. Drag it to another spot and let go.';
$('again').onclick = () => { begin(); touched = false; say(WELCOME); };

let last = 0, debt = 0, numbersAt = 0;
function frame(now) {
  const passed = Math.min((now - last) / 1000, 0.05); last = now;
  if (running && !held) { debt += passed * speed; while (debt >= STEP) { tick(); debt -= STEP; } }
  draw(debt);
  if (now > numbersAt) { showNumbers(); drawChart(); numbersAt = now + 180; }      // slow enough to read
  requestAnimationFrame(frame);
}

showDials();
begin();
say(WELCOME);
if (calm) go(false);
globalThis.lost = { get round() { return round; }, get map() { return map; }, view, tick, wrap };      // for tests
requestAnimationFrame((t) => { last = t; frame(t); });
