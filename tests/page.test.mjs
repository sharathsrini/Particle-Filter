// Runs the page's own modules in Node and compares them with the C++ library, step by step.
//   cmake -B build && cmake --build build && node --test tests/page.test.mjs
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import path from 'node:path';
import { test } from 'node:test';

import { NOISE, apart, comb, worth, wrap } from '../playground/locate.js';
import { MAPS, Round, YARD } from '../playground/yard.js';

const here = import.meta.dirname, build = process.env.BUILD || path.join(here, '..', 'build');

for (const [yard, seed, size, steps] of [['ordinary', 1, 200, 300], ['mirrored', 2, 500, 300], ['ordinary', 7, 1000, 240], ['mirrored', 11, 50, 900]]) {
  test(`page and C++ agree: ${yard} yard, seed ${seed}, ${size} particles, ${steps} steps`, () => {
    const rows = JSON.parse(execFileSync(path.join(build, 'trace'), [yard, seed, size, steps].map(String), { maxBuffer: 1e9 }));
    const round = new Round({ posts: MAPS[yard], seed, size });
    round.know();
    assert.equal(rows.length, steps);
    rows.forEach((row, i) => {
      if (i === Math.floor(steps / 3)) round.drop(8);
      if (i === Math.floor((2 * steps) / 3)) round.forget();
      round.step();
      const t = round.truck.pose, a = round.single.belief(), b = round.cloud.belief();
      const mine = [t.x, t.y, t.heading, round.readings.length, a.x, a.y, a.heading, a.doubt, round.single.restarts,
        b.x, b.y, b.heading, b.doubt, round.cloud.fit, worth(round.cloud.weight)];
      mine.forEach((value, k) => {
        const gap = [2, 6, 11].includes(k) ? wrap(value - row[k]) : value - row[k];
        assert.ok(Math.abs(gap) < 1e-6, `step ${i}, column ${k}: ${value} here, ${row[k]} in C++`);
      });
    });
  });
}

test('the algorithm modules contain no drawing code', () => {
  for (const file of ['locate.js', 'yard.js']) {
    assert.doesNotMatch(readFileSync(path.join(here, '..', 'playground', file), 'utf8'), /document|window|canvas|getContext|requestAnimationFrame/i);
  }
});

test('changing the number of particles gives each guess its fair share of copies', () => {
  const weights = [0.5, 0.3, 0.15, 0.05], sums = [0, 0, 0, 0], tries = 5000;
  for (let i = 0; i < tries; i++) for (const k of comb(weights, (i + 0.5) / tries, 7)) sums[k]++;
  weights.forEach((w, k) => assert.ok(Math.abs(sums[k] / tries - 7 * w) < 0.01));
});

test('removing every post leaves both filters unsure, not broken', () => {
  const round = new Round({ seed: 3, size: 300 });
  round.know();
  for (let i = 0; i < 50; i++) round.step();
  const before = [round.single.belief().doubt, round.cloud.belief().doubt];
  round.posts = [];
  for (let i = 0; i < 300; i++) round.step();
  const after = [round.single.belief().doubt, round.cloud.belief().doubt];
  after.forEach((doubt, k) => assert.ok(doubt > 3 * before[k], `doubt went from ${before[k]} to ${doubt}`));
  round.posts = MAPS.ordinary;
  for (let i = 0; i < 100; i++) round.step();
  assert.ok(apart(round.cloud.belief(), round.truck.pose) < 1);
});

test('every setting on the page survives rough handling', () => {
  for (const [size, times] of [[20, 0.4], [2000, 6], [100, 3]]) {
    const noise = { ...NOISE, range: NOISE.range * times, bearing: NOISE.bearing * times };
    const round = new Round({ posts: [...MAPS.mirrored], seed: 9, size, noise });
    for (let i = 0; i < 200; i++) {
      if (i % 40 === 0) round.drop(8);
      if (i === 100) round.cloud.resize(size === 20 ? 2000 : 20);
      if (i % 30 === 0) round.posts = round.posts.slice(1);
      round.step();
    }
    const a = round.single.belief(), b = round.cloud.belief();
    for (const v of [a.x, a.y, a.heading, a.doubt, b.x, b.y, b.heading, b.doubt]) assert.ok(Number.isFinite(v));
    assert.ok(Math.abs(round.truck.pose.x) < YARD.halfWidth && Math.abs(round.truck.pose.y) < YARD.halfHeight);
  }
});
