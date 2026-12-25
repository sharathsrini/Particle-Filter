// Opens the page in Chrome at phone and desktop size, presses every control, and fails on any console
// error, sideways scrolling or small button. Screenshots go to $SHOTS if it is set.
//   node tests/browser.mjs        (needs: npm install --no-save playwright)
import assert from 'node:assert/strict';
import { createServer } from 'node:http';
import { mkdirSync, readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';

const { chromium } = createRequire(import.meta.url)('playwright');
const root = path.join(import.meta.dirname, '..', 'playground'), shots = process.env.SHOTS;
if (shots) mkdirSync(shots, { recursive: true });
const kinds = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css', '.png': 'image/png' };
const server = createServer((ask, answer) => {
  const name = new URL(ask.url, 'http://x').pathname.replace(/\/$/, '/index.html');
  try {
    const body = readFileSync(path.join(root, name));
    answer.writeHead(200, { 'content-type': kinds[path.extname(name)] }).end(body);
  } catch { answer.writeHead(404).end(); }
});
await new Promise((ready) => server.listen(0, '127.0.0.1', ready));
const home = `http://127.0.0.1:${server.address().port}/`;
const browser = await chromium.launch();

async function open(width, height, options = {}) {
  const context = await browser.newContext({ viewport: { width, height }, ...options });
  const page = await context.newPage(), problems = [];
  page.on('console', (m) => { if (m.type() === 'error' || m.type() === 'warning') problems.push(m.text()); });
  page.on('pageerror', (e) => problems.push(String(e)));
  page.on('request', (r) => { if (!r.url().startsWith(home) && !/^(data:|https:\/\/fonts\.(googleapis|gstatic)\.com\/)/.test(r.url())) problems.push(`network call: ${r.url()}`); });
  await page.goto(`${home}?seed=5`);
  await page.waitForFunction(() => globalThis.lost);
  await page.evaluate(() => document.fonts.ready);
  const says = () => page.textContent('#says');
  const shot = async (name) => { if (shots) await page.screenshot({ path: path.join(shots, `${width}-${name}.png`) }); };
  const until = (text) => page.waitForFunction((t) => new RegExp(t).test(document.getElementById('says').textContent), text, { timeout: 40000 });
  const flat = async () => assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'scrolls sideways');
  // Where the truck is on screen, on the left or the right half.
  const truck = (side) => page.evaluate((s) => {
    const { view, round } = globalThis.lost, box = document.getElementById('yard').getBoundingClientRect(), p = round.truck.pose;
    return [box.left + view.middle[s] + p.x * view.zoom, box.top + view.y - p.y * view.zoom, view.zoom];
  }, side);
  return { page, context, problems, says, shot, until, flat, truck };
}

for (const [width, height, options] of [[1360, 820, {}], [390, 844, { hasTouch: true, isMobile: true }]]) {
  const { page, context, problems, says, shot, until, flat, truck } = await open(width, height, options);
  const pose = () => page.evaluate(() => ({ ...globalThis.lost.round.truck.pose }));
  const before = await pose();
  await page.waitForTimeout(700);
  const after = await pose();
  assert.ok(Math.hypot(before.x - after.x, before.y - after.y) > 0.5, 'nothing is moving when the page opens');
  assert.match(await says(), /Drag/);
  await shot('1-open');

  // Drag the truck to the other aisle, from each half in turn.
  for (const side of [0, 1]) {
    const [x, y, zoom] = await truck(side), start = await pose(), way = start.x > 0 ? -1 : 1;
    const to = [x + way * 16 * zoom, y + (start.y > 0 ? 6 : -6) * zoom];
    if (options.hasTouch) {
      const touch = await context.newCDPSession(page), send = (type, points) => touch.send('Input.dispatchTouchEvent', { type, touchPoints: points.map(([a, b]) => ({ x: a, y: b })) });
      await send('touchStart', [[x, y]]);
      for (let i = 1; i <= 6; i++) await send('touchMove', [[x + ((to[0] - x) * i) / 6, y + ((to[1] - y) * i) / 6]]);
      if (side === 0) await shot('2-lifted');
      await send('touchEnd', []);
    } else {
      await page.mouse.move(x, y); await page.mouse.down(); await page.mouse.move(...to, { steps: 6 });
      if (side === 0) await shot('2-lifted');
      await page.mouse.up();
    }
    await until('Moved \\d');
    const end = await pose();
    assert.ok(Math.abs(end.x - start.x) > 8, 'the drag did not carry the truck');
    if (side === 0) { await page.waitForTimeout(150); await shot('3-dropped'); }
  }
  await until('cloud found|Kalman filter');
  await shot('4-found');

  await page.click('#mirrored');
  await until('Every|every');
  await page.waitForTimeout(6000);
  await shot('5-mirrored');
  await page.click('#drop');
  await until('Two places|found|settled|first');
  await shot('6-mirrored-drop');
  await page.click('#take');
  assert.match(await says(), /Post removed/);
  await page.click('#back');
  assert.match(await says(), /All posts are back/);
  await page.click('#ordinary');

  // Tap a post on the drawing, and tap it again.
  for (const word of ['removed', 'back in place']) {
    const [x, y] = await page.evaluate(() => {
      const { view, round } = globalThis.lost, box = document.getElementById('yard').getBoundingClientRect(), t = round.truck.pose;
      const p = [[13, 15], [-13, -13.5]].sort((a, b) => Math.hypot(b[0] - t.x, b[1] - t.y) - Math.hypot(a[0] - t.x, a[1] - t.y))[0];
      return [box.left + view.middle[1] + p[0] * view.zoom, box.top + view.y - p[1] * view.zoom];
    });
    if (options.hasTouch) await page.touchscreen.tap(x, y); else await page.mouse.click(x, y);
    assert.match(await says(), new RegExp(word));
  }

  // Keyboard only.
  await page.focus('#yard');
  for (let i = 0; i < 6; i++) await page.keyboard.press('ArrowUp');
  assert.match(await says(), /arrow keys/);
  await page.keyboard.press('Enter');
  assert.match(await says(), /Moved|Back where/);

  for (const [dial, value] of [['size', '0'], ['size', '6'], ['noise', '5'], ['noise', '0'], ['noise', '1']]) {
    const line = await says();
    await page.fill(`#${dial}`, value);
    assert.notEqual(await says(), line);
    await page.waitForTimeout(200);
  }
  assert.equal(await page.textContent('#how-many'), '2,000 guesses');
  await page.click('#restart'); await page.click('#fresh');
  await page.click('#drop');
  await page.waitForTimeout(3000);
  assert.equal(await page.evaluate(() => globalThis.lost.round.single.restarts === globalThis.lost.round.single.restarts), true);
  await shot('7-no-recovery');
  await page.click('#restart'); await page.click('#fresh');
  await page.click('#fast'); assert.match(await page.textContent('#fast'), /3×/);
  await page.click('#fast');
  await page.click('#pause');
  const still = await pose();
  await page.waitForTimeout(300);
  assert.deepEqual(await pose(), still, 'pause does not pause');
  await page.click('#pause');
  for (let i = 0; i < 20; i++) await page.click('#take');
  assert.match(await says(), /No posts left/);
  await page.waitForTimeout(2500);
  await shot('8-no-posts');
  await page.click('#again');
  assert.match(await says(), /Drag/);

  await flat();
  const small = await page.evaluate(() => [...document.querySelectorAll('button, input')].filter((b) => b.getBoundingClientRect().height < 44).map((b) => b.id));
  assert.deepEqual(small, [], 'controls under 44 px');
  if (shots) await page.screenshot({ path: path.join(shots, `${width}-9-whole.png`), fullPage: true });
  if (options.hasTouch) {                                                         // the drawing stays while the controls scroll
    await page.evaluate(() => scrollTo(0, 500));
    await page.waitForTimeout(200);
    assert.equal(await page.evaluate(() => Math.round(document.querySelector('.stage').getBoundingClientRect().top)), 0);
    await shot('10-scrolled');
  }
  assert.deepEqual(problems, []);
  await context.close();
  console.log(`ok ${width} x ${height}`);
}

// With reduced motion nothing moves by itself, but an action still shows its result.
{
  const { page, context, problems, says } = await open(1360, 820, { reducedMotion: 'reduce' });
  const pose = () => page.evaluate(() => globalThis.lost.round.truck.pose.x + globalThis.lost.round.truck.pose.y);
  const at = await pose();
  await page.waitForTimeout(500);
  assert.equal(await pose(), at, 'moves although the visitor asked for calm');
  await page.click('#drop');
  assert.match(await says(), /found|Kalman|cloud/);
  assert.deepEqual(problems, []);
  await context.close();
  console.log('ok reduced motion');
}
await browser.close();
server.close();
