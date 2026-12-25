// Makes playground/preview.png and docs/lost.gif from the real page, one simulated step per frame.
//   node examples/record.mjs        (needs playwright and ffmpeg)
import { execFileSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, readFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { tmpdir } from 'node:os';
import path from 'node:path';

const { chromium } = createRequire(import.meta.url)('playwright');
const top = path.join(import.meta.dirname, '..'), frames = mkdtempSync(path.join(tmpdir(), 'lost-'));
const kinds = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css' };
const server = createServer((ask, answer) => {
  const name = new URL(ask.url, 'http://x').pathname.replace(/\/$/, '/index.html');
  try { const body = readFileSync(path.join(top, 'playground', name)); answer.writeHead(200, { 'content-type': kinds[path.extname(name)] || 'image/png' }).end(body); } catch { answer.writeHead(404).end(); }
});
await new Promise((ready) => server.listen(0, '127.0.0.1', ready));
const browser = await chromium.launch();
const seed = process.argv[2] || 7;   // picked: a run where the Kalman filter is slow, then settles in the wrong aisle
const open = async (width, height) => {
  const page = await browser.newPage({ viewport: { width, height } });
  await page.goto(`http://127.0.0.1:${server.address().port}/?seed=${seed}`);
  await page.waitForFunction(() => globalThis.lost);
  await page.evaluate(() => document.fonts.ready);
  await page.click('#pause');
  return page;
};
const settle = (page) => page.evaluate(() => new Promise((done) => { setTimeout(() => requestAnimationFrame(() => requestAnimationFrame(done)), 0); }));

// ---- the moving picture
const page = await open(1100, 700);
let count = 0;
const snap = async (repeat = 1) => { await settle(page); for (let i = 0; i < repeat; i++) await page.screenshot({ path: path.join(frames, `${String(count++).padStart(4, '0')}.png`) }); };
const play = async (steps, every = 1) => { for (let i = 0; i < steps; i++) { await page.evaluate(() => lost.tick()); if (i % every === 0) await snap(); } };
const truck = () => page.evaluate(() => { const b = document.getElementById('yard').getBoundingClientRect(), v = lost.view, p = lost.round.truck.pose; return [b.left + v.middle[0] + p.x * v.zoom, b.top + v.y - p.y * v.zoom, v.zoom, p.x]; });
await page.evaluate(() => {                                   // the recorder has no visible mouse, so draw one
  const dot = document.createElement('div');
  dot.style.cssText = 'position:fixed;width:22px;height:22px;margin:-11px;border-radius:50%;background:#ffb400;opacity:.85;pointer-events:none;left:-50px;z-index:9';
  document.body.append(dot);
  addEventListener('pointermove', (e) => { dot.style.left = `${e.clientX}px`; dot.style.top = `${e.clientY}px`; });
});
await play(12);
const [x, y, zoom, side] = await truck();
await page.mouse.move(x, y); await snap(3);
await page.mouse.down();
for (let i = 1; i <= 10; i++) { await page.mouse.move(x - (Math.sign(side) * 15.5 * zoom * i) / 10, y - (9 * zoom * i) / 10); await snap(); }
await page.mouse.up();
await play(52);
const button = await page.locator('#mirrored').boundingBox();
await page.mouse.move(button.x + 100, button.y + 25); await snap(3);
await page.click('#mirrored');
await play(75);
await snap(6);
mkdirSync(path.join(top, 'docs'), { recursive: true });
execFileSync('ffmpeg', ['-y', '-loglevel', 'error', '-framerate', '10', '-i', path.join(frames, '%04d.png'), '-vf',
  'scale=880:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle', path.join(top, 'docs', 'lost.gif')]);

// ---- the still picture for links
const still = await open(1280, 640);
await still.click('#mirrored');
for (let i = 0; i < 400; i++) {
  await still.evaluate(() => lost.tick());
  const ready = await still.evaluate(() => {
    const { cloud, single, truck: t } = lost.round, p = t.pose, one = single.belief();
    let here = 0, there = 0;
    for (let k = 0; k < cloud.size; k++) { here += Math.hypot(cloud.x[k] - p.x, cloud.y[k] - p.y) < 1.5 ? cloud.weight[k] : 0; there += Math.hypot(cloud.x[k] + p.x, cloud.y[k] + p.y) < 1.5 ? cloud.weight[k] : 0; }
    return here > 0.35 && there > 0.35 && Math.hypot(one.x + p.x, one.y + p.y) < 1 && Math.abs(p.y) < 10 && /wrong one\.|in the wrong aisle/.test(document.getElementById('says').textContent);
  });
  if (ready) { console.log(`preview taken at step ${i}`); break; }
}
await still.evaluate(() => { for (const e of document.querySelectorAll('*')) e.scrollTop = 0; });
await settle(still);
await still.waitForTimeout(400);
await still.screenshot({ path: path.join(top, 'playground', 'preview.png') });
await browser.close();
server.close();
