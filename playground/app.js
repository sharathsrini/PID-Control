import { Drive, LEVELS, Pid, STEP, bend } from './pid.js';

const $ = (id) => document.getElementById(id);
const canvas = $('road');
const chart = $('chart');
const gains = () => ({ p: +$('p').value, i: +$('i').value, d: +$('d').value });

let level = 0;
let world;
let paused = false;
let last = performance.now();
let owed = 0;
let news = null;  // { text, until }
const beaten = new Set();

LEVELS.forEach((l, i) => {
  const b = document.createElement('button');
  b.id = `level-${i}`;
  b.innerHTML = `<small>${i + 1}</small>${l.name}<i>✓</i>`;
  b.addEventListener('click', () => { level = i; start(); tell(l.about, 9); });
  $('levels').append(b);
});

function start(e = 0.8) {
  const l = LEVELS[level];
  world = {
    drive: new Drive(l.road, l.car, 8, e, Math.floor(Math.random() * 1e9)), pid: new Pid(gains()),
    clock: 0, history: [], trail: [], target: 0, gust: 0, crash: 0, since: 0,
  };
  news = null;
  LEVELS.forEach((_, i) => {
    $(`level-${i}`).setAttribute('aria-pressed', String(i === level));
    $(`level-${i}`).classList.toggle('done', beaten.has(i));
  });
  $('aim').textContent = `${l.aim.toFixed(2)} m`;
}

const tell = (text, seconds = 6) => { news = { text, until: (world ? world.clock : 0) + seconds }; };

/** The typical distance from the line over the last ten seconds, or null when there is too little yet. */
function typical() {
  const h = world.history.slice(-10 / STEP).filter((p) => p.t > world.since);
  if (h.length < 100) return null;
  return { size: Math.sqrt(h.reduce((s, p) => s + p.off ** 2, 0) / h.length), whole: h.length >= 10 / STEP };
}

function step() {
  const { drive, pid } = world;
  world.clock += STEP;
  if (world.crash) {
    if (world.clock > world.crash) { start(0.8); tell('Back on the road, same sliders. Change one and see.', 5); }
    return;
  }
  // A gust, then a slower push back, as real ones come.
  const g = world.clock - world.gust;
  drive.car.wind = world.gust && g < 1.2 ? 2.4 * Math.sin(Math.PI * g / 1.2) : 0;
  if (world.back && world.clock > world.back) { world.back = 0; world.target = 0; world.since = world.clock + 3; }
  drive.step(pid.step(world.target, drive.measure()));
  const off = drive.at[1] - world.target;
  world.history.push({ t: world.clock, off });
  if (world.history.length > 20 / STEP) world.history.shift();
  if (Math.round(world.clock / STEP) % 5 === 0) {
    world.trail.push([drive.at[0], drive.at[1]]);
    if (world.trail.length > 90) world.trail.shift();
  }
  if (drive.lost()) {
    world.crash = world.clock + 2.2;
    tell('Off the road. Each swing was bigger than the last one, the sign of too little D, or of too much of everything.', 2.2);
    return;
  }
  const t = typical();
  if (t && t.whole && t.size < LEVELS[level].aim && !beaten.has(level)) {
    beaten.add(level);
    $(`level-${level}`).classList.add('done');
    tell(beaten.size === LEVELS.length
      ? 'All three beaten. Now try one tuning on all of them. That is the hard part of the job.'
      : `Beaten: ${t.size.toFixed(2)} m, and it had to be under ${LEVELS[level].aim.toFixed(2)} m. ${LEVELS[level].why}`, 14);
  }
}

function explain() {
  if (news && news.until > world.clock) return news.text;
  const g = gains();
  const h = world.history.slice(-8 / STEP).map((p) => p.off);
  const mean = h.reduce((a, b) => a + b, 0) / Math.max(h.length, 1);
  const size = Math.sqrt(h.reduce((a, b) => a + b * b, 0) / Math.max(h.length, 1));
  const l = LEVELS[level];
  if (g.p === 0 && g.i === 0) return 'Nothing pulls the car back to the line. It needs some P.';
  if (g.d === 0) return 'P alone turns back only once the car is off, and is still turning when it gets there. So it overshoots. Add D.';
  if (l.car.delay && size > l.aim) return 'The steering reacts late. Strong gains answer old news. Try much less of everything.';
  if (Math.abs(mean) > 0.05 && Math.abs(mean) > 0.8 * size) return 'Steady, but beside the line. P needs an error to push at all. This is what I is for.';
  if (size > l.aim * 2) return 'Still swinging. If it weaves slowly, add D. If it twitches, take some P away.';
  if (size > l.aim) return `Close. The typical error is ${size.toFixed(2)} m and has to get under ${l.aim.toFixed(2)} m.`;
  return 'It holds the line. Send a gust of wind, or change lane, and see how it recovers.';
}

// ---------------------------------------------------------------- drawing

function fit(c) {
  const box = c.getBoundingClientRect();
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.round(box.width * ratio);
  const h = Math.round(box.height * ratio);
  if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
  const g = c.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, box.width, box.height);
  return { g, w: box.width, h: box.height };
}

const view = (w, h) => ({ scale: Math.max(9, Math.min(w / 34, 20)), cx: w / 2, cy: h * 0.72 });

/** The middle of the road near the car: { s, x, y, turn }, with the car's spot on it at (0, 0), facing up. */
function middle(s0, behind, ahead) {
  const gap = 0.5;
  const walk = (way, length) => {
    const out = [];
    let x = 0;
    let y = 0;
    let turn = Math.PI / 2;
    for (let d = 0; d <= length; d += gap) {
      out.push({ s: s0 + way * d, x, y, turn });
      const k = bend(world.drive.road, Math.max(0, s0 + way * (d + gap / 2)));
      turn += way * k * gap / 2;
      x += way * gap * Math.cos(turn);
      y += way * gap * Math.sin(turn);
      turn += way * k * gap / 2;
    }
    return out;
  };
  return [...walk(-1, behind).reverse(), ...walk(1, ahead).slice(1)];
}

function draw() {
  const { g, w, h } = fit(canvas);
  const { scale, cx, cy } = view(w, h);
  const { drive, target } = world;
  const [s0, e, angle] = drive.at;
  const line = middle(s0, (h - cy) / scale + 12, cy / scale + 16);
  const place = (p, left) => [cx + (p.x - left * Math.sin(p.turn)) * scale, cy - (p.y + left * Math.cos(p.turn)) * scale];
  const stroke = (left) => {
    g.beginPath();
    line.forEach((p, i) => (i ? g.lineTo(...place(p, left)) : g.moveTo(...place(p, left))));
    g.stroke();
  };

  // Posts along the road, so that you can feel the speed.
  g.fillStyle = 'rgba(255,255,255,.13)';
  for (const p of line) {
    const n = Math.round(p.s * 2);
    if (n % 12) continue;
    for (const side of [-1, 1]) {
      const [x, y] = place(p, side * (6.6 + 2.2 * Math.abs(Math.sin(n * 12.9898 + side))));
      g.beginPath(); g.arc(x, y, 0.32 * scale, 0, 7); g.fill();
    }
  }
  g.lineJoin = 'round';
  g.lineWidth = 9 * scale; g.strokeStyle = '#1a212c'; stroke(0);
  g.lineWidth = 2; g.strokeStyle = 'rgba(255,255,255,.28)'; stroke(-4.4); stroke(4.4);
  // The line to follow.
  g.lineWidth = 2; g.strokeStyle = '#ffb400'; g.setLineDash([scale, 0.8 * scale]);
  g.lineDashOffset = -((line[0].s % 1.8) * -scale);
  stroke(target); g.setLineDash([]);

  // Where the car has been.
  g.beginPath(); g.lineWidth = 3; g.strokeStyle = 'rgba(255,255,255,.55)';
  let k = 0;
  world.trail.forEach(([s, left], i) => {
    while (k < line.length - 1 && line[k + 1].s < s) k++;
    if (s < line[0].s) return;
    const spot = place(line[k], left);
    if (i && g.started) g.lineTo(...spot); else g.moveTo(...spot);
    g.started = true;
  });
  g.started = false;
  g.lineTo(cx - e * scale, cy); g.stroke();

  // The car.
  g.save();
  g.translate(cx - e * scale, cy); g.rotate(-angle);
  g.fillStyle = '#0b0e13';
  for (const [x, y, turned] of [[-0.85, -2.5, 1], [0.85, -2.5, 1], [-0.85, 0, 0], [0.85, 0, 0]]) {
    g.save(); g.translate(x * scale, y * scale); if (turned) g.rotate(-(drive.wheel + drive.car.crooked) * 1.6);
    g.beginPath(); g.roundRect(-0.17 * scale, -0.42 * scale, 0.34 * scale, 0.84 * scale, 2); g.fill(); g.restore();
  }
  g.fillStyle = world.crash ? '#ff6a5e' : '#f1f3f7';
  g.beginPath(); g.roundRect(-0.85 * scale, -3.5 * scale, 1.7 * scale, 4.3 * scale, 0.45 * scale); g.fill();
  g.fillStyle = '#39414f';
  g.beginPath(); g.roundRect(-0.68 * scale, -2.35 * scale, 1.36 * scale, 0.8 * scale, 0.2 * scale); g.fill();
  g.beginPath(); g.roundRect(-0.64 * scale, 0.05 * scale, 1.28 * scale, 0.4 * scale, 0.12 * scale); g.fill();
  g.restore();

  if (drive.car.wind) {
    g.strokeStyle = '#8fd3ff'; g.lineWidth = 2; g.lineCap = 'round';
    for (let i = 0; i < 6; i++) {
      const x = cx + (6 - ((world.clock * 9 + i * 1.7) % 7)) * scale;
      const y = cy + (i * 1.1 - 4) * scale;
      g.beginPath(); g.moveTo(x, y); g.lineTo(x - 1.6 * scale, y); g.stroke();
    }
  }
}

function drawChart() {
  const { g, w, h } = fit(chart);
  const y = (v) => h / 2 - Math.max(-1.5, Math.min(1.5, v)) / 1.5 * (h / 2 - 2);
  const aim = LEVELS[level].aim;
  g.fillStyle = 'rgba(31,209,127,.16)'; g.fillRect(0, y(aim), w, y(-aim) - y(aim));
  g.strokeStyle = 'rgba(255,255,255,.12)'; g.strokeRect(0.5, 0.5, w - 1, h - 1);
  g.strokeStyle = '#ffb400'; g.setLineDash([5, 4]); g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke(); g.setLineDash([]);
  g.strokeStyle = '#f1f3f7'; g.lineWidth = 1.7; g.beginPath();
  const n = world.history.length;
  world.history.forEach((p, i) => {
    const x = w - (n - i) * w / (20 / STEP);
    if (i) g.lineTo(x, y(p.off)); else g.moveTo(x, y(p.off));
  });
  g.stroke();
}

let beat = 0;
function words() {
  for (const k of ['p', 'i', 'd']) {
    const v = Math.max(-1, Math.min(1, world.pid.parts[k] / 0.25)) * 50;
    $(`bar-${k}`).style.cssText = `left:${50 - Math.max(v, 0)}%;width:${Math.abs(v)}%`;
  }
  if (beat++ % 8) return;
  const t = typical();
  $('now').textContent = `${Math.abs(world.drive.at[1] - world.target).toFixed(2)} m`;
  $('typical').textContent = t ? `${t.size.toFixed(2)} m` : '…';
  $('typical').className = t && t.size < LEVELS[level].aim ? 'right' : '';
  if (beat % 64 === 1 || (news && news.until > world.clock)) {
    const text = explain();
    if ($('says').textContent !== text) $('says').textContent = text;
  }
}

function frame(now) {
  owed = paused ? 0 : Math.min(owed + (now - last) / 1000, 0.25);
  last = now;
  while (owed >= STEP) { step(); owed -= STEP; }
  draw(); drawChart(); words();
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------- controls

function tuned() {
  for (const k of ['p', 'i', 'd']) $(`${k}-says`).textContent = (+$(k).value).toFixed(2);
  world.pid.tune(gains());
  world.since = world.clock + 1.5;
}
for (const k of ['p', 'i', 'd']) $(k).addEventListener('input', () => { tuned(); if (news) news.until = 0; });

$('gust').addEventListener('click', () => {
  world.gust = world.clock; world.since = world.clock + 4;
  tell('A gust from the right. Watch D fight it first, then P bring the car back.', 5);
});
$('lane').addEventListener('click', () => {
  const back = world.target !== 0;
  world.target = back ? 0 : 2.2; world.back = back ? 0 : world.clock + 9; world.since = world.clock + 5;
  tell('The line jumped, and the car did not jerk. D looks at the car, not at the line, so a sudden new target gives it no kick.', 7);
});
$('good').addEventListener('click', () => {
  const { good, why } = LEVELS[level];
  for (const k of ['p', 'i', 'd']) $(k).value = good[k];
  tuned(); tell(why, 12);
});
$('pause').addEventListener('click', () => { paused = !paused; $('pause').textContent = paused ? 'Go on' : 'Pause'; });
$('again').addEventListener('click', () => {
  $('p').value = 0.25; $('i').value = 0; $('d').value = 0;
  if (paused) $('pause').click();
  level = 0; beaten.clear(); start(); tuned();
});

function push(way) {
  if (world.crash) return;
  world.drive.at[1] += way * 0.8;
  world.since = world.clock + 4;
  tell('Pushed. Count how many swings it takes to settle: a good tuning needs one.', 4);
}
canvas.addEventListener('click', (e) => {
  const box = canvas.getBoundingClientRect();
  const { scale, cx } = view(box.width, box.height);
  push(e.clientX - box.left < cx - world.drive.at[1] * scale ? 1 : -1);
});
canvas.addEventListener('keydown', (e) => {
  if (e.key === 'ArrowLeft') { push(1); e.preventDefault(); }
  if (e.key === 'ArrowRight') { push(-1); e.preventDefault(); }
});

start(); tuned();
for (let i = 0; i < 100; i++) step();
if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) $('pause').click();
requestAnimationFrame(frame);
