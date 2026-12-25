// The browser module against the C++ program, step by step, and the three rounds against themselves.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import test from 'node:test';
import { Drive, LEVELS, Pid, trial } from '../playground/pid.js';

test('drives exactly like the C++ program', () => {
  for (const road of ['straight', 'motorway', 'country', 'slalom', 'hairpins']) {
    for (const [p, i, d, speed, delay, crooked, wind, start, seed] of [
      [0.25, 0.1, 0.17, 8, 0, 0, 0, 0.5, 1], [0.08, 0.02, 0.1, 8, 0.2, 0.07, 0.5, -1, 2], [0.9, 0.3, 0.33, 8, 0, 0, 0, 1, 3], [0.25, 0.1, 0.17, 14, 0.06, 0, 0, 1, 4],
    ]) {
      const text = execFileSync(new URL('../build/replay', import.meta.url).pathname, [road, p, i, d, speed, delay, crooked, wind, start, seed].map(String), { encoding: 'utf8' });
      const drive = new Drive(road, { delay, crooked, wind }, speed, start, seed);
      const pid = new Pid({ p, i, d });
      const rows = text.trim().split('\n').map((line) => line.split(' ').map(Number));
      assert.ok(rows.length > 40);
      rows.forEach(([target, seen, command, s, e, h, wheel, sum], n) => {
        const z = drive.measure();
        const u = pid.step(target, z);
        drive.step(u);
        [[z, seen], [u, command], [drive.at[0], s], [drive.at[1], e], [drive.at[2], h], [drive.wheel, wheel], [pid.sum, sum]]
          .forEach(([mine, theirs]) => assert.ok(Math.abs(mine - theirs) < 1e-6, `${road} step ${n}: ${mine} and ${theirs}`));
      });
    }
  }
});

test('every round can be won with the tuning it suggests, and not with P alone', () => {
  for (const level of LEVELS) {
    for (let seed = 1; seed <= 20; seed++) {
      const start = seed % 2 ? 1 : -1;
      assert.ok(trial(level, level.good, { seed, start }) < level.aim, level.name);
      assert.ok(trial(level, { ...level.good, i: 0, d: 0 }, { seed, start }) > level.aim, `${level.name} with P alone`);
    }
  }
});

test('the crooked wheel needs I', () => {
  const level = LEVELS[1];
  for (let p = 0.05; p <= 0.8; p += 0.05) {
    for (let d = 0; d <= 0.5; d += 0.05) assert.ok(trial(level, { p, i: 0, d }) > level.aim, `P ${p}, D ${d}`);
  }
});

test('the winding road tuning fails once the steering is late', () => {
  assert.ok(trial(LEVELS[2], LEVELS[0].good) > LEVELS[2].aim);
});
