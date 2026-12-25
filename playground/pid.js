// The same controller, road and car as steady/include/steady/*.hpp. No drawing code in here,
// so Node can test it against the C++ program.

export const STEP = 0.02;
const TURN = 2 * Math.PI;
const clamp = (v, limit) => Math.max(-limit, Math.min(limit, v));

export class Pid {
  constructor(gains, dt = STEP, limit = 0.61, smooth = 0.05) {
    Object.assign(this, { gains, dt, limit, share: dt / (smooth + dt), sum: 0, slope: 0, first: true });
    this.parts = { p: 0, i: 0, d: 0 };
  }

  step(target, measured) {
    const error = target - measured;
    if (this.first) this.last = measured;
    this.first = false;
    this.slope += this.share * ((measured - this.last) / this.dt - this.slope);
    this.last = measured;
    const more = this.gains.i * error * this.dt;
    this.parts = { p: this.gains.p * error, i: this.sum + more, d: -this.gains.d * this.slope };
    const wanted = this.gains.p * error + this.sum + more - this.gains.d * this.slope;
    const given = clamp(wanted, this.limit);
    if (!(wanted !== given && more * wanted > 0)) this.sum += more;
    return given;
  }

  tune(gains) {
    if (gains.i === 0) this.sum = 0;
    this.gains = gains;
  }
}

/** Small and the same as in C++: mulberry32, then Box-Muller. */
export class Dice {
  constructor(seed) { this.state = seed >>> 0; }
  share() {
    this.state = (this.state + 0x6d2b79f5) >>> 0;
    let t = this.state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  bell() {
    const size = Math.sqrt(-2 * Math.log(1 - this.share()));
    return size * Math.cos(TURN * this.share());
  }
}

/** How sharply the road bends, in 1/m, after s metres. Positive is left. */
export function bend(road, s) {
  if (road === 'motorway') return 0.002 * Math.sin(s / 60);
  if (road === 'country') return 0.016 * Math.sin(s / 22) + 0.008 * Math.sin(s / 9.7);
  if (road === 'slalom') return 0.045 * Math.sin(s / 8);
  if (road === 'hairpins') {
    const at = s % 120;
    const side = Math.floor(s / 120) % 2 === 0 ? 1 : -1;
    const ease = Math.min((at - 60) / 6, (113 - at) / 6, 1);
    return at > 60 && at < 113 ? side * ease / 15 : 0;
  }
  return 0;
}

export const CAR = { wheelbase: 2.7, steerLimit: 0.61, steerSpeed: 0.7, delay: 0, crooked: 0, wind: 0, noise: 0.01 };

export class Drive {
  constructor(road, car = {}, speed = 8, e = 0, seed = 1) {
    this.road = road;
    this.car = { ...CAR, ...car };
    this.speed = speed;
    this.at = [0, e, 0];  // metres along the road, metres left of the middle, angle to the road
    this.wheel = 0;
    this.late = [];
    this.dice = new Dice(seed);
  }

  measure() { return this.at[1] + this.car.noise * this.dice.bell(); }

  step(command) {
    const { car, speed, road } = this;
    this.late.push(command);
    const wait = Math.round(car.delay / STEP);
    while (this.late.length > wait + 1) this.late.shift();
    const heard = this.late.length > wait ? this.late[0] : 0;
    this.wheel += clamp(clamp(heard, car.steerLimit) - this.wheel, car.steerSpeed * STEP);
    const rate = ([s, e, h]) => {
      const k = bend(road, s);
      const along = speed * Math.cos(h) / (1 - k * e);
      return [along, speed * Math.sin(h) + car.wind, speed * Math.tan(this.wheel + car.crooked) / car.wheelbase - k * along];
    };
    const shift = (q, r, t) => q.map((v, i) => v + t * r[i]);
    const a = rate(this.at);
    const b = rate(shift(this.at, a, STEP / 2));
    const c = rate(shift(this.at, b, STEP / 2));
    const d = rate(shift(this.at, c, STEP));
    this.at = this.at.map((v, i) => v + STEP / 6 * (a[i] + 2 * b[i] + 2 * c[i] + d[i]));
  }

  lost() { return Math.abs(this.at[1]) > 4 || Math.abs(this.at[2]) > 1.5; }
}

/** The three rounds. `aim` is the typical error to beat, in metres. `good` is one tuning that does. */
export const LEVELS = [
  {
    name: 'Winding road', road: 'country', car: {}, aim: 0.15, good: { p: 0.30, i: 0.10, d: 0.18 },
    about: 'P turns the car back towards the middle. Alone, it always turns back too late.',
    why: 'P pulls the car back, D eases off as it arrives, and a little I takes the edge off the bends.',
  },
  {
    name: 'Crooked wheel', road: 'motorway', car: { crooked: 0.07 }, aim: 0.05, good: { p: 0.25, i: 0.10, d: 0.17 },
    about: 'The wheel points 4° to the left when it says straight. P and D alone settle beside the line.',
    why: 'P only pushes while there is an error, so it needs one to hold the wheel. I remembers, and holds it with no error left.',
  },
  {
    name: 'Late steering', road: 'motorway', car: { delay: 0.2 }, aim: 0.10, good: { p: 0.08, i: 0.02, d: 0.10 },
    about: 'Every command arrives 0.2 seconds late. A tuning that was fine a moment ago now weaves.',
    why: 'Small gains. The car hears old news, so strong reactions to it come at the wrong time. Gentle ones do less harm.',
  },
];

/** Typical and largest error over `seconds`, after a start of `skip` seconds. For tests and for the hints. */
export function trial(level, gains, { seconds = 30, skip = 6, seed = 1, start = 1 } = {}) {
  const drive = new Drive(level.road, level.car, 8, start, seed);
  const pid = new Pid(gains);
  let sum = 0;
  let count = 0;
  for (let n = 0; n < (seconds + skip) / STEP; n++) {
    drive.step(pid.step(0, drive.measure()));
    if (drive.lost()) return Infinity;
    if (n >= skip / STEP) { sum += drive.at[1] ** 2; count++; }
  }
  return Math.sqrt(sum / count);
}
