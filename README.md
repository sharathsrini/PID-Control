<p align="center"><a href="https://sharathsrini.github.io/pid/"><img src="docs/pid.gif" width="100%" alt="A car weaves down a winding road until the D slider is raised. With a crooked wheel it then drives beside the line until I is raised"></a></p>

**[Tune it yourself](https://sharathsrini.github.io/pid/)**: three sliders steer a car down a winding road. Find a tuning that holds the line. Then try it with a crooked wheel, and with steering that reacts late.

<p><a href="https://github.com/sharathsrini/PID-Control/actions/workflows/test.yml"><img src="https://github.com/sharathsrini/PID-Control/actions/workflows/test.yml/badge.svg" alt="Tests"></a></p>

## Where it breaks

Everything in this section comes from [`examples/limits.py`](examples/limits.py). A test fails if the two disagree. The car and the roads are simulated.

<!-- limits:begin -->
The car drives at 8 m/s, about 30 km/h, unless a table says otherwise. Each cell is 200 drives of 40 s, seeds 0 to 199, starting up to 1 m off. Numbers are the typical distance from the middle in metres: the median, then the 10th to 90th percentile. The first 5 s are left out. A car more than 4 m off has left the road.

**What each part does**, on a winding country road:

| Tuning (P, I, D) | Straight wheels | Wheels crooked by 2° | Side wind of 0.5 m/s |
|---|---|---|---|
| P only (0.25, 0, 0) | 0.39 (0.16–0.55), **left the road in 112** | 0.36 (0.22–0.64), **left the road in 106** | 0.46 (0.35–0.59), **left the road in 118** |
| P and D (0.25, 0, 0.17) | 0.13 (0.13–0.14) | 0.19 (0.19–0.20) | 0.13 (0.13–0.14) |
| P, I and D (0.25, 0.10, 0.17) | 0.11 (0.11–0.12) | 0.11 (0.11–0.12) | 0.11 (0.11–0.12) |
| Soft (0.08, 0.02, 0.10) | 0.43 (0.40–0.45) | 0.43 (0.41–0.46) | 0.43 (0.40–0.45) |
| Sharp (0.90, 0.30, 0.33) | 0.04 (0.03–0.04), **left the road in 171** | 0.04 (0.03–0.04), **left the road in 170** | 0.04 (0.03–0.04), **left the road in 173** |

*Why the sharp one fails:* the wheels turn at 40° per second at most. A sharp tuning asks for more, the wheels lag behind, and each correction comes too late for the last one.

**What I did not expect.** The side wind changes nothing, even without the I part. The car settles at a slight angle to the road, and that angle cancels the wind. Steering already adds up over time by itself. Crooked wheels are different: they bend the path without end, and only the I part removes that.

**The latest steering each tuning survives.** The longest delay at which all 200 drives stay within 1 m, on a motorway:

| Tuning | 4 m/s | 8 m/s | 16 m/s |
|---|--:|--:|--:|
| P only | none | none | none |
| P and D | 440 ms | 100 ms | none |
| P, I and D | 280 ms | 100 ms | none |
| Soft | 440 ms | 400 ms | 60 ms |
| Sharp | none | none | none |

*Why it fails:* the correction answers a question the car asked a moment ago. “None” means that it fails even without a delay.

**Faster, same tuning** (P, I and D, on a motorway):

| Speed | Typical error |
|--:|---|
| 4 m/s | 0.03 (0.01–0.05) |
| 8 m/s | 0.01 (0.01–0.01) |
| 12 m/s | 0.01 (0.01–0.02) |
| 16 m/s | 0.02 (0.02–0.02), **left the road in 62** |
| 20 m/s | left the road in all 200 |
| 24 m/s | left the road in all 200 |
| 28 m/s | left the road in all 200 |

*Why it fails so suddenly:* the same turn of the wheel moves the car sideways four times as fast at double the speed. Real cars change the tuning with speed.

**One tuning, five roads** (P, I and D):

| Road | Typical error |
|---|---|
| Straight | 0.01 (0.01–0.01) |
| Motorway | 0.01 (0.01–0.01) |
| Country | 0.11 (0.11–0.12) |
| Slalom | 0.37 (0.37–0.37) |
| Hairpins | 0.29 (0.27–0.30) |

*Why bends cost so much:* PID only reacts to an error, so on a bend it must first be wrong. A controller that sees the bend coming does not.

**The sum that never stops.** The car sits in a rut for 15 s, 1 m off, with its steering at the limit of 6°. Then the rut ends. If the I part stops adding while the steering is at its limit, the car swings 0.12 (0.11–0.14) m past the middle. If it keeps adding, 200 of 200 cars leave the road on the other side.
<!-- limits:end -->

## How it works

| Part | Question it asks | What it does | Alone |
|---|---|---|---|
| **P** | How far off am I? | Turns towards the line, more when further away | Is still turning when it arrives, so it weaves |
| **D** | How fast is that changing? | Eases off as the car comes back | Does not care where the line is |
| **I** | How long have I been off? | Adds up small errors that never go away | Reacts too late, and swings |

A controller that works outside a textbook needs four more things. All four are in [`pid.hpp`](steady/include/steady/pid.hpp), in about 60 lines:

- **A limit** on its output, because wheels only turn so far.
- **A sum that stops** while the output is at that limit. Otherwise it keeps growing with nothing to show for it, and has to be undone later.
- **A slope taken from the measurement, not from the error.** If the target jumps, the output does not kick.
- **A fixed time step**, and a slope averaged over a few steps, so that noise is not amplified.

```cpp
#include "steady/pid.hpp"

steady::Pid steering({0.25, 0.10, 0.17}, 0.02, 0.61);   // P, I, D; 50 times a second; at most 35°
double wheel = steering.step(0.0, metres_left_of_the_line);
```

## Run it

```bash
git clone https://github.com/sharathsrini/PID-Control.git
cd PID-Control
python examples/limits.py                          # builds with CMake, then runs every case above
pip install -r tests/requirements.txt && python -m pytest tests
node --test tests/page.test.mjs                    # the browser version against the C++ one
python -m http.server -d playground                # the page, at http://localhost:8000
```

**How it is tested.** The car is driven a second time in plain x and y by a different solver, and must end up at the same distance from the road. For small errors the whole loop is linear, and theory gives the exact delay at which it starts to swing. The simulated car starts to swing within 40 ms of that. The page's JavaScript must match the C++ to a millionth.

**What it leaves out.** Tyres do not slip, the speed never changes, and the distance to the line is known to a centimetre.

## Credits

[MIT](LICENSE). Until December 2026 this repo held a course project for Udacity's Self-Driving Car Engineer Nanodegree, built on their MIT-licensed starter code and simulator. All of it has been replaced. It is still in the git history under that licence.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
