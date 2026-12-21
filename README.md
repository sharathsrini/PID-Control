<p align="center"><img src="assets/banner.svg" width="100%" alt="PID Control: Steering a simulated car around a track with two PID loops"></p>

<p align="center"><a href="https://github.com/sharathsrini/PID-Control/actions/workflows/run.yml"><img src="https://github.com/sharathsrini/PID-Control/actions/workflows/run.yml/badge.svg" alt="Run the PID controllers"></a></p>

The simulator reports how far the car is from the centre of the lane (the cross-track error) and its speed. Two PID controllers turn those into commands: one sets the steering angle, the other the throttle, holding about 30 mph.

### How it works

```mermaid
flowchart LR
    S["Simulator<br/>cte, speed"] --> A["Steering PID<br/>Kp 0.15 · Ki 0.0001 · Kd 2.0"]
    S --> B["Throttle PID<br/>Kp 0.2 · Ki 0 · Kd 2.0<br/>error = speed − 30"]
    A --> O(["steer, throttle"])
    B --> O
    O --> S
```

| Term | What it does on the track |
|---|---|
| **P**, proportional | Turns toward the centre in proportion to the error. Alone it overshoots and the car weaves. |
| **I**, integral | Adds up error over time to remove a steady offset, such as a steering bias. Too much and it winds up and oscillates. |
| **D**, derivative | Reacts to how fast the error changes, damping the weave. This is what makes the car settle. |

The gains were tuned by hand: P first until the car followed the curve, D until the weave died out, then a very small I. The full reasoning is in [`Reflection.md`](Reflection.md).

### Automated check

The simulator can't run on a build server, so every push compiles [`src/PID.cpp`](src/PID.cpp) against [`ci/sim.cpp`](ci/sim.cpp), a simple bicycle-model car on a road that runs straight, bends and runs straight again. The car starts 1 m off centre, and both controllers run exactly as in [`src/main.cpp`](src/main.cpp). The same road is driven with the repo's gains, without the I term, and with P alone, to show what each term adds.

<table>
<tr><td width="100%" align="center"><img src="results/pid_response.png" width="100%" alt="Path and cross-track error for three sets of steering gains"><br><sub>P alone (red) swings wider and wider; adding D (blue) damps it; the repo gains (green) follow almost the same line, because the I term is very small</sub></td></tr>
</table>

The run fails if the repo gains drift more than 1 m from the centre. Latest numbers: [`results/summary.md`](results/summary.md). It is a stand-in for the simulator, not a copy of it, so the numbers show behaviour, not lap times.

### Run it

```bash
git clone https://github.com/sharathsrini/PID-Control.git
cd PID-Control
./install-ubuntu.sh          # or install-mac.sh
mkdir -p build && cd build && cmake .. && make
./pid                        # then start the term 2 simulator, PID project
```

### Files

| File | What it does |
|---|---|
| [`src/PID.cpp`](src/PID.cpp) | `Init`, `UpdateError`, `TotalError` |
| [`src/main.cpp`](src/main.cpp) | Both controllers and the simulator connection |
| [`Reflection.md`](Reflection.md) | How each term behaves and how I tuned them |

Built during the Udacity Self-Driving Car Engineer Nanodegree; the simulator and scaffolding are Udacity's.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
