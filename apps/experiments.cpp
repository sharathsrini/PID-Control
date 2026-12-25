// Runs every case in the README and prints one line per drive:
//   group  case  seed  typical-error  largest-error  finished
// A drive lasts 40 s and starts up to 1 m from the middle. Errors are in metres and leave out the
// first 5 s. "Finished" is 0 when the car left the road.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "steady/drive.hpp"

using steady::Car;
using steady::Drive;
using steady::Gains;
using steady::Pid;

constexpr Gains kP{0.25, 0, 0}, kPD{0.25, 0, 0.17}, kPID{0.25, 0.10, 0.17}, kSharp{0.90, 0.30, 0.33}, kSoft{0.08, 0.02, 0.10};

struct Score {
  double typical = 0, largest = 0;
  bool finished = true;
};

Score drive(const std::string& road, Gains gains, Car car, double speed, std::uint32_t seed) {
  steady::Dice dice(seed * 7919u + 17u);
  Drive d(road, car, speed, dice.between(-1, 1), seed + 1);
  d.at[0] = dice.between(0, 500);  // somewhere else on the road each time
  Pid pid(gains, Drive::kStep, car.steer_limit);
  Score out;
  double sum = 0;
  int count = 0;
  for (int n = 0; n < 2000; ++n) {
    d.step(pid.step(0, d.measure()));
    if (d.lost()) return {4, 4, false};
    if (n < 250) continue;
    sum += d.at[1] * d.at[1];
    out.largest = std::max(out.largest, std::abs(d.at[1]));
    ++count;
  }
  out.typical = std::sqrt(sum / count);
  return out;
}

void show(const char* group, const std::string& name, const std::string& road, Gains gains, Car car, double speed) {
  for (std::uint32_t seed = 0; seed < 200; ++seed) {
    const auto s = drive(road, gains, car, speed, seed);
    std::printf("%s\t%s\t%u\t%.5g\t%.5g\t%d\n", group, name.c_str(), seed, s.typical, s.largest, s.finished);
  }
}

int main() {
  const struct { const char* name; Gains gains; } tunings[] = {
      {"P only", kP}, {"P and D", kPD}, {"P, I and D", kPID}, {"Soft", kSoft}, {"Sharp", kSharp}};
  Car calm, crooked, windy;
  crooked.crooked = 0.035;  // 2°
  windy.wind = 0.5;

  for (const auto& t : tunings) {
    show("terms", std::string(t.name) + "|calm", "country", t.gains, calm, 8);
    show("terms", std::string(t.name) + "|crooked", "country", t.gains, crooked, 8);
    show("terms", std::string(t.name) + "|windy", "country", t.gains, windy, 8);
  }
  for (const char* road : {"straight", "motorway", "country", "slalom", "hairpins"}) show("roads", road, road, kPID, calm, 8);
  for (int speed : {4, 8, 12, 16, 20, 24, 28}) show("speeds", std::to_string(speed), "motorway", kPID, calm, speed);

  // The longest delay at which all 200 drives stay on the road and within 1 m after 5 s.
  for (const auto& t : tunings) {
    for (int speed : {4, 8, 16}) {
      int longest = -20;
      for (int ms = 0; ms <= 1500; ms += 20) {
        Car late;
        late.delay = ms / 1000.0;
        bool all = true;
        for (std::uint32_t seed = 0; seed < 200 && all; ++seed) {
          const auto s = drive("motorway", t.gains, late, speed, seed);
          all = s.finished && s.largest < 1;
        }
        if (!all) break;
        longest = ms;
      }
      std::printf("delay\t%s|%d\t0\t%d\t0\t1\n", t.name, speed, longest);
    }
  }

  // The car is held 1 m off the line for a while, as by a deep rut, and then let go.
  for (int hold : {0, 1}) {
    for (std::uint32_t seed = 0; seed < 200; ++seed) {
      Car car;
      car.steer_limit = 0.10;
      Drive d("straight", car, 8, 1, seed + 1);
      Pid pid(kPID, Drive::kStep, car.steer_limit);
      if (!hold) pid.let_the_sum_run_away();
      for (int n = 0; n < 750; ++n) pid.step(0, d.measure());  // 15 s in the rut
      double over = 0, last = 0;
      for (int n = 0; n < 2000; ++n) {
        d.step(pid.step(0, d.measure()));
        over = std::max(over, -d.at[1]);
        if (std::abs(d.at[1]) > 0.1) last = n * Drive::kStep;
        if (d.lost()) { over = 4; last = 40; break; }
      }
      std::printf("windup\t%s\t%u\t%.5g\t%.5g\t1\n", hold ? "held" : "free", seed, over, last);
    }
  }
}
