// A car on a winding road, with steering that is late, slow, crooked and pushed by the wind.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>

#include "steady/pid.hpp"

namespace steady {

constexpr double kTurn = 6.283185307179586;

/// Small and the same on every machine and in the browser: mulberry32, then Box-Muller.
class Dice {
 public:
  explicit Dice(std::uint32_t seed) : state_(seed) {}
  double share() {
    state_ += 0x6D2B79F5u;
    std::uint32_t t = state_;
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + (t ^ (t >> 7)) * (t | 61u);
    return (t ^ (t >> 14)) / 4294967296.0;
  }
  double between(double a, double b) { return a + (b - a) * share(); }
  double bell() {
    const double size = std::sqrt(-2 * std::log(1 - share()));
    return size * std::cos(kTurn * share());
  }

 private:
  std::uint32_t state_;
};

/// How sharply the road bends, in 1/m, after `s` metres. Positive is left.
inline double bend(const std::string& road, double s) {
  if (road == "motorway") return 0.002 * std::sin(s / 60);
  if (road == "country") return 0.016 * std::sin(s / 22) + 0.008 * std::sin(s / 9.7);
  if (road == "slalom") return 0.045 * std::sin(s / 8);
  if (road == "hairpins") {  // 60 m straight, then a 180° turn of 15 m radius, eased in and out
    const double at = std::fmod(s, 120.0);
    const double side = std::fmod(std::floor(s / 120.0), 2.0) == 0 ? 1 : -1;
    const double ease = std::fmin(std::fmin((at - 60) / 6, (113 - at) / 6), 1);
    return at > 60 && at < 113 ? side * ease / 15 : 0;
  }
  return 0;  // straight
}

struct Car {
  double wheelbase = 2.7;            // m
  double steer_limit = 0.61;         // rad, 35°
  double steer_speed = 0.70;         // rad/s, how fast the wheels can turn
  double delay = 0;                  // s, before a command reaches the wheels
  double crooked = 0;                // rad, wheels that do not point where they are told
  double wind = 0;                   // m/s sideways, to the left
  double noise = 0.01;               // m, error in the measured distance from the middle
};

/// Everything is measured along the road: `s` metres driven, `e` metres left of the middle,
/// and `h`, the angle between the car and the road.
class Drive {
 public:
  static constexpr double kStep = 0.02;  // s between commands

  Drive(std::string road, Car with, double speed, double e, std::uint32_t seed)
      : car(with), v(speed), at{0, e, 0}, road_(std::move(road)), dice_(seed) {}

  double measure() { return at[1] + car.noise * dice_.bell(); }

  void step(double command) {
    late_.push_back(command);
    const auto wait = static_cast<std::size_t>(std::lround(car.delay / kStep));
    while (late_.size() > wait + 1) late_.pop_front();
    const double heard = late_.size() > wait ? late_.front() : 0;
    const double wanted = std::clamp(heard, -car.steer_limit, car.steer_limit);
    wheel += std::clamp(wanted - wheel, -car.steer_speed * kStep, car.steer_speed * kStep);

    const auto rate = [&](const std::array<double, 3>& q) -> std::array<double, 3> {
      const double k = bend(road_, q[0]);
      const double along = v * std::cos(q[2]) / (1 - k * q[1]);
      return {along, v * std::sin(q[2]) + car.wind, v * std::tan(wheel + car.crooked) / car.wheelbase - k * along};
    };
    const auto shift = [](std::array<double, 3> q, const std::array<double, 3>& r, double t) {
      for (int i = 0; i < 3; ++i) q[i] += t * r[i];
      return q;
    };
    const auto a = rate(at), b = rate(shift(at, a, kStep / 2)), c = rate(shift(at, b, kStep / 2)), d = rate(shift(at, c, kStep));
    for (int i = 0; i < 3; ++i) at[i] += kStep / 6 * (a[i] + 2 * b[i] + 2 * c[i] + d[i]);
  }

  /// Off the road by more than 4 m, or pointing backwards.
  bool lost() const { return std::abs(at[1]) > 4 || std::abs(at[2]) > 1.5; }

  Car car;
  double v;
  double wheel = 0;
  std::array<double, 3> at;  // s, e, h

 private:
  std::string road_;
  Dice dice_;
  std::deque<double> late_;
};

}  // namespace steady
