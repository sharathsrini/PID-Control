// A PID controller with the four things a real one needs.
#pragma once

#include <algorithm>

namespace steady {

struct Gains {
  double p = 0, i = 0, d = 0;
};

class Pid {
 public:
  /// `dt` is the fixed time between calls, `limit` the largest output either way, and
  /// `smooth` how many seconds the slope is averaged over, so that noise is not amplified.
  Pid(Gains gains, double dt, double limit, double smooth = 0.05)
      : gains_(gains), dt_(dt), limit_(limit), share_(dt / (smooth + dt)) {}

  double step(double target, double measured) {
    const double error = target - measured;

    // The slope comes from the measurement alone. If the target jumps, the output does not kick.
    if (first_) last_ = measured;
    first_ = false;
    slope_ += share_ * ((measured - last_) / dt_ - slope_);
    last_ = measured;

    const double more = gains_.i * error * dt_;
    const double wanted = gains_.p * error + sum_ + more - gains_.d * slope_;
    const double given = std::clamp(wanted, -limit_, limit_);
    // At the limit, more of the same changes nothing now and has to be undone later. So stop adding.
    const bool stuck = wanted != given && more * wanted > 0;
    if (!stuck || !hold_) sum_ += more;
    return given;
  }

  void tune(Gains gains) {
    if (gains.i == 0) sum_ = 0;
    gains_ = gains;
  }
  double sum() const { return sum_; }
  /// Only for showing what goes wrong without it.
  void let_the_sum_run_away() { hold_ = false; }

 private:
  Gains gains_;
  double dt_, limit_, share_;
  double sum_ = 0, slope_ = 0, last_ = 0;
  bool first_ = true, hold_ = true;
};

}  // namespace steady
