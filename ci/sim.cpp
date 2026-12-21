// Offline check of the two PID controllers in src/PID.cpp.
//
// The Udacity simulator is not available on a CI runner, so this drives a
// simple kinematic bicycle model instead: a car starts 1 m off the centre of
// a road that runs straight and then bends, and the controllers steer it and
// hold 30 mph exactly as src/main.cpp does. It is a stand-in for the
// simulator, not a copy of it. One row per step goes to results/run_<name>.csv.
#include <cmath>
#include <cstdio>
#include <string>
#include "../src/PID.h"

struct Gains { const char *name; double kp, ki, kd; };

// Signed distance from the road centre line, positive when the car is left
// of centre: 60 m straight east, a quarter left turn of radius 80 m, then
// straight north.
static double cte_of(double x, double y) {
  const double x0 = 60.0, R = 80.0;
  if (x < x0) return y;
  if (y < R) return R - std::hypot(x - x0, y - R);
  return (x0 + R) - x;
}

int main() {
  const double dt = 0.05, L = 2.67, max_steer = 25.0 * M_PI / 180.0;
  const double mph = 0.44704, target = 30.0;
  const Gains runs[] = {{"pid", 0.15, 0.0001, 2.0}, {"pd", 0.15, 0.0, 2.0}, {"p", 0.15, 0.0, 0.0}};
  for (const Gains &g : runs) {
    PID steer, throttle;
    steer.Init(g.kp, g.ki, g.kd);
    throttle.Init(0.2, 0.0, 2.0);
    double x = 0, y = 1.0, yaw = 0, v = 0;   // v in m/s
    std::string path = std::string("results/run_") + g.name + ".csv";
    FILE *f = std::fopen(path.c_str(), "w");
    if (!f) return 1;
    std::fprintf(f, "t,x,y,cte,speed_mph,steer\n");
    for (int i = 0; i * dt < 30.0; ++i) {
      double cte = -cte_of(x, y);               // simulator sign: steer left when right of centre
      double speed = v / mph;
      steer.UpdateError(cte);
      double s = -steer.TotalError();
      throttle.UpdateError(speed - target);
      double thr = -throttle.TotalError();
      s = std::fmax(-1.0, std::fmin(1.0, s));
      thr = std::fmax(-1.0, std::fmin(1.0, thr));
      std::fprintf(f, "%.2f,%.3f,%.3f,%.4f,%.2f,%.4f\n", i * dt, x, y, -cte, speed, s);
      double delta = -s * max_steer;           // positive steering value turns right
      double a = 6.0 * thr - 0.02 * v * v / 10.0;
      x += v * std::cos(yaw) * dt;
      y += v * std::sin(yaw) * dt;
      yaw += v / L * std::tan(delta) * dt;
      v = std::fmax(0.0, v + a * dt);
    }
    std::fclose(f);
  }
  return 0;
}
