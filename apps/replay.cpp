// Prints one drive, step by step, so that other programs can check it.
//   replay ROAD P I D SPEED DELAY CROOKED WIND START SEED [NOISE STEER_SPEED]
// The target moves to 1.5 m left between 8 and 14 s. Columns: target measured command | s e h wheel | sum
#include <cstdio>
#include <cstdlib>

#include "steady/drive.hpp"

int main(int argc, char** argv) {
  if (argc != 11 && argc != 13) return 1;
  const auto number = [&](int i) { return std::atof(argv[i]); };
  steady::Car car;
  car.delay = number(6);
  car.crooked = number(7);
  car.wind = number(8);
  if (argc == 13) {
    car.noise = number(11);
    car.steer_speed = number(12);
  }
  steady::Drive drive(argv[1], car, number(5), number(9), static_cast<std::uint32_t>(std::atoi(argv[10])));
  steady::Pid pid({number(2), number(3), number(4)}, steady::Drive::kStep, car.steer_limit);
  for (int n = 0; n < 1000 && !drive.lost(); ++n) {
    const double t = n * steady::Drive::kStep, target = t >= 8 && t < 14 ? 1.5 : 0, z = drive.measure();
    const double u = pid.step(target, z);
    drive.step(u);
    std::printf("%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", target, z, u, drive.at[0], drive.at[1], drive.at[2], drive.wheel, pid.sum());
  }
}
